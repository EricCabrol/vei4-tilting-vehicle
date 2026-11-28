"""MPC linéaire inclinaison + SBW (Lot 2).

Modèle de prédiction : M1 (validé par le M2 à 0,02 près en LTR), augmenté des
écarts au chemin, discrétisé en bloqueur d'ordre zéro :

    x = [vy, r, phi, p, e_y, e_psi]      u = [delta, Tt]      perturbation connue : kappa
    e_y'   = vy + U.e_psi                (écart latéral au chemin)
    e_psi' = r - U.kappa                 (écart de cap)

À chaque pas, un QP (OSQP) sur un horizon N.dt avec :
- anticipation : la courbure du chemin est connue sur tout l'horizon ;
- coût : écart au chemin, accélération ressentie, LTR (= 2.Tt / m.g.voie),
  braquage, et VITESSES de variation des commandes (le M2 a montré qu'un couple
  qui varie trop vite excite le mode de roue vers 20 Hz) ;
- contraintes : |Tt| (donc LTR) et |delta| bornés, vitesses bornées,
  |phi| <= 35° en contrainte souple (variable d'écart) pour rester toujours faisable ;
- coût terminal : solution de Riccati discrète (stabilité de l'horizon fini).
"""
from dataclasses import dataclass

import casadi as ca
import numpy as np
from scipy.linalg import expm, solve_discrete_are

from m1.model import state_space
from m1.params import G, P


@dataclass
class Reglages:
    N: int = 60                      # horizon : 60 x 20 ms = 1,2 s
    dt: float = 0.02
    # écarts « acceptables » (règle de Bryson)
    e_y: float = 0.10                # m
    e_psi: float = 0.05              # rad
    a_ress: float = 0.10             # g
    ltr: float = 0.30
    delta: float = 0.10              # rad (simple régularisation)
    d_delta: float = np.radians(20.0)  # rad/s
    d_Tt: float = 4000.0             # N.m/s
    # limites dures
    ltr_max: float = 0.80
    delta_max: float = np.radians(25.0)
    d_delta_max: float = np.radians(60.0)   # rad/s, actionneur SBW
    d_Tt_max: float = 15000.0               # N.m/s, actionneur d'inclinaison
    phi_max: float = np.radians(35.0)


def modele_augmente(U, dt, p=P):
    """(Ad, Bd, Ed) discrets exacts, et sortie accél. ressentie a = Ca.x + Da.u [g]."""
    A, B = state_space(U, p)
    Ac = np.zeros((6, 6))
    Ac[:4, :4] = A
    Ac[4, 0], Ac[4, 5] = 1.0, U
    Ac[5, 1] = 1.0
    Bc = np.zeros((6, 2))
    Bc[:4] = B
    Ec = np.zeros((6, 1))
    Ec[5, 0] = -U
    M = np.zeros((9, 9))
    M[:6, :6], M[:6, 6:8], M[:6, 8:9] = Ac, Bc, Ec
    Md = expm(M * dt)
    Ad, Bd, Ed = Md[:6, :6], Md[:6, 6:8], Md[:6, 8]
    # a_ress = (vy' + U.r + h.phi'' - g.phi) / g, avec vy' et phi'' tirés de A, B
    Ca = np.zeros(6)
    Ca[:4] = (A[0] + U * np.eye(4)[1] + p.h * A[3] - G * np.eye(4)[2]) / G
    Da = (B[0] + p.h * B[3]) / G
    return Ad, Bd, Ed, Ca, Da


class MPC:
    def __init__(self, U, reg: Reglages = Reglages(), p=P):
        self.reg, self.U = reg, U
        N, dt = reg.N, reg.dt
        Ad, Bd, Ed, Ca, Da = modele_augmente(U, dt, p)
        k_ltr = 2.0 / (p.m * G * p.voie)
        Tt_max = reg.ltr_max / k_ltr

        # Mise à l'échelle des commandes pour le solveur : u = S.us
        S = np.diag([reg.delta_max, Tt_max])
        Bs = Bd @ S

        # Poids : coût de pas = x'Qx + 2 x'Nc u + u'Ru (+ termes de vitesse)
        Q = np.diag([0, 0, 0, 0, 1 / reg.e_y**2, 1 / reg.e_psi**2]) + np.outer(Ca, Ca) / reg.a_ress**2
        R = np.diag([1 / reg.delta**2, (k_ltr / reg.ltr) ** 2])
        R = R + np.outer(Da, Da) / reg.a_ress**2
        Nc = np.outer(Ca, Da) / reg.a_ress**2
        Rs, Ns = S @ R @ S, Nc @ S
        Rd = np.diag([(reg.delta_max / (reg.d_delta * dt)) ** 2, (Tt_max / (reg.d_Tt * dt)) ** 2])
        Pf = solve_discrete_are(Ad, Bs, Q, Rs, s=Ns)

        opti = ca.Opti("conic")
        X = opti.variable(6, N + 1)
        Us = opti.variable(2, N)
        eps = opti.variable(1, N + 1)
        x0 = opti.parameter(6)
        kap = opti.parameter(N)
        u_prec = opti.parameter(2)           # commande appliquée au pas précédent (échelle solveur)

        J = 0
        opti.subject_to(X[:, 0] == x0)
        for k in range(N):
            xk, uk = X[:, k], Us[:, k]
            opti.subject_to(X[:, k + 1] == Ad @ xk + Bs @ uk + Ed * kap[k])
            du = uk - (u_prec if k == 0 else Us[:, k - 1])
            J += ca.bilin(Q, xk, xk) + 2 * ca.bilin(Ns, xk, uk) + ca.bilin(Rs, uk, uk) + ca.bilin(Rd, du, du)
            opti.subject_to(opti.bounded(-1, uk, 1))
            opti.subject_to(opti.bounded(-reg.d_delta_max * dt / reg.delta_max, du[0], reg.d_delta_max * dt / reg.delta_max))
            opti.subject_to(opti.bounded(-reg.d_Tt_max * dt / Tt_max, du[1], reg.d_Tt_max * dt / Tt_max))
        for k in range(N + 1):
            opti.subject_to(opti.bounded(-reg.phi_max - eps[k], X[2, k], reg.phi_max + eps[k]))
            opti.subject_to(eps[k] >= 0)
            J += 1e4 * eps[k] ** 2
        J += ca.bilin(Pf, X[:, N], X[:, N])
        opti.minimize(J)
        opti.solver("osqp", {"osqp": {"verbose": False, "eps_abs": 1e-6, "eps_rel": 1e-6,
                                       "max_iter": 10000, "polish": True}})
        self._f = opti.to_function("mpc", [x0, kap, u_prec], [Us[:, 0], X])
        self.S = S
        self.u_prec = np.zeros(2)            # commande précédente, unités physiques

    def __call__(self, x, kappa_horizon):
        """x = [vy, r, phi, p, e_y, e_psi], kappa_horizon : N courbures à venir. Renvoie [delta, Tt]."""
        us, Xp = self._f(x, kappa_horizon, np.linalg.solve(self.S, self.u_prec))
        u = self.S @ np.array(us).ravel()
        self.u_prec = u
        self.prediction = np.array(Xp)
        return u
