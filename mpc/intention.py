"""MPC sur intention conducteur (Lot 2b) : suivi de lacet et gestion de l'inclinaison.

Le chemin n'est plus connu : la consigne est la courbure demandée kappa = r_ref / U,
issue du modèle de référence (mpc/reference.py), prédite sur l'horizon en supposant
le volant figé ou extrapolé.

Le coût porte sur l'écart à l'ÉQUILIBRE GLISSANT, le virage stabilisé à couple nul
correspondant à la demande (x_ss = kappa.x1, u_ss = kappa.u1, cf. m1.model.steady_turn).
Cet équilibre a une accélération ressentie et un LTR nuls, donc :
- un seul régulateur (Riccati discrète) sert de coût de pas et de coût terminal ;
- il n'y a pas de biais statique.

MPC sans biais : une perturbation additive d, estimée à chaque pas comme l'écart
entre l'état mesuré et l'état prédit, corrige le modèle de prédiction (M1) de son
écart au véhicule réel. Sans elle, le MPC dérive lentement sur le M2 en virage tenu.

Coût : écart de lacet, accélération ressentie À LA TÊTE (et plus au CdG : le Lot 2
a montré que le critère au CdG fait se balancer la caisse), LTR, braquage, et
vitesses de variation des commandes. Contraintes identiques au Lot 2.
"""
from dataclasses import dataclass

import casadi as ca
import numpy as np
from scipy.linalg import expm, solve_discrete_are

from m1.model import state_space, steady_turn
from m1.params import G, P


@dataclass
class ReglagesIntention:
    N: int = 50                      # horizon : 50 x 20 ms = 1,0 s
    dt: float = 0.02
    h_tete: float = 1.10             # m, hauteur de la tête de l'occupant
    # écarts « acceptables » (règle de Bryson)
    e_r: float = 0.06                # rad/s, suivi du lacet demandé (compromis réactivité / marge, cf. note)
    a_tete: float = 0.10             # g
    ltr: float = 0.30
    delta: float = 0.10              # rad (régularisation autour du braquage d'équilibre)
    d_delta: float = np.radians(20.0)
    d_Tt: float = 4000.0
    # limites dures (identiques au Lot 2)
    ltr_max: float = 0.80
    delta_max: float = np.radians(25.0)
    d_delta_max: float = np.radians(60.0)
    d_Tt_max: float = 15000.0
    phi_max: float = np.radians(35.0)
    k_obs: float = 0.3               # gain de l'estimateur de perturbation (MPC sans biais)
    d_masque: tuple = (0, 1, 0, 1)   # perturbations estimées : moments de lacet et de roulis seulement
    w_phi: float = 1e3               # contrainte souple sur phi, pénalité L1 (le 1e4.eps² du Lot 2 était trop faible)


def modele_lacet(U, dt, h_sortie, p=P):
    """(Ad, Bd) discrets exacts du M1, et accél. ressentie à la hauteur h_sortie [g] = C.x + D.u."""
    A, B = state_space(U, p)
    M = np.zeros((6, 6))
    M[:4, :4], M[:4, 4:] = A, B
    Md = expm(M * dt)
    I = np.eye(4)
    C = (A[0] + U * I[1] + h_sortie * A[3] - G * I[2]) / G
    D = (B[0] + h_sortie * B[3]) / G
    return Md[:4, :4], Md[:4, 4:], C, D


class MPCIntention:
    def __init__(self, U, reg: ReglagesIntention = ReglagesIntention(), p=P):
        self.reg, self.U = reg, U
        N, dt = reg.N, reg.dt
        Ad, Bd, C, D = modele_lacet(U, dt, reg.h_tete, p)
        x1, u1 = steady_turn(U, 1.0, p)
        k_ltr = 2.0 / (p.m * G * p.voie)
        Tt_max = reg.ltr_max / k_ltr

        S = np.diag([reg.delta_max, Tt_max])          # u = S.us
        Bs = Bd @ S
        u1s = np.linalg.solve(S, u1)

        Q = np.outer(C, C) / reg.a_tete**2
        Q[1, 1] += 1 / reg.e_r**2
        R = np.diag([1 / reg.delta**2, (k_ltr / reg.ltr) ** 2]) + np.outer(D, D) / reg.a_tete**2
        Nc = np.outer(C, D) / reg.a_tete**2
        Rs, Ns = S @ R @ S, Nc @ S
        Rd = np.diag([(reg.delta_max / (reg.d_delta * dt)) ** 2, (Tt_max / (reg.d_Tt * dt)) ** 2])
        Pf = solve_discrete_are(Ad, Bs, Q, Rs, s=Ns)

        opti = ca.Opti("conic")
        X = opti.variable(4, N + 1)
        Us = opti.variable(2, N)
        eps = opti.variable(1, N + 1)
        x0 = opti.parameter(4)
        kap = opti.parameter(N + 1)                    # courbure demandée sur l'horizon
        u_prec = opti.parameter(2)
        d = opti.parameter(4)                          # perturbation estimée (écart M1 / véhicule réel)

        J = 0
        opti.subject_to(X[:, 0] == x0)
        for k in range(N):
            xt, ut = X[:, k] - kap[k] * x1, Us[:, k] - kap[k] * u1s   # écarts à l'équilibre glissant
            opti.subject_to(X[:, k + 1] == Ad @ X[:, k] + Bs @ Us[:, k] + d)
            du = Us[:, k] - (u_prec if k == 0 else Us[:, k - 1])
            J += ca.bilin(Q, xt, xt) + 2 * ca.bilin(Ns, xt, ut) + ca.bilin(Rs, ut, ut) + ca.bilin(Rd, du, du)
            opti.subject_to(opti.bounded(-1, Us[:, k], 1))
            opti.subject_to(opti.bounded(-reg.d_delta_max * dt / reg.delta_max, du[0], reg.d_delta_max * dt / reg.delta_max))
            opti.subject_to(opti.bounded(-reg.d_Tt_max * dt / Tt_max, du[1], reg.d_Tt_max * dt / Tt_max))
        for k in range(N + 1):
            opti.subject_to(opti.bounded(-reg.phi_max - eps[k], X[2, k], reg.phi_max + eps[k]))
            opti.subject_to(eps[k] >= 0)
            J += reg.w_phi * eps[k] + 1e4 * eps[k] ** 2      # pénalité exacte (L1) + terme quadratique
        xN = X[:, N] - kap[N] * x1
        J += ca.bilin(Pf, xN, xN)
        opti.minimize(J)
        # Itérations bornées : si OSQP n'a pas convergé, on applique sa dernière itérée
        # (pratique courante en embarqué), elle respecte les bornes de commande à la tolérance près.
        opti.solver("osqp", {"osqp": {"verbose": False, "eps_abs": 1e-6, "eps_rel": 1e-6,
                                       "max_iter": 10000, "polish": True}, "error_on_fail": False})
        self._f = opti.to_function("mpc_intention", [x0, kap, u_prec, d], [Us[:, 0]])
        self.S, self.Ad, self.Bd = S, Ad, Bd
        self.u_prec = np.zeros(2)
        self.d, self._x_prec = np.zeros(4), None
        self._masque = np.array(reg.d_masque, dtype=float)
        self.n_nan = 0

    def __call__(self, x, kappa_horizon):
        """x = [vy, r, phi, p], kappa_horizon : N+1 courbures demandées. Renvoie [delta, Tt]."""
        if self._x_prec is not None:             # estimateur : écart entre mesure et prédiction à un pas
            innov = x - (self.Ad @ self._x_prec + self.Bd @ self.u_prec + self.d)
            self.d = self.d + self.reg.k_obs * self._masque * innov
        self._x_prec = np.array(x, dtype=float)
        us = np.array(self._f(x, kappa_horizon, np.linalg.solve(self.S, self.u_prec), self.d)).ravel()
        if not np.all(np.isfinite(us)):          # garde : on conserve la commande précédente
            self.n_nan += 1
            return self.u_prec
        u = self.S @ np.clip(us, -1, 1)
        self.u_prec = u
        return u
