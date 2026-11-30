"""Véhicule conduit (Lot 2b) : conducteur -> angle volant -> modèle de référence -> loi -> véhicule.

- Conducteur : poursuite pure (« pure pursuit ») d'un point visé à T_p secondes
  devant, avec un temps de réaction et un retard neuromusculaire. Il convertit la
  courbure voulue en angle volant avec le gain de la voiture qu'il croit conduire
  (celui du modèle de référence). Lui seul connaît le chemin.
- Entrées volant imposées, pour les essais normalisés : échelon (ISO 7401) et
  sinus avec palier (« sine with dwell », essai d'homologation de l'ESC, UN R140).
- Plantes : M1 (linéaire, discrétisé exactement) ou M2 (FMU Modelica).
- Lois : DTC, LQR (consigne = courbure demandée INSTANTANÉE) ou MPC sur intention.
"""
import time
from collections import deque
from dataclasses import dataclass

import numpy as np

from m1.controllers import dtc_gains, lqr_gain
from m1.model import ltr, steady_turn
from m1.params import G, P
from mpc.intention import MPCIntention, ReglagesIntention, modele_lacet
from mpc.reference import ModeleReference


# ---------------------------------------------------------------- conducteur
@dataclass
class Conducteur:
    """Modèle à deux niveaux (Donges, 1978).

    - anticipation : le conducteur voit la courbure de la route T_ant secondes devant
      et braque en conséquence (boucle ouverte) ;
    - compensation : correction lente des écarts de position et de cap
      (bande passante w_c), qui reste stable malgré les retards.
    """
    U: float
    y_chemin: callable           # position latérale du chemin en fonction de l'abscisse X
    kappa_chemin: callable       # courbure du chemin en fonction de X
    gain_volant: float           # r / delta_v que le conducteur attend (modèle de référence)
    T_ant: float = 0.6           # anticipation visuelle [s]
    w_c: float = 0.8             # bande passante de la compensation [rad/s]
    zeta: float = 0.7
    tau_r: float = 0.20          # temps de réaction [s]
    tau_n: float = 0.10          # retard neuromusculaire (premier ordre) [s]
    dt: float = 0.01

    def __post_init__(self):
        self._file = deque([0.0] * max(1, round(self.tau_r / self.dt)))
        self.dv = 0.0

    def __call__(self, t, m):
        X, U = m["X"], self.U
        e_y = self.y_chemin(X) - m["Y"]
        cap = np.arctan((self.y_chemin(X + 0.05) - self.y_chemin(X - 0.05)) / 0.1)
        e_psi = cap - m["psi"]
        kappa = (self.kappa_chemin(X + U * self.T_ant)
                 + (self.w_c**2 * e_y + 2 * self.zeta * self.w_c * U * e_psi) / U**2)
        self._file.append(kappa * U / self.gain_volant)
        self.dv += self.dt / self.tau_n * (self._file.popleft() - self.dv)
        return self.dv


def echelon(A, t0=0.5, rampe=0.10):
    """Échelon de volant (ISO 7401), monté en rampe en `rampe` secondes."""
    return lambda t, m=None: A * np.clip((t - t0) / rampe, 0.0, 1.0)


def sinus_palier(A, f=0.7, palier=0.5, t0=0.5):
    """Sinus avec palier (UN R140 / FMVSS 126) : 3/4 de période, palier de 0,5 s au creux, fin du sinus."""
    T = 1 / f

    def dv(t, m=None):
        t = t - t0
        if t < 0:
            return 0.0
        if t < 0.75 * T:
            return A * np.sin(2 * np.pi * f * t)
        if t < 0.75 * T + palier:
            return -A
        if t < T + palier:
            return A * np.sin(2 * np.pi * f * (t - palier))
        return 0.0
    return dv


# ---------------------------------------------------------------- plantes
class PlanteM1:
    """M1 linéaire + cinématique plane (X, Y, psi), mêmes mesures que la FMU."""

    def __init__(self, U, dt):
        self.U = U
        self.Ad, self.Bd, self.C, self.D = modele_lacet(U, dt, P.h)
        self.x, self.u = np.zeros(4), np.zeros(2)
        self.X = self.Y = self.psi = 0.0

    def mesures(self):
        vy, r, phi, p = self.x
        L = float(ltr(self.u[1]))
        return dict(vy=vy, r=r, phi=phi, p=p, psi=self.psi, X=self.X, Y=self.Y,
                    LTR_f=L, LTR_r=L, Fz_min=np.nan, a_ress=self.C @ self.x + self.D @ self.u)

    def commandes(self, delta, Tt):
        self.u = np.array([delta, Tt])

    def pas(self, t, dt):
        vy, r = self.x[:2]
        self.X += dt * (self.U * np.cos(self.psi) - vy * np.sin(self.psi))
        self.Y += dt * (self.U * np.sin(self.psi) + vy * np.cos(self.psi))
        self.psi += dt * r
        self.x = self.Ad @ self.x + self.Bd @ self.u

    def fermer(self):
        pass


class PlanteM2:
    """FMU M2. Le couple d'inclinaison est réparti au prorata de la charge des essieux."""
    NOMS = dict(vy="v.vy", r="v.r", phi="v.phi", p="v.p", psi="v.psi", X="v.X", Y="v.Y",
                LTR_f="v.LTR_f", LTR_r="v.LTR_r", Fz_min="v.Fz_min", a_ress="v.a_ress")
    # Pour l'animation 3D (viz/) : pose complète de la caisse, angle des traverses, braquage réel,
    # efforts par roue (AVG, AVD, ARG, ARD)
    VIZ = dict(z="v.caisse.r_0[3]", theta="v.angles[2]", q_f="v.av.q_incl", q_r="v.ar.q_incl",
               braq="v.av.coinG.pivot.phi",
               **{f"Fz_{c}": f"v.{e}.coin{s}.pneu.Fz" for c, e, s in
                  (("AVG", "av", "G"), ("AVD", "av", "D"), ("ARG", "ar", "G"), ("ARD", "ar", "D"))},
               **{f"Fy_{c}": f"v.{e}.coin{s}.pneu.Fy" for c, e, s in
                  (("AVG", "av", "G"), ("AVD", "av", "D"), ("ARG", "ar", "G"), ("ARD", "ar", "D"))})

    def __init__(self, U, dt, viz=False):
        from m2.cosim import Vehicule
        self.noms = {**self.NOMS, **(self.VIZ if viz else {})}
        self.v = Vehicule(U, extra=list(self.VIZ.values()) if viz else ())
        self.part_av = P.b / P.L

    def mesures(self):
        m = self.v.mesures()
        return {k: m[n] for k, n in self.noms.items()}

    def commandes(self, delta, Tt):
        self.v.commandes(delta, Tt * self.part_av, Tt * (1 - self.part_av))

    def pas(self, t, dt):
        self.v.pas(t, dt)

    def fermer(self):
        self.v.fermer()


# ---------------------------------------------------------------- simulation
def simuler(U, loi, volant, t_fin, plante="M1", t_ext=0.0, ref=None, reg=None, dt=0.01, t_calage=None,
            viz=False):
    """Simule le véhicule conduit.

    loi     : "DTC", "LQR" ou "MPC" (sur intention)
    volant  : callable (t, mesures) -> angle volant [rad] (Conducteur, echelon, sinus_palier)
    t_ext   : MPC, durée d'extrapolation du volant sur l'horizon (0 = volant figé)
    ref     : ModeleReference (défaut : réglage nominal)
    t_calage: M2 seulement, temps de pose de la caisse avant le scénario (volant à zéro)
    viz     : M2 seulement, enregistre aussi les mesures de PlanteM2.VIZ (animation 3D)
    """
    ref = ref or ModeleReference(U)
    reg = reg or ReglagesIntention()
    if t_calage is None:
        t_calage = 1.0 if plante == "M2" else 0.0
    x1, u1 = steady_turn(U, 1.0)
    kp, kd = dtc_gains()
    K = lqr_gain(U)
    u_lim = np.array([reg.delta_max, reg.ltr_max * P.m * G * P.voie / 2])
    if loi == "MPC":
        ctrl = MPCIntention(U, reg)
        tous_les = round(reg.dt / dt)
    v = PlanteM2(U, dt, viz) if plante == "M2" else PlanteM1(U, dt)

    noms = ["t", "dv", "r_ref", "kappa", "delta", "Tt", "vy", "r", "phi", "p", "psi", "X", "Y",
            "LTR_f", "LTR_r", "Fz_min", "a_ress"]
    if plante == "M2" and viz:
        noms += list(PlanteM2.VIZ)
    h = {n: [] for n in noms}
    t_qp, u, dv_prec, X0 = [], np.zeros(2), 0.0, None
    i = 0
    t = -t_calage
    while t < t_fin - 1e-9:
        m = v.mesures()
        if t >= 0 and X0 is None:
            X0 = m["X"]
        m["X"] = m["X"] - (X0 if X0 is not None else m["X"] - U * t)   # X = 0 au début du scénario
        dv = volant(t, m) if t >= 0 else 0.0
        r_ref = ref.pas(dv, dt)
        k = r_ref / U
        x = np.array([m["vy"], m["r"], m["phi"], m["p"]])
        if loi == "DTC":
            u = np.array([k * u1[0], -kp * (x[2] - k * x1[2]) - kd * x[3]])
        elif loi == "LQR":
            u = k * u1 - K @ (x - k * x1)
        if loi != "MPC":                     # mêmes limites d'actionneurs que le MPC
            u = np.clip(u, -u_lim, u_lim)
        elif i % tous_les == 0:
            t0 = time.perf_counter()
            kh = ref.horizon(dv, (dv - dv_prec) / dt, reg.N, reg.dt, t_ext) / U
            u = ctrl(x, kh)
            t_qp.append(time.perf_counter() - t0)
        dv_prec = dv
        v.commandes(u[0], u[1])
        if t >= 0:
            for n, val in (("t", t), ("dv", dv), ("r_ref", r_ref), ("kappa", k),
                           ("delta", u[0]), ("Tt", u[1])):
                h[n].append(val)
            for n in noms[6:]:
                h[n].append(m[n])
        v.pas(t, dt)
        t += dt
        i += 1
    v.fermer()
    r = {n: np.array(val) for n, val in h.items()}
    r["tsolve"] = np.array(t_qp)
    r["phi_ss"] = r["kappa"] * x1[2]
    r["a_tete"] = r["a_ress"] + (ReglagesIntention.h_tete - P.h) * np.gradient(r["p"], r["t"]) / G
    return r


def metriques(r, y_chemin=None):
    out = dict(
        ltr=np.maximum(np.abs(r["LTR_f"]), np.abs(r["LTR_r"])).max(),
        fz_min=np.nanmin(r["Fz_min"]) if np.isfinite(r["Fz_min"]).any() else np.nan,
        a_cdg=np.abs(r["a_ress"]).max(),
        a_tete=np.abs(r["a_tete"]).max(),
        phi=np.degrees(np.abs(r["phi"]).max()),
        e_r=np.abs(r["r"] - r["r_ref"]).max(),
        volant=np.degrees(np.abs(r["dv"]).max()),
        d_volant=np.degrees(np.abs(np.gradient(r["dv"], r["t"])).max()),
    )
    if y_chemin is not None:
        out["e_y"] = np.abs(r["Y"] - np.array([y_chemin(x) for x in r["X"]])).max()
    if len(r["tsolve"]):
        out["qp"] = (r["tsolve"].mean() * 1e3, r["tsolve"].max() * 1e3)
    return out


def metriques_sinus_palier(r, f=0.7, palier=0.5, t0=0.5):
    """Critères UN R140 / FMVSS 126 : stabilité (rapports de lacet) et réactivité (déport latéral)."""
    T0 = t0 + 1 / f + palier                                  # fin du coup de volant
    t = r["t"]
    lobe = (t >= t0 + 0.5 / f) & (t <= T0)
    r_pic = np.abs(r["r"][lobe]).max()
    en = lambda tc, y: np.interp(tc, t, y)
    return dict(
        rr_1s=abs(en(T0 + 1.0, r["r"])) / r_pic,             # <= 0,35
        rr_175s=abs(en(T0 + 1.75, r["r"])) / r_pic,          # <= 0,20
        deport=abs(en(t0 + 1.07, r["Y"]) - en(t0, r["Y"])),  # >= 1,83 m
    )


def metriques_echelon(r, t0=0.5, rampe=0.10):
    """ISO 7401 : temps de réponse du lacet (de 50 % du volant à 90 % du lacet final) et dépassement."""
    t, yaw = r["t"], r["r"]
    r_fin = yaw[t > t[-1] - 0.5].mean()
    t90 = t[np.argmax(np.abs(yaw) >= 0.9 * abs(r_fin))]
    return dict(t_rep=t90 - (t0 + rampe / 2), depassement=np.abs(yaw).max() / abs(r_fin) - 1,
                phi_fin=np.degrees(abs(r["phi"][-1])))
