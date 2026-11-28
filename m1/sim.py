"""Scénario de double changement de voie, simulation M1 et métriques (partagés avec M2)."""
import numpy as np
from scipy.integrate import solve_ivp

from m1.controllers import dtc_gains, lqr_gain
from m1.model import ltr, state_space, steady_turn
from m1.params import G, P


# ---------------------------------------------------------------- scénario
def double_lane_change(U, ay_pic=0.5 * G, Y=3.0, R_min=10.0):
    """Courbure kappa(s) et position y_ref(s) d'un double changement de voie.

    Chaque transition est une cycloïde y = Y (u - sin(2.pi.u) / 2.pi), u = s/Lc :
    la courbure part de zéro et y revient (pas de saut de consigne d'inclinaison).
    Lc est choisie pour que l'accélération latérale crête vaille ay_pic, sans
    descendre sous un rayon R_min (à basse vitesse, 0,5 g imposerait un braquage
    hors du domaine linéaire).
    """
    ay_pic = min(ay_pic, U**2 / R_min)
    Lc = U * np.sqrt(2 * np.pi * Y / ay_pic)
    Lh = max(10.0, 1.0 * U)                      # palier sur la voie de gauche
    s0, s1, s2, s3 = 10.0, 10.0 + Lc, 10.0 + Lc + Lh, 10.0 + 2 * Lc + Lh
    k0 = 2 * np.pi * Y / Lc**2

    def kappa(s):
        if s0 <= s < s1:
            return k0 * np.sin(2 * np.pi * (s - s0) / Lc)
        if s2 <= s < s3:
            return -k0 * np.sin(2 * np.pi * (s - s2) / Lc)
        return 0.0

    def cyclo(u):
        return Y * (u - np.sin(2 * np.pi * u) / (2 * np.pi))

    def y_ref(s):
        if s < s0:
            return 0.0
        if s < s1:
            return cyclo((s - s0) / Lc)
        if s < s2:
            return Y
        if s < s3:
            return Y - cyclo((s - s2) / Lc)
        return 0.0

    return kappa, y_ref, s3 + 20.0


# ---------------------------------------------------------------- simulation
def simulate(U, loi):
    A, B = state_space(U)
    x1, u1 = steady_turn(U, 1.0)                 # linéaire en kappa
    kappa, y_ref, s_fin = double_lane_change(U)
    kp, kd = dtc_gains()
    K = lqr_gain(U)

    def commande(t, x):
        k = kappa(U * t)
        if loi == "DTC":
            return np.array([k * u1[0], -kp * (x[2] - k * x1[2]) - kd * x[3]])
        return k * u1 - K @ (x - k * x1)

    def f(t, z):
        x = z[:4]
        u = commande(t, x)
        psi = z[4]
        return np.concatenate([A @ x + B @ u, [x[1], U * psi + x[0]]])

    t = np.arange(0.0, s_fin / U, 0.005)
    sol = solve_ivp(f, (t[0], t[-1]), np.zeros(6), t_eval=t, max_step=0.005, rtol=1e-8)
    X = sol.y[:4].T
    Ucmd = np.array([commande(ti, xi) for ti, xi in zip(sol.t, X)])
    k = np.array([kappa(U * ti) for ti in sol.t])
    dX = X @ A.T + Ucmd @ B.T
    ay_cdg = dX[:, 0] + U * X[:, 1] + P.h * dX[:, 3]     # a_y au sol + h.phi''
    return dict(
        a_ressentie=(ay_cdg - G * X[:, 2]) / G,  # accél. latérale au CdG, repère caisse [g]
        t=sol.t, phi=X[:, 2], p=X[:, 3], phi_ss=k * x1[2],
        delta=Ucmd[:, 0], delta_ss=k * u1[0], Tt=Ucmd[:, 1],
        y=sol.y[5], y_ref=np.array([y_ref(U * ti) for ti in sol.t]),
    )


def metriques(r):
    return dict(
        ltr=np.abs(ltr(r["Tt"])).max(),
        tilt_err=np.degrees(np.abs(r["phi"] - r["phi_ss"]).max()),
        a_ress=np.abs(r["a_ressentie"]).max(),
        ddelta=np.degrees(np.abs(r["delta"] - r["delta_ss"]).max()),
        y_err=np.abs(r["y"] - r["y_ref"]).max(),
        rate=np.degrees(np.abs(r["p"]).max()),
    )
