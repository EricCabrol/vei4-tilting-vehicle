"""M1 : analyse de stabilité et double changement de voie, DTC contre LQR.

Usage : uv run python -m m1.run_m1
Figures dans figures/, tableau de résultats Markdown sur la sortie standard.
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import solve_ivp

from m1.controllers import dtc_gains, lqr_gain
from m1.model import ltr, state_space, steady_turn
from m1.params import G, P

FIG = Path(__file__).resolve().parent.parent / "figures"
FIG.mkdir(exist_ok=True)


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


# ---------------------------------------------------------------- 1. pôles
vitesses = np.linspace(3.0, 90.0, 175) / 3.6
poles_libre = np.array([np.linalg.eigvals(state_space(U)[0]) for U in vitesses])
poles_lqr = np.array([np.linalg.eigvals(state_space(U)[0] - state_space(U)[1] @ lqr_gain(U))
                      for U in vitesses])

fig, ax = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
for a_, poles, titre in ((ax[0], poles_libre, "Inclinaison libre (Tt = 0, braquage fixe)"),
                         (ax[1], poles_lqr, "Boucle fermée LQR (braquage + couple)")):
    for i in range(4):
        a_.plot(vitesses * 3.6, poles[:, i].real, ".", ms=2, color="C0")
    a_.axhline(0, color="k", lw=0.8)
    a_.set_title(titre)
    a_.set_xlabel("Vitesse [km/h]")
    a_.set_ylim(-30, 8)
    a_.grid(alpha=0.3)
ax[0].set_ylabel("Partie réelle des pôles [1/s]")
ax[0].annotate("mode de chute (pendule inversé), instable à toute vitesse", xy=(70, 3.6),
               xytext=(8, 0.8), fontsize=9, arrowprops=dict(arrowstyle="->"))
fig.tight_layout()
fig.savefig(FIG / "m1_poles.png", dpi=130)

# ---------------------------------------------------------------- 2. double changement de voie
v_demo = (15, 30, 50, 80)
fig, ax = plt.subplots(4, len(v_demo), figsize=(15, 10), sharex="col")
resultats = {}
for j, v_kmh in enumerate(v_demo):
    U = v_kmh / 3.6
    for loi, c in (("DTC", "C1"), ("LQR", "C0")):
        r = simulate(U, loi)
        resultats[(v_kmh, loi)] = metriques(r)
        ax[0, j].plot(r["t"], r["y"], c, label=loi)
        ax[1, j].plot(r["t"], np.degrees(r["phi"]), c, label=loi)
        ax[2, j].plot(r["t"], ltr(r["Tt"]), c, label=loi)
        ax[3, j].plot(r["t"], np.degrees(r["delta"]), c, label=loi)
    ax[0, j].plot(r["t"], r["y_ref"], "k:", label="trajectoire")
    ax[1, j].plot(r["t"], np.degrees(r["phi_ss"]), "k:", label="équilibre")
    ax[3, j].plot(r["t"], np.degrees(r["delta_ss"]), "k:", label="consigne SBW")
    ax[0, j].set_title(f"{v_kmh} km/h")
    ax[3, j].set_xlabel("Temps [s]")
for i, lab in enumerate(("Position latérale [m]", "Inclinaison [°]", "LTR [-]", "Braquage [°]")):
    ax[i, 0].set_ylabel(lab)
    for a_ in ax[i]:
        a_.grid(alpha=0.3)
ax[0, 0].legend(fontsize=8)
ax[1, 0].legend(fontsize=8)
ax[3, 0].legend(fontsize=8)
fig.suptitle("Double changement de voie 3 m, 0,5 g crête (R ≥ 10 m) : DTC (PD sur l'inclinaison) contre LQR (braquage + couple)")
fig.tight_layout()
fig.savefig(FIG / "m1_double_changement_voie.png", dpi=130)

# ---------------------------------------------------------------- 3. balayage en vitesse
v_balayage = np.arange(5, 95, 5)
balayage = {loi: [metriques(simulate(v / 3.6, loi)) for v in v_balayage] for loi in ("DTC", "LQR")}
fig, ax = plt.subplots(1, 2, figsize=(11, 4))
for loi, c in (("DTC", "C1"), ("LQR", "C0")):
    ax[0].plot(v_balayage, [m["ltr"] for m in balayage[loi]], "o-", color=c, label=loi)
ax[0].set_ylabel("LTR max [-]")
ax[0].set_title("Transfert de charge maximal")
ax[1].plot(v_balayage, [m["ddelta"] for m in balayage["LQR"]], "o-", color="C0")
ax[1].set_ylabel("Correction de braquage max [°]")
ax[1].set_title("Part du braquage dans la commande LQR")
for a_ in ax:
    a_.set_xlabel("Vitesse [km/h]")
    a_.grid(alpha=0.3)
ax[0].legend()
fig.tight_layout()
fig.savefig(FIG / "m1_balayage_vitesse.png", dpi=130)

# ---------------------------------------------------------------- tableau
print("| Vitesse | Loi | LTR max | Accél. ressentie max | Erreur inclinaison max | Correction braquage max | Écart trajectoire max | Vitesse inclinaison max |")
print("| --- | --- | --- | --- | --- | --- | --- | --- |")
for (v_kmh, loi), m in resultats.items():
    print(f"| {v_kmh} km/h | {loi} | {m['ltr']:.2f} | {m['a_ress']:.2f} g | {m['tilt_err']:.1f}° | {m['ddelta']:.2f}° "
          f"| {m['y_err']:.2f} m | {m['rate']:.0f} °/s |")
print(f"\nPôle instable max (inclinaison libre) : {poles_libre.real.max():.2f} 1/s")
print(f"Pôle le plus lent en LQR : {poles_lqr.real.max():.2f} 1/s")
