"""M1 : analyse de stabilité et double changement de voie, DTC contre LQR.

Usage : uv run python -m m1.run_m1
Figures dans figures/, tableau de résultats Markdown sur la sortie standard.
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from m1.controllers import dtc_gains, lqr_gain
from m1.model import ltr, state_space
from m1.sim import metriques, simulate

FIG = Path(__file__).resolve().parent.parent / "figures"
FIG.mkdir(exist_ok=True)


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
