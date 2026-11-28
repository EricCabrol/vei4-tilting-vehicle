"""Lot 2 : DTC, LQR et MPC sur le modèle multicorps M2 (FMU), double changement de voie.

Usage : uv run python -m mpc.run_mpc   (environ 4 min)
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from m1.params import G, P
from m2.cosim import simulate_m2

FIG = Path(__file__).resolve().parent.parent / "figures"
H_TETE = 1.10          # hauteur de la tête de l'occupant [m]
COUL = {"DTC": "C1", "LQR": "C0", "MPC": "C2"}


def a_tete(r):
    """Accél. latérale ressentie à la tête = au CdG + (h_tête - h).phi''."""
    return r["a_ressentie"] + (H_TETE - P.h) * np.gradient(r["p"], r["t"]) / G


def ltr_pire(r):
    return np.maximum(np.abs(r["LTR_f"]), np.abs(r["LTR_r"]))


res = {}
for v_kmh in (30, 50, 80):
    for loi in ("DTC", "LQR", "MPC"):
        res[(v_kmh, loi)] = simulate_m2(v_kmh / 3.6, loi)
        print(f"{v_kmh} km/h {loi} : fait", flush=True)

# ---------------------------------------------------------------- figure 50 km/h
fig, ax = plt.subplots(5, 1, figsize=(10, 13), sharex=True)
for loi in ("DTC", "LQR", "MPC"):
    r = res[(50, loi)]
    c = COUL[loi]
    ax[0].plot(r["t"], r["y"], c, label=loi)
    ax[1].plot(r["t"], np.degrees(r["phi"]), c, label=loi)
    ax[2].plot(r["t"], r["a_ressentie"], c, label=f"{loi} (CdG)")
    ax[2].plot(r["t"], a_tete(r), c, ls="--", lw=0.9, label=f"{loi} (tête)")
    ax[3].plot(r["t"], ltr_pire(r), c, label=loi)
    ax[4].plot(r["t"], np.degrees(r["delta"]), c, label=loi)
r = res[(50, "MPC")]
ax[0].plot(r["t"], r["y_ref"], "k:", label="trajectoire")
ax[1].plot(r["t"], np.degrees(r["phi_ss"]), "k:", label="équilibre (roues)")
ax[3].axhline(1, color="r", lw=0.8, ls="--")
for a_, lab in zip(ax, ("Position latérale [m]", "Inclinaison [°]", "Accél. ressentie [g]",
                         "LTR pire essieu [-]", "Braquage [°]")):
    a_.set_ylabel(lab)
    a_.grid(alpha=0.3)
    a_.legend(fontsize=8, ncol=3, loc="upper right")
ax[4].set_xlabel("Temps [s]")
fig.suptitle("Modèle multicorps M2, double changement de voie 3 m, 0,5 g, 50 km/h : DTC, LQR et MPC")
fig.tight_layout()
fig.savefig(FIG / "mpc_comparaison_m2.png", dpi=130)

# ---------------------------------------------------------------- tableau
print("\n| Vitesse | Loi | LTR max | Charge de roue mini | Accél. CdG / tête | Écart trajectoire | Vitesse d'inclinaison max | QP moyen / max |")
print("| --- | --- | --- | --- | --- | --- | --- | --- |")
for (v_kmh, loi), r in res.items():
    qp = f"{r['tsolve'].mean() * 1e3:.0f} / {r['tsolve'].max() * 1e3:.0f} ms" if loi == "MPC" else "—"
    print(f"| {v_kmh} km/h | {loi} | {ltr_pire(r).max():.2f} | {r['Fz_min'].min():.0f} N "
          f"| {np.abs(r['a_ressentie']).max():.2f} / {np.abs(a_tete(r)).max():.2f} g "
          f"| {np.abs(r['y'] - r['y_ref']).max():.2f} m | {np.degrees(np.abs(r['p']).max()):.0f} °/s | {qp} |")
