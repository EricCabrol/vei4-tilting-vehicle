"""M2 : double changement de voie sur la FMU multicorps, comparé au M1 (mêmes lois, même scénario).

Prérequis : m2/build/VEI4_Vehicle.fmu (voir m2/build_fmu.mos).
Usage : uv run python -m m2.run_m2
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from m1.model import ltr
from m1.sim import simulate
from m2.cosim import simulate_m2

FIG = Path(__file__).resolve().parent.parent / "figures"


def metriques(r, ltr_mesure):
    return dict(
        ltr=np.abs(ltr_mesure).max(),
        a_ress=np.abs(r["a_ressentie"]).max(),
        tilt_err=np.degrees(np.abs(r["phi"] - r["phi_ss"]).max()),
        ddelta=np.degrees(np.abs(r["delta"] - r["delta_ss"]).max()),
        y_err=np.abs(r["y"] - r["y_ref"]).max(),
    )


vitesses = (30, 50, 80)
res = {}
for v_kmh in vitesses:
    U = v_kmh / 3.6
    for loi in ("DTC", "LQR"):
        r1 = simulate(U, loi)
        r2 = simulate_m2(U, loi)
        res[(v_kmh, loi)] = (r1, r2)
        print(f"{v_kmh} km/h {loi} : fait", flush=True)

# ---------------------------------------------------------------- figure de comparaison à 50 km/h
fig, ax = plt.subplots(4, 2, figsize=(13, 10), sharex=True)
for j, loi in enumerate(("DTC", "LQR")):
    r1, r2 = res[(50, loi)]
    ax[0, j].plot(r1["t"], r1["y"], "C1", label="M1 linéaire")
    ax[0, j].plot(r2["t"], r2["y"], "C0", label="M2 multicorps")
    ax[0, j].plot(r2["t"], r2["y_ref"], "k:", label="trajectoire")
    ax[1, j].plot(r1["t"], np.degrees(r1["phi"]), "C1")
    ax[1, j].plot(r2["t"], np.degrees(r2["phi"]), "C0")
    ax[1, j].plot(r2["t"], np.degrees(r2["phi_ss"]), "k:")
    ax[2, j].plot(r1["t"], ltr(r1["Tt"]), "C1", label="M1 : 2.Tt / m.g.voie")
    ax[2, j].plot(r2["t"], r2["LTR_f"], "C0", label="M2 avant (mesuré)")
    ax[2, j].plot(r2["t"], r2["LTR_r"], "C2", label="M2 arrière (mesuré)")
    ax[2, j].axhline(1, color="r", lw=0.8, ls="--")
    ax[2, j].axhline(-1, color="r", lw=0.8, ls="--")
    ax[3, j].plot(r1["t"], np.degrees(r1["delta"]), "C1")
    ax[3, j].plot(r2["t"], np.degrees(r2["delta"]), "C0")
    ax[0, j].set_title(f"{loi}, 50 km/h")
    ax[3, j].set_xlabel("Temps [s]")
for i, lab in enumerate(("Position latérale [m]", "Inclinaison [°]", "LTR [-]", "Braquage [°]")):
    ax[i, 0].set_ylabel(lab)
    for a_ in ax[i]:
        a_.grid(alpha=0.3)
ax[0, 0].legend(fontsize=8)
ax[2, 0].legend(fontsize=8)
fig.suptitle("Double changement de voie 3 m, 0,5 g : modèle linéaire M1 contre modèle multicorps M2 (FMU Modelica)")
fig.tight_layout()
fig.savefig(FIG / "m2_comparaison_m1.png", dpi=130)

# ---------------------------------------------------------------- tableau
print("\n| Vitesse | Loi | LTR max M1 | LTR max M2 | Charge de roue mini M2 | Accél. ressentie M1 / M2 | Écart trajectoire M1 / M2 |")
print("| --- | --- | --- | --- | --- | --- | --- |")
for (v_kmh, loi), (r1, r2) in res.items():
    m1 = metriques(r1, ltr(r1["Tt"]))
    m2 = metriques(r2, np.maximum(np.abs(r2["LTR_f"]), np.abs(r2["LTR_r"])))
    print(f"| {v_kmh} km/h | {loi} | {m1['ltr']:.2f} | {m2['ltr']:.2f} | {r2['Fz_min'].min():.0f} N "
          f"| {m1['a_ress']:.2f} / {m2['a_ress']:.2f} g | {m1['y_err']:.2f} / {m2['y_err']:.2f} m |")
