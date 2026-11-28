"""Lot 2b : véhicule CONDUIT. DTC, LQR et MPC sur intention, sur la FMU M2.

1. Double changement de voie avec un conducteur simulé (30, 50, 80 km/h)
2. Sinus avec palier (UN R140 / FMVSS 126), 80 km/h
3. Échelon de volant (ISO 7401), 80 km/h, 0,4 g
4. Compromis réactivité / marge (M1, 50 km/h) : poids du suivi de lacet

Usage : uv run python -m mpc.run_lot2b   (environ 10 min)
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from m1.params import G
from m1.sim import double_lane_change
from mpc.conduite import (Conducteur, echelon, metriques, metriques_echelon,
                          metriques_sinus_palier, simuler, sinus_palier)
from mpc.intention import ReglagesIntention
from mpc.reference import ModeleReference

FIG = Path(__file__).resolve().parent.parent / "figures"
LOIS = {"DTC": ("DTC", 0.0), "LQR": ("LQR", 0.0),
        "MPC volant figé": ("MPC", 0.0), "MPC volant extrapolé": ("MPC", 0.3)}
COUL = {"DTC": "C1", "LQR": "C0", "MPC volant figé": "C4", "MPC volant extrapolé": "C2"}
AVANCE = 1.0      # s de ligne droite ajoutées avant le scénario, pour que le conducteur soit posé


def chemin(U):
    kap, y_ref, s_fin = double_lane_change(U)
    return (lambda X: y_ref(X - U * AVANCE)), (lambda X: kap(X - U * AVANCE)), s_fin / U + AVANCE + 1.0


def dlc(U, nom, plante="M2", reg=None):
    loi, t_ext = LOIS[nom]
    yc, kc, t_fin = chemin(U)
    ref = ModeleReference(U)
    return simuler(U, loi, Conducteur(U, yc, kc, ref.gain), t_fin, plante=plante, t_ext=t_ext, reg=reg)


def fmt(x, n=2):
    return "—" if x is None or not np.isfinite(x) else f"{x:.{n}f}"


lignes = []
# ---------------------------------------------------------------- 1. double changement de voie
res_dlc = {}
lignes += ["## Double changement de voie, conducteur simulé (M2)", "",
           "| Vitesse | Loi | LTR max | Charge de roue mini | Accél. tête max | Inclinaison max | Écart trajectoire | Volant max | QP moyen / max |",
           "| --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
for v_kmh in (30, 50, 80):
    U = v_kmh / 3.6
    for nom in LOIS:
        r = res_dlc[(v_kmh, nom)] = dlc(U, nom)
        m = metriques(r, chemin(U)[0])
        qp = f"{m['qp'][0]:.0f} / {m['qp'][1]:.0f} ms" if "qp" in m else "—"
        lignes.append(f"| {v_kmh} km/h | {nom} | {m['ltr']:.2f} | {m['fz_min']:.0f} N | {m['a_tete']:.2f} g "
                      f"| {m['phi']:.0f}° | {m['e_y']:.2f} m | {m['volant']:.0f}° | {qp} |")
        print(lignes[-1], flush=True)

# ---------------------------------------------------------------- 2. sinus avec palier
U = 80 / 3.6
A_swd = 6.5 * 0.3 * G / U / ModeleReference(U).gain       # 6,5 x l'angle volant donnant 0,3 g
res_swd = {}
lignes += ["", f"## Sinus avec palier, 80 km/h, amplitude volant {np.degrees(A_swd):.0f}° (M2)", "",
           "| Loi | Lacet à T0 + 1 s (≤ 0,35) | Lacet à T0 + 1,75 s (≤ 0,20) | Déport à 1,07 s (≥ 1,83 m) | LTR max | Charge de roue mini | Inclinaison max |",
           "| --- | --- | --- | --- | --- | --- | --- |"]
for nom, (loi, t_ext) in LOIS.items():
    r = res_swd[nom] = simuler(U, loi, sinus_palier(A_swd), 5.0, plante="M2", t_ext=t_ext)
    s, m = metriques_sinus_palier(r), metriques(r)
    lignes.append(f"| {nom} | {s['rr_1s']:.2f} | {s['rr_175s']:.2f} | {s['deport']:.2f} m | {m['ltr']:.2f} "
                  f"| {m['fz_min']:.0f} N | {m['phi']:.0f}° |")
    print(lignes[-1], flush=True)

# ---------------------------------------------------------------- 3. échelon
A_ech = 0.4 * G / U / ModeleReference(U).gain
res_ech = {}
lignes += ["", f"## Échelon de volant, 80 km/h, {np.degrees(A_ech):.0f}° (0,4 g visés) (M2)", "",
           "| Loi | Temps de réponse du lacet | Dépassement | LTR max | Accél. tête max |",
           "| --- | --- | --- | --- | --- |"]
for nom, (loi, t_ext) in LOIS.items():
    r = res_ech[nom] = simuler(U, loi, echelon(A_ech), 4.0, plante="M2", t_ext=t_ext)
    e, m = metriques_echelon(r), metriques(r)
    lignes.append(f"| {nom} | {e['t_rep']:.2f} s | {100 * e['depassement']:.0f} % | {m['ltr']:.2f} | {m['a_tete']:.2f} g |")
    print(lignes[-1], flush=True)
ref_seul = ModeleReference(U)
t_ref = np.arange(0, 2, 0.01)
r_ref = np.array([ref_seul.pas(A_ech, 0.01) for _ in t_ref])
t90_ref = t_ref[np.argmax(r_ref >= 0.9 * ref_seul.cible(A_ech))] - 0.05
lignes.append(f"\n*Modèle de référence seul : 90 % du lacet final en {t90_ref:.2f} s.*")

# ---------------------------------------------------------------- 4. compromis (M1)
U = 50 / 3.6
E_R = [0.02, 0.03, 0.045, 0.06, 0.08, 0.10, 0.13]
comp = {mode: [] for mode in ("MPC volant figé", "MPC volant extrapolé")}
A_ech50 = 0.4 * G / U / ModeleReference(U).gain
for mode in comp:
    for er in E_R:
        reg = ReglagesIntention(e_r=er)
        m = metriques(dlc(U, mode, plante="M1", reg=reg), chemin(U)[0])
        e = metriques_echelon(simuler(U, "MPC", echelon(A_ech50), 4.0, t_ext=LOIS[mode][1], reg=reg))
        comp[mode].append((m["ltr"], m["e_y"], e["t_rep"]))
    print("compromis", mode, comp[mode], flush=True)
base = {nom: metriques(dlc(U, nom, plante="M1"), chemin(U)[0]) for nom in ("DTC", "LQR")}

# ---------------------------------------------------------------- figures
v = 50
fig, ax = plt.subplots(6, 1, figsize=(10, 15), sharex=True)
for nom in LOIS:
    r, c = res_dlc[(v, nom)], COUL[nom]
    ax[0].plot(r["t"], r["Y"], c, label=nom)
    ax[1].plot(r["t"], np.degrees(r["dv"]), c, label=nom)
    ax[2].plot(r["t"], r["r"], c, label=nom)
    ax[3].plot(r["t"], np.degrees(r["phi"]), c, label=nom)
    ax[4].plot(r["t"], np.maximum(np.abs(r["LTR_f"]), np.abs(r["LTR_r"])), c, label=nom)
    ax[5].plot(r["t"], r["a_tete"], c, label=nom)
r = res_dlc[(v, "MPC volant extrapolé")]
ax[0].plot(r["t"], [chemin(v / 3.6)[0](x) for x in r["X"]], "k:", label="chemin (vu par le conducteur)")
ax[2].plot(r["t"], r["r_ref"], "k:", label="r_ref (MPC extrapolé)")
ax[4].axhline(1, color="r", lw=0.8, ls="--")
for a_, lab in zip(ax, ("Position latérale [m]", "Angle volant [°]", "Vitesse de lacet [rad/s]",
                         "Inclinaison [°]", "LTR pire essieu [-]", "Accél. ressentie tête [g]")):
    a_.set_ylabel(lab)
    a_.grid(alpha=0.3)
    a_.legend(fontsize=8, ncol=3, loc="upper right")
ax[5].set_xlabel("Temps [s]")
fig.suptitle("M2, double changement de voie à 50 km/h, conducteur simulé : la commande ne connaît que l'angle volant")
fig.tight_layout()
fig.savefig(FIG / "lot2b_dlc_m2.png", dpi=130)

fig, ax = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
for nom in LOIS:
    r, c = res_swd[nom], COUL[nom]
    ax[0].plot(r["t"], r["r"], c, label=nom)
    ax[1].plot(r["t"], np.degrees(r["phi"]), c, label=nom)
    ax[2].plot(r["t"], np.maximum(np.abs(r["LTR_f"]), np.abs(r["LTR_r"])), c, label=nom)
    ax[3].plot(r["t"], r["vy"], c, label=nom)
r = res_swd["MPC volant extrapolé"]
ax[0].plot(r["t"], r["r_ref"], "k:", label="r_ref (limité à 0,75 μg/U)")
ax[0].set_ylim(-0.8, 0.8)
ax[1].set_ylim(-60, 60)
ax[1].axhline(35, color="k", lw=0.6, ls="--")
ax[1].axhline(-35, color="k", lw=0.6, ls="--")
ax[2].set_ylim(0, 1.1)
ax[3].set_ylim(-3, 3)
for a_, lab in zip(ax, ("Vitesse de lacet [rad/s]", "Inclinaison [°]", "LTR pire essieu [-]", "Vitesse latérale [m/s]")):
    a_.set_ylabel(lab)
    a_.grid(alpha=0.3)
    a_.legend(fontsize=8, ncol=3, loc="upper right")
ax[3].set_xlabel("Temps [s]")
fig.suptitle(f"M2, sinus avec palier à 80 km/h (volant ±{np.degrees(A_swd):.0f}°), actionneurs limités à LTR 0,8")
fig.tight_layout()
fig.savefig(FIG / "lot2b_sinus_palier_m2.png", dpi=130)

fig, ax = plt.subplots(1, 2, figsize=(12, 4.8))
for mode, mk in (("MPC volant figé", "o--"), ("MPC volant extrapolé", "o-")):
    ltr_, ey, trep = np.array(comp[mode]).T
    ax[0].plot(trep, ltr_, mk, color=COUL[mode], label=mode)
    ax[1].plot(trep, ey, mk, color=COUL[mode], label=mode)
    for er, x_, y_ in zip(E_R, trep, ltr_):
        ax[0].annotate(f"{er:g}", (x_, y_), textcoords="offset points", xytext=(4, 4), fontsize=7)
for nom in ("DTC", "LQR"):
    e = metriques_echelon(simuler(U, nom, echelon(A_ech50), 4.0))
    ax[0].plot(e["t_rep"], base[nom]["ltr"], "s", color=COUL[nom], label=nom)
    ax[1].plot(e["t_rep"], base[nom]["e_y"], "s", color=COUL[nom], label=nom)
ax[0].set_ylabel("LTR max, double changement de voie")
ax[1].set_ylabel("Écart de trajectoire max [m]")
for a_ in ax:
    a_.set_xlabel("Temps de réponse du lacet à un échelon [s]")
    a_.grid(alpha=0.3)
    a_.legend(fontsize=8)
fig.suptitle("M1, 50 km/h : réactivité contre marge au renversement (étiquettes : tolérance e_r sur le lacet, rad/s)")
fig.tight_layout()
fig.savefig(FIG / "lot2b_compromis_m1.png", dpi=130)

(FIG / "lot2b_resultats.md").write_text("\n".join(lignes) + "\n", encoding="utf-8")
