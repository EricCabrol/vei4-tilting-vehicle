"""Exporte les essais du Lot 2b (FMU M2) pour l'animation 3D Three.js (viz/index.html).

Usage : uv run python -m viz.export_runs      (environ 6 min)
Sortie : viz/data/runs.json

Même scénarios et mêmes lois que mpc/run_lot2b.py, avec en plus la pose complète
de la caisse, l'angle des traverses et les efforts par roue (PlanteM2.VIZ).
"""
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from cad.vei4_cad import G_
from m1.params import G, P
from m1.sim import double_lane_change
from mpc.conduite import Conducteur, echelon, metriques, simuler, sinus_palier
from mpc.reference import ModeleReference

# Repris de mpc/run_lot2b.py (qui lance toute l'étude à l'import)
LOIS = {"DTC": ("DTC", 0.0), "LQR": ("LQR", 0.0),
        "MPC volant figé": ("MPC", 0.0), "MPC volant extrapolé": ("MPC", 0.3)}
AVANCE = 1.0


def chemin(U):
    kap, y_ref, s_fin = double_lane_change(U)
    return (lambda X: y_ref(X - U * AVANCE)), (lambda X: kap(X - U * AVANCE)), s_fin / U + AVANCE + 1.0


OUT = Path(__file__).resolve().parent / "data" / "runs.json"
PAS = 2                     # 100 Hz -> 50 Hz
CANAUX = ["t", "dv", "braq", "r", "r_ref", "phi", "p", "psi", "X", "Y", "z", "theta", "q_f", "q_r",
          "vy", "a_tete", "LTR_f", "LTR_r", "Tt",
          "Fz_AVG", "Fz_AVD", "Fz_ARG", "Fz_ARD", "Fy_AVG", "Fy_AVD", "Fy_ARG", "Fy_ARD"]


def verdict(m):
    if m["phi"] > 60:
        return "chavire"
    if m["fz_min"] < 1:
        return "roue levée"
    return "4 roues au sol"


def essai(ident, scenario, v_kmh, nom, r, y_chemin=None):
    m = metriques(r, y_chemin)
    run = dict(
        id=ident, scenario=scenario, v_kmh=v_kmh, loi=nom, verdict=verdict(m),
        metriques={k: round(float(m[k]), 3) for k in ("ltr", "fz_min", "a_tete", "phi", "volant")
                   if k in m and np.isfinite(m[k])},
        canaux={c: np.round(r[c][::PAS], 4).tolist() for c in CANAUX},
    )
    if y_chemin is not None:
        run["metriques"]["e_y"] = round(float(m["e_y"]), 3)
        X = np.arange(-20.0, r["X"].max() + 40.0, 0.5)
        run["chemin"] = {"X": X.tolist(), "Y": np.round([y_chemin(x) for x in X], 4).tolist()}
    print(f"{ident:32s} {run['verdict']:15s} LTR {m['ltr']:.2f}  phi {m['phi']:.0f}°", flush=True)
    return run


runs = []
for v_kmh in (30, 50, 80):
    U = v_kmh / 3.6
    for nom in LOIS:
        loi, t_ext = LOIS[nom]
        yc, kc, t_fin = chemin(U)
        r = simuler(U, loi, Conducteur(U, yc, kc, ModeleReference(U).gain), t_fin, plante="M2",
                    t_ext=t_ext, viz=True)
        runs.append(essai(f"dlc-{v_kmh}-{nom}", "dlc", v_kmh, nom, r, yc))

U = 80 / 3.6
A_swd = 6.5 * 0.3 * G / U / ModeleReference(U).gain
A_ech = 0.4 * G / U / ModeleReference(U).gain
for nom, (loi, t_ext) in LOIS.items():
    r = simuler(U, loi, sinus_palier(A_swd), 5.0, plante="M2", t_ext=t_ext, viz=True)
    runs.append(essai(f"swd-80-{nom}", "swd", 80, nom, r))
for nom, (loi, t_ext) in LOIS.items():
    r = simuler(U, loi, echelon(A_ech), 4.0, plante="M2", t_ext=t_ext, viz=True)
    runs.append(essai(f"ech-80-{nom}", "echelon", 80, nom, r))

geo = {**asdict(G_), "L": G_.L, "voie": P.voie, "h_cdg": P.h, "phi_max_deg": P.phi_max_deg,
       "Fz_statique": P.m * G / 4}
OUT.parent.mkdir(exist_ok=True)
OUT.write_text(json.dumps({"geo": geo, "runs": runs}, separators=(",", ":")), encoding="utf-8")
print(f"{len(runs)} essais -> {OUT} ({OUT.stat().st_size / 1e6:.1f} Mo)")
