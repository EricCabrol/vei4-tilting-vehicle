"""Simulation du MPC en boucle fermée sur le M1 (plante linéaire discrétisée exactement)."""
import time

import numpy as np

from m1.model import steady_turn
from m1.params import G, P
from m1.sim import double_lane_change
from mpc.controller import MPC, Reglages, modele_augmente


def cap_ref(y_ref, s, ds=0.05):
    return np.arctan((y_ref(s + ds) - y_ref(s - ds)) / (2 * ds))


def horizon_courbure(kappa, s, U, reg):
    return np.array([kappa(s + U * reg.dt * k) for k in range(reg.N)])


def simulate_mpc_m1(U, reg: Reglages = Reglages(), dt=0.01):
    kappa, y_ref, s_fin = double_lane_change(U)
    x1, u1 = steady_turn(U, 1.0)
    Ad, Bd, Ed, Ca, Da = modele_augmente(U, dt)
    ctrl = MPC(U, reg)
    every = round(reg.dt / dt)
    x = np.zeros(6)
    u = np.zeros(2)
    hist = {n: [] for n in ("t", "x", "u", "k", "s", "a", "tsolve")}
    n_pas = int(s_fin / U / dt)
    for i in range(n_pas):
        t = i * dt
        s = U * t
        if i % every == 0:
            t0 = time.perf_counter()
            u = ctrl(x, horizon_courbure(kappa, s, U, reg))
            hist["tsolve"].append(time.perf_counter() - t0)
        k = kappa(s)
        hist["t"].append(t)
        hist["x"].append(x.copy())
        hist["u"].append(u.copy())
        hist["k"].append(k)
        hist["s"].append(s)
        hist["a"].append(Ca @ x + Da @ u)
        x = Ad @ x + Bd @ u + Ed * k
    X = np.array(hist["x"])
    Uc = np.array(hist["u"])
    k = np.array(hist["k"])
    s = np.array(hist["s"])
    return dict(
        t=np.array(hist["t"]), phi=X[:, 2], p=X[:, 3], phi_ss=k * x1[2],
        delta=Uc[:, 0], delta_ss=k * u1[0], Tt=Uc[:, 1],
        y=np.array([y_ref(si) for si in s]) + X[:, 4], y_ref=np.array([y_ref(si) for si in s]),
        a_ressentie=np.array(hist["a"]), tsolve=np.array(hist["tsolve"]),
    )
