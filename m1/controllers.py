"""Lois de commande M1, toutes exprimées autour du virage stabilisé (x_ss, u_ss).

- DTC (Direct Tilt Control) : braquage = consigne conducteur, l'actionneur
  asservit l'inclinaison par un PD. Simple, marche à toute vitesse, coûte du couple.
- LQR : braquage ET couple utilisés ensemble, gains recalculés par vitesse.
  Précurseur du MPC (même critère quadratique, sans contraintes ni anticipation).
"""
import numpy as np
from scipy.linalg import solve_continuous_are

from m1.model import state_space
from m1.params import G, P, Params


def dtc_gains(f_hz: float = 2.0, zeta: float = 0.7, p: Params = P):
    """PD qui place le mode d'inclinaison à f_hz (pendule inversé à l'arrêt)."""
    wn = 2 * np.pi * f_hz
    kp = p.m * G * p.h + p.Ixx_sol * wn**2
    kd = 2 * zeta * wn * p.Ixx_sol
    return kp, kd


# Règle de Bryson : poids = 1 / (écart maximal acceptable)²
ECARTS_X = np.array([0.5, 0.1, np.radians(2.0), 0.3])   # vy [m/s], r [rad/s], phi [rad], p [rad/s]
ECARTS_U = np.array([np.radians(3.0), 300.0])           # delta [rad], Tt [N.m] (LTR ~0.19)


def lqr_gain(U: float, p: Params = P, ecarts_x=ECARTS_X, ecarts_u=ECARTS_U):
    A, B = state_space(U, p)
    Q = np.diag(1 / ecarts_x**2)
    R = np.diag(1 / ecarts_u**2)
    S = solve_continuous_are(A, B, Q, R)
    return np.linalg.solve(R, B.T @ S)       # u = u_ss - K (x - x_ss)
