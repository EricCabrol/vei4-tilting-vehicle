"""M1 : modèle linéaire « bicyclette + pendule inversé » à vitesse constante U.

États    x = [vy, r, phi, p]   vitesse latérale, vitesse de lacet, inclinaison, vitesse d'inclinaison
Entrées  u = [delta, Tt]       braquage roues avant (SBW), couple d'inclinaison (actionneur)

Hypothèses : toute la masse s'incline autour d'un axe au sol, petits angles,
pneus linéaires (dérive + carrossage, les roues s'inclinent avec la caisse),
Ixz négligé. phi > 0 = caisse penchée vers la gauche (+y), r > 0 = virage à gauche.

Équations (a_y = vy' + U.r) :
    m (a_y + h.phi'')            = Fyf + Fyr
    Izz r'                       = a.Fyf - b.Fyr
    Ixx_sol phi'' + m.h.a_y      = m.g.h.phi + Tt
avec Fyf = Cf (delta - (vy + a.r)/U) + Cgf.phi,  Fyr = -Cr (vy - b.r)/U + Cgr.phi

Bilan de roulis du véhicule entier : (Fz_droite - Fz_gauche).voie/2 = Tt,
d'où LTR = 2.Tt / (m.g.voie) : le couple d'inclinaison EST le transfert de charge.
"""
import numpy as np

from m1.params import G, P, Params


def _matrices(U: float, p: Params = P):
    m, h, a, b = p.m, p.h, p.a, p.b
    Cf, Cr, Cgf, Cgr = p.Cf, p.Cr, p.Cgf, p.Cgr
    M = np.array([
        [m, 0, 0, m * h],
        [0, p.Izz, 0, 0],
        [0, 0, 1, 0],
        [m * h, 0, 0, p.Ixx_sol],
    ])
    K = np.array([
        [-(Cf + Cr) / U, -(a * Cf - b * Cr) / U - m * U, Cgf + Cgr, 0],
        [-(a * Cf - b * Cr) / U, -(a**2 * Cf + b**2 * Cr) / U, a * Cgf - b * Cgr, 0],
        [0, 0, 0, 1],
        [0, -m * h * U, m * G * h, 0],
    ])
    Bu = np.array([
        [Cf, 0],
        [a * Cf, 0],
        [0, 0],
        [0, 1],
    ])
    return M, K, Bu


def state_space(U: float, p: Params = P):
    """Renvoie (A, B) tels que x' = A x + B u."""
    M, K, Bu = _matrices(U, p)
    Minv = np.linalg.inv(M)
    return Minv @ K, Minv @ Bu


def steady_turn(U: float, kappa: float, p: Params = P):
    """Virage stabilisé de courbure kappa sans couple d'inclinaison (Tt = 0).

    Inconnues vy, phi, delta ; r = U.kappa et p = 0 imposés.
    Renvoie (x_ss, u_ss).
    """
    _, K, Bu = _matrices(U, p)
    r = U * kappa
    rows = [0, 1, 3]                        # équations latérale, lacet, roulis
    # K[:, [vy, phi]] . [vy, phi] + Bu[:, delta] . delta = -K[:, r] . r
    A_ss = np.column_stack([K[rows, 0], K[rows, 2], Bu[rows, 0]])
    vy, phi, delta = np.linalg.solve(A_ss, -K[rows, 1] * r)
    return np.array([vy, r, phi, 0.0]), np.array([delta, 0.0])


def ltr(Tt, p: Params = P):
    """Load Transfer Ratio : 0 = charges égales, ±1 = une roue décolle."""
    return 2 * np.asarray(Tt) / (p.m * G * p.voie)
