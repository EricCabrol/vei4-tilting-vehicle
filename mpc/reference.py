"""Modèle de référence (Lot 2b) : angle volant du conducteur -> vitesse de lacet « désirée ».

C'est l'équivalent du modèle de référence d'un ESP. Il décrit la voiture que le
conducteur croit conduire :
- gain statique d'une voiture légèrement sous-vireuse (vitesse caractéristique v_ch) :
      r_cible = U . (delta_v / i_s) / (L . (1 + (U / v_ch)^2))
- limite d'adhérence : |r_cible| <= k_adh . mu . g / U (c'est elle qui protège, comme un ESP) ;
- dynamique du second ordre (f_n, zeta) : le lacet s'établit en 0,2 à 0,3 s.

Le steer-by-wire découple le volant des roues. La commande connaît donc l'intention
AVANT que le véhicule ait répondu, et peut s'en servir pour incliner d'abord.
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.linalg import expm

from m1.params import G, P, Params


@dataclass
class ModeleReference:
    U: float
    i_s: float = 12.0          # démultiplication volant / roues (voiture citadine : 14 à 16)
    v_ch: float = 25.0         # vitesse caractéristique [m/s] (90 km/h, sous-virage modéré)
    f_n: float = 1.5           # fréquence propre de la réponse en lacet [Hz]
    zeta: float = 0.8
    k_adh: float = 0.75        # part de l'adhérence que le conducteur peut demander (0,85 : pneus saturés sur M2)
    p: Params = P
    z: np.ndarray = field(default_factory=lambda: np.zeros(2))   # [r_ref, r_ref']

    @property
    def gain(self):
        """Gain statique r / delta_v [1/s]."""
        return self.U / (self.i_s * self.p.L * (1 + (self.U / self.v_ch) ** 2))

    @property
    def r_max(self):
        return self.k_adh * self.p.mu * G / self.U

    def cible(self, dv):
        return np.clip(self.gain * dv, -self.r_max, self.r_max)

    def _discret(self, dt):
        wn = 2 * np.pi * self.f_n
        M = np.zeros((3, 3))
        M[0, 1] = 1.0
        M[1, :] = [-wn**2, -2 * self.zeta * wn, wn**2]
        Md = expm(M * dt)
        return Md[:2, :2], Md[:2, 2]

    def pas(self, dv, dt):
        """Avance d'un pas avec l'angle volant dv [rad] ; renvoie r_ref."""
        Ad, Bd = self._discret(dt)
        self.z = Ad @ self.z + Bd * self.cible(dv)
        return self.z[0]

    def horizon(self, dv, d_dv, N, dt, t_ext=0.0):
        """r_ref prédit sur N pas (N+1 valeurs, la première est l'actuelle).

        Hypothèse sur la demande future : volant figé (t_ext = 0), ou extrapolé à
        vitesse de rotation constante pendant t_ext, puis figé.
        """
        Ad, Bd = self._discret(dt)
        z = self.z.copy()
        r = [z[0]]
        for k in range(N):
            z = Ad @ z + Bd * self.cible(dv + d_dv * min(k * dt, t_ext))
            r.append(z[0])
        return np.array(r)
