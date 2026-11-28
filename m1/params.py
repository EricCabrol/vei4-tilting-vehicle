"""Hypothèses du démonstrateur VEI-4 (véhicule étroit inclinable, 4 roues).

Ce sont NOS hypothèses de concept, tirées d'ordres de grandeur publics
(quadricycles L7e, véhicules inclinables de la littérature), pas des données Jett.
"""
from dataclasses import dataclass

G = 9.81


@dataclass(frozen=True)
class Params:
    # Géométrie [m]
    largeur: float = 0.85        # largeur hors tout (cible publique NTX)
    voie: float = 0.70           # entraxe des roues gauche/droite, par essieu
    longueur: float = 2.60
    hauteur: float = 1.50
    a: float = 1.00              # CdG -> essieu avant
    b: float = 0.90              # CdG -> essieu arrière
    h: float = 0.55              # hauteur du CdG au-dessus de l'axe d'inclinaison (sol)

    # Masses [kg] et inerties [kg.m²]
    m_vide: float = 380.0        # batterie comprise
    m_batterie: float = 60.0
    m_conducteur: float = 80.0
    k_roulis: float = 0.40       # rayon de giration en roulis autour du CdG [m]
    k_lacet: float = 0.78        # rayon de giration en lacet [m]

    # Pneus (linéaires) : rigidités rapportées à la charge de l'essieu [1/rad]
    c_alpha_f: float = 9.0       # dérive avant
    c_alpha_r: float = 11.0      # dérive arrière (>avant -> léger sous-virage)
    c_gamma: float = 0.5         # carrossage (roues qui s'inclinent avec la caisse)

    # Limites
    phi_max_deg: float = 35.0    # inclinaison max (cible publique NTX)
    mu: float = 0.9              # adhérence sol sec

    # Résistance à l'avancement
    cx_s: float = 0.39           # Cx.S [m²] (Cx 0.35, S 1.1 m²)
    crr: float = 0.010
    rho_air: float = 1.2

    @property
    def L(self) -> float:
        return self.a + self.b

    @property
    def m(self) -> float:
        return self.m_vide + self.m_conducteur

    @property
    def Ixx(self) -> float:
        return self.m * self.k_roulis**2

    @property
    def Ixx_sol(self) -> float:
        """Inertie de roulis autour de l'axe d'inclinaison au sol (Huygens)."""
        return self.Ixx + self.m * self.h**2

    @property
    def Izz(self) -> float:
        return self.m * self.k_lacet**2

    @property
    def Fz_f(self) -> float:
        return self.m * G * self.b / self.L

    @property
    def Fz_r(self) -> float:
        return self.m * G * self.a / self.L

    @property
    def Cf(self) -> float:
        return self.c_alpha_f * self.Fz_f

    @property
    def Cr(self) -> float:
        return self.c_alpha_r * self.Fz_r

    @property
    def Cgf(self) -> float:
        return self.c_gamma * self.Fz_f

    @property
    def Cgr(self) -> float:
        return self.c_gamma * self.Fz_r


P = Params()
