"""Lot 0 : ordres de grandeur du démonstrateur VEI-4.

Usage : uv run python -m m1.lot0
Affiche des tableaux Markdown, repris dans docs/lot0_hypotheses.md.
"""
import numpy as np

from m1.params import G, P

phi_max = np.radians(P.phi_max_deg)


def ligne(*cells):
    print("| " + " | ".join(str(c) for c in cells) + " |")


print("## Masses\n")
ligne("Grandeur", "Valeur")
ligne("---", "---")
ligne("Masse en charge m", f"{P.m:.0f} kg")
ligne("Masse à vide hors batterie (critère L7e)", f"{P.m_vide - P.m_batterie:.0f} kg")
ligne("Charge essieu AV / AR", f"{P.Fz_f:.0f} N / {P.Fz_r:.0f} N")
ligne("Ixx (CdG) / Ixx (axe au sol) / Izz", f"{P.Ixx:.0f} / {P.Ixx_sol:.0f} / {P.Izz:.0f} kg.m²")

print("\n## Virage compensé : rayon mini à 35°\n")
ay_35 = G * np.tan(phi_max)
ligne("Vitesse", "Rayon mini à 35°", "Accél. latérale")
ligne("---", "---", "---")
for v_kmh in (15, 30, 50, 90):
    v = v_kmh / 3.6
    ligne(f"{v_kmh} km/h", f"{v**2 / ay_35:.1f} m", f"{ay_35 / G:.2f} g")

print("\n## Renversement et décollement de roue\n")
seuil_droit = P.voie / (2 * P.h)
seuil_incl = (P.voie / 2 + P.h * np.sin(phi_max)) / (P.h * np.cos(phi_max))
phi_stat_max = np.degrees(np.arcsin(min(1.0, P.voie / (2 * P.h))))
T_maintien = P.m * G * P.h * np.sin(phi_max)
LTR_arret = 2 * T_maintien / (P.m * G * P.voie)
ligne("Grandeur", "Valeur")
ligne("---", "---")
ligne("Seuil de renversement statique, caisse droite T/2h", f"{seuil_droit:.2f} g")
ligne("Seuil de renversement, caisse inclinée à 35°", f"{seuil_incl:.2f} g (> mu = {P.mu} : glisse avant de basculer)")
ligne("Couple pour tenir 35° à l'arrêt m.g.h.sin(phi)", f"{T_maintien:.0f} N.m")
ligne("LTR correspondant (= 2.T / m.g.voie)", f"{LTR_arret:.2f}")
ligne("Inclinaison max tenable à l'arrêt (LTR = 1)", f"{phi_stat_max:.1f}°")

print("\n## Inclinaison libre : pendule inversé\n")
lam = np.sqrt(P.m * G * P.h / P.Ixx_sol)
ligne("Grandeur", "Valeur")
ligne("---", "---")
ligne("Pôle instable sqrt(m.g.h / Ixx_sol)", f"{lam:.2f} rad/s ({lam / (2 * np.pi):.2f} Hz)")
ligne("Temps de doublement de l'angle", f"{np.log(2) / lam * 1000:.0f} ms")

print("\n## Actionneur : slalom ±35° à 0,5 Hz\n")
w = 2 * np.pi * 0.5
t = np.linspace(0, 2.0, 2001)
phi = phi_max * np.sin(w * t)
dphi = phi_max * w * np.cos(w * t)
ddphi = -phi_max * w**2 * np.sin(w * t)
T_arret = P.Ixx_sol * ddphi - P.m * G * P.h * np.sin(phi)   # gravité non compensée
T_coord = P.Ixx_sol * ddphi                                  # virage parfaitement compensé
ligne("Cas", "Couple crête", "Vitesse crête", "Puissance crête")
ligne("---", "---", "---", "---")
for nom, T in (("À l'arrêt (gravité seule)", T_arret), ("En virage compensé", T_coord)):
    ligne(nom, f"{abs(T).max():.0f} N.m", f"{np.degrees(abs(dphi).max()):.0f} °/s",
          f"{abs(T * dphi).max() / 1000:.2f} kW")

print("\n## Enveloppe dynamique (rotation autour du centre au sol)\n")
y_coin = P.largeur / 2 * np.cos(phi_max) + P.hauteur * np.sin(phi_max)
ligne("Grandeur", "Valeur")
ligne("---", "---")
ligne("Déport latéral du coin de toit à 35°", f"{y_coin:.2f} m (contre {P.largeur / 2:.2f} m droit)")
ligne("Largeur balayée de -35° à +35°", f"{2 * y_coin:.2f} m")

print("\n## Énergie\n")
ligne("Vitesse stabilisée", "Puissance résistante", "Consommation à la roue")
ligne("---", "---", "---")
for v_kmh in (50, 90):
    v = v_kmh / 3.6
    p = 0.5 * P.rho_air * P.cx_s * v**3 + P.crr * P.m * G * v
    ligne(f"{v_kmh} km/h", f"{p / 1000:.1f} kW", f"{p / v / 3.6:.0f} Wh/km")
for wh_km in (60, 70):
    print(f"\nBatterie pour 150 km à {wh_km} Wh/km (cycle urbain, pertes comprises) : {wh_km * 150 / 1000:.1f} kWh")
