# M1 : modèle linéaire, stabilité et commande DTC / LQR

*Version du 28/11/2026. Code : `m1/model.py`, `m1/controllers.py`, `m1/run_m1.py`. Lancement : `uv run python -m m1.run_m1`.*

## 1. Modèle

Modèle « bicyclette + pendule inversé » à vitesse constante U, 4 états et 2 commandes :

- états : vitesse latérale `vy`, vitesse de lacet `r`, inclinaison `phi`, vitesse d'inclinaison `p` ;
- commandes : braquage avant `delta` (SBW), couple d'inclinaison `Tt`.

```
m (a_y + h·φ̈)              = Fyf + Fyr                 (latéral)
Izz ṙ                      = a·Fyf − b·Fyr             (lacet)
Ixx_sol φ̈ + m·h·a_y        = m·g·h·φ + Tt              (roulis autour de l'axe au sol)
Fyf = Cf (δ − (vy + a·r)/U) + Cγf·φ     Fyr = −Cr (vy − b·r)/U + Cγr·φ
```

Résultat clé du bilan de roulis : **LTR = 2·Tt / (m·g·voie)**. Minimiser le couple d'inclinaison revient à minimiser le transfert de charge, donc le risque de décollement de roue.

Toutes les lois de commande travaillent autour du **virage stabilisé sans couple** (x_ss, u_ss), calculé pour la courbure demandée par le conducteur via le SBW. Ce virage correspond à φ_ss = U²κ/g : la caisse est penchée de façon à annuler l'accélération ressentie.

## 2. Stabilité en boucle ouverte

![Pôles](../figures/m1_poles.png)

Avec l'inclinaison libre (Tt = 0), un pôle reste à **+3,4 à +3,65 1/s quelle que soit la vitesse**. Contrairement à un deux-roues, ce modèle à 4 roues n'a ni chasse ni effet gyroscopique : il n'est autostable à aucune vitesse. La boucle d'inclinaison est donc **critique pour la sécurité**, en permanence. Le LQR stabilise tous les modes (pôle le plus lent : −5,7 1/s).

## 3. Double changement de voie : DTC contre LQR

Scénario : décalage de 3 m aller-retour, transitions en cycloïde (courbure continue), 0,5 g crête, rayon ≥ 10 m.

- **DTC** : le braquage suit la consigne SBW et un PD (2 Hz, ζ = 0,7) asservit l'inclinaison sur φ_ss.
- **LQR** : braquage et couple sont calculés ensemble. Les poids suivent la règle de Bryson (2° d'erreur d'inclinaison, 3° de correction de braquage, 300 N·m), et les gains sont recalculés à chaque vitesse.

![Double changement de voie](../figures/m1_double_changement_voie.png)

| Vitesse | Loi | LTR max | Accél. ressentie max | Erreur inclinaison max | Correction braquage max | Écart trajectoire max |
|---|---|---|---|---|---|---|
| 15 km/h | DTC | 0,32 | 0,16 g | 2,4° | — | 0,30 m |
| 15 km/h | LQR | 0,23 | 0,13 g | 4,7° | 1,2° | 0,20 m |
| 30 km/h | DTC | **0,99** | 0,45 g | 10,6° | — | 0,09 m |
| 30 km/h | LQR | 0,63 | 0,33 g | 18,0° | 2,3° | 0,22 m |
| 50 km/h | DTC | 0,77 | 0,30 g | 10,0° | — | 0,22 m |
| 50 km/h | LQR | 0,44 | 0,22 g | 16,7° | 1,4° | 0,40 m |
| 80 km/h | DTC | 0,66 | 0,25 g | 9,7° | — | 0,41 m |
| 80 km/h | LQR | 0,37 | 0,16 g | 15,8° | 1,4° | 0,47 m |

![Balayage en vitesse](../figures/m1_balayage_vitesse.png)

*Le pic à 25 km/h vient du scénario. En dessous de cette vitesse, la contrainte R ≥ 10 m réduit l'accélération demandée.*

## 4. Ce qu'on en retient

1. **Le DTC seul frôle le décollement de roue.** À 30 km/h, il atteint LTR ≈ 1 dans une manœuvre d'évitement à 0,5 g. L'actionneur doit fournir tout le couple d'inertie de roulis (Ixx_sol·φ̈), et ce couple se reporte intégralement sur les roues.
2. **Utiliser le braquage pour incliner** réduit le LTR de 35 à 45 % et l'accélération ressentie de 25 à 35 %, avec seulement 1,4 à 3° de correction de braquage. On voit nettement le **contre-braquage** au début de chaque transition à 50 et 80 km/h : la roue part brièvement dans le mauvais sens pour amorcer l'inclinaison. C'est un comportement à non-minimum de phase, comme sur une moto.
3. **Le mélange DTC/STC émerge du critère, sans réglage manuel.** L'autorité du braquage sur l'inclinaison croît en U². À basse vitesse, le LQR s'appuie donc naturellement sur l'actionneur, et à vitesse élevée sur la direction.
4. **Les limites du LQR justifient le MPC.** Le LQR ne connaît pas la trajectoire (écart de 0,4 à 0,5 m), il n'anticipe pas le virage à venir (il contre-braque en retard) et il ignore les contraintes (±35°, couple, LTR). Le MPC corrige ces trois points : anticipation de la courbure, contraintes explicites et erreur de trajectoire dans le critère.

## 5. Limites du modèle

Le modèle est linéaire et suppose de petits angles (à 35°, sin φ s'écarte de φ de 6 %). Il suppose aussi que toute la masse s'incline autour d'un axe au sol, avec des pneus linéaires, sans dynamique d'actionneur ni saturation, et sans distinction entre l'avant et l'arrière. Ces hypothèses seront levées par le **M2 Modelica** : multicorps, deux parallélogrammes, 4 contacts pneu, actionneurs saturés.
