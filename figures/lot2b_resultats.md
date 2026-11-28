## Double changement de voie, conducteur simulé (M2)

| Vitesse | Loi | LTR max | Charge de roue mini | Accél. tête max | Inclinaison max | Écart trajectoire | Volant max | QP moyen / max |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 30 km/h | DTC | 0.60 | 378 N | 0.54 g | 29° | 0.52 m | 107° | — |
| 30 km/h | LQR | 0.61 | 360 N | 0.51 g | 27° | 0.50 m | 109° | — |
| 30 km/h | MPC volant figé | 0.48 | 534 N | 0.30 g | 12° | 0.44 m | 103° | 2 / 3 ms |
| 30 km/h | MPC volant extrapolé | 0.33 | 651 N | 0.27 g | 18° | 0.56 m | 106° | 2 / 3 ms |
| 50 km/h | DTC | 0.54 | 583 N | 0.53 g | 28° | 0.27 m | 44° | — |
| 50 km/h | LQR | 0.40 | 551 N | 0.44 g | 28° | 0.40 m | 47° | — |
| 50 km/h | MPC volant figé | 0.32 | 689 N | 0.21 g | 16° | 0.31 m | 44° | 2 / 4 ms |
| 50 km/h | MPC volant extrapolé | 0.20 | 790 N | 0.20 g | 20° | 0.53 m | 46° | 2 / 5 ms |
| 80 km/h | DTC | 0.59 | 503 N | 0.56 g | 28° | 0.13 m | 23° | — |
| 80 km/h | LQR | 0.33 | 621 N | 0.43 g | 30° | 0.45 m | 26° | — |
| 80 km/h | MPC volant figé | 0.18 | 822 N | 0.13 g | 17° | 0.49 m | 24° | 2 / 4 ms |
| 80 km/h | MPC volant extrapolé | 0.12 | 877 N | 0.18 g | 21° | 0.71 m | 26° | 2 / 4 ms |

## Sinus avec palier, 80 km/h, amplitude volant 91° (M2)

| Loi | Lacet à T0 + 1 s (≤ 0,35) | Lacet à T0 + 1,75 s (≤ 0,20) | Déport à 1,07 s (≥ 1,83 m) | LTR max | Charge de roue mini | Inclinaison max |
| --- | --- | --- | --- | --- | --- | --- |
| DTC | 12.99 | 24.15 | 1.62 m | 1.00 | 0 N | 155° |
| LQR | 0.00 | 0.00 | 1.95 m | 1.00 | 0 N | 47° |
| MPC volant figé | 0.05 | 0.01 | 1.33 m | 0.31 | 590 N | 22° |
| MPC volant extrapolé | 0.05 | 0.00 | 1.43 m | 0.60 | 332 N | 27° |

## Échelon de volant, 80 km/h, 19° (0,4 g visés) (M2)

| Loi | Temps de réponse du lacet | Dépassement | LTR max | Accél. tête max |
| --- | --- | --- | --- | --- |
| DTC | 0.50 s | 17 % | 0.62 | 0.60 g |
| LQR | 0.36 s | 38 % | 0.37 | 0.36 g |
| MPC volant figé | 0.49 s | 17 % | 0.16 | 0.18 g |
| MPC volant extrapolé | 0.24 s | 24 % | 0.21 | 0.29 g |

*Modèle de référence seul : 90 % du lacet final en 0.26 s.*
