# Lot 2b : véhicule conduit, MPC sur intention conducteur

*Version du 28/11/2026. Code : `mpc/reference.py` (modèle de référence), `mpc/intention.py` (MPC), `mpc/conduite.py` (conducteur, essais, boucle M1/M2), `mpc/run_lot2b.py` (étude). Lancement : `uv run python -m mpc.run_lot2b` (environ 10 min).*

## 1. Pourquoi ce lot

Au Lot 2, le MPC connaissait la trajectoire 1,2 s à l'avance et la suivait lui-même. C'est le rôle d'un pilote automatique, pas celui de la commande d'un véhicule **conduit**. Ici, la commande ne connaît que l'angle volant, comme un ESP. Une bonne partie du gain annoncé au Lot 2 venait de cette anticipation : ce lot mesure ce qu'il en reste.

## 2. Architecture

```
 conducteur ──angle volant──▶ modèle de référence ──r_ref──▶ commande ──δ roues, Tt──▶ véhicule (M2)
 (voit la route)               (la voiture qu'il             (DTC, LQR                    │
     ▲                          croit conduire)               ou MPC)                     │
     └──────────── position, cap : boucle de trajectoire fermée PAR LE CONDUCTEUR ◀───────┘
```

**Modèle de référence** (l'équivalent du modèle de référence d'un ESP) :

| Élément | Choix |
|---|---|
| Gain statique | Voiture légèrement sous-vireuse : r = U·(δ_v / i_s) / (L·(1 + (U / v_ch)²)), démultiplication i_s = 12, vitesse caractéristique v_ch = 90 km/h |
| Limitation | \|r_ref\| ≤ 0,75·μ·g / U (0,68 g) : le conducteur ne peut pas demander plus que ce que le véhicule tient. Avec 0,85, les pneus du M2 saturent au sinus avec palier. |
| Dynamique | Second ordre, 1,5 Hz, amortissement 0,8 : le lacet de référence s'établit en un peu moins de 0,3 s |

**MPC sur intention** (`mpc/intention.py`). C'est le MPC du Lot 2, débarrassé du suivi de chemin :

- état [v_y, r, φ, p], plus de e_y ni de e_ψ ; la consigne est la courbure demandée κ = r_ref / U sur l'horizon (1,0 s) ;
- le coût porte sur l'écart à l'**équilibre glissant**, le virage stabilisé à couple nul correspondant à la demande. Cet équilibre a une accélération ressentie et un LTR nuls : un seul régulateur de Riccati sert de coût de pas et de coût terminal, sans biais statique ;
- termes du coût : écart de lacet (tolérance 0,06 rad/s), accélération ressentie **à la tête** (1,10 m, et non plus au CdG : leçon du Lot 2), LTR, vitesses de variation des commandes ;
- contraintes du Lot 2, avec une pénalité exacte (L1) sur le dépassement de 35° : la pénalité quadratique du Lot 2 était trop faible pour tenir la contrainte en situation limite ;
- **MPC sans biais** : deux perturbations, un moment de lacet et un moment de roulis, sont estimées à chaque pas comme l'écart entre l'état mesuré et l'état prédit (gain 0,3), puis injectées dans la prédiction. Sans elles, le MPC **dérive lentement en virage tenu** sur le M2 : l'inclinaison passe de 23° à 36° en 2 s, le long d'une direction presque gratuite pour le coût (incliner et tourner davantage ensemble garde l'accélération ressentie nulle). Le double changement de voie était trop court pour le révéler, l'échelon l'a montré.

**Ce que le MPC suppose de la demande future**, puisqu'il ne la connaît pas :

| Mode | Hypothèse sur l'horizon |
|---|---|
| Volant figé | L'angle volant reste constant. Le MPC voit seulement la réponse à venir du modèle de référence. |
| Volant extrapolé | L'angle volant continue à la vitesse de rotation mesurée pendant 0,3 s, puis se fige. |

DTC et LQR reçoivent la même consigne (la courbure demandée instantanée) et les **mêmes limites d'actionneurs** (LTR 0,8 et 25° de braquage).

**Conducteur simulé**, modèle à deux niveaux (Donges, 1978) :

- *anticipation* : il voit la courbure de la route 0,6 s devant et braque en conséquence, avec le gain de la voiture qu'il croit conduire ;
- *compensation* : correction lente des écarts de position et de cap (0,8 rad/s) ;
- temps de réaction 0,2 s, retard neuromusculaire 0,1 s ;
- c'est le même conducteur pour toutes les lois. Il ne s'adapte pas au véhicule (voir les limites).

Une première version en poursuite pure, sans anticipation, était instable. Le retard cumulé (humain 0,3 s, modèle de référence 0,15 s, véhicule qui doit s'incliner avant de tourner 0,3 s) consommait toute la marge de phase. C'est la raison d'être de l'anticipation chez le conducteur humain.

## 3. Résultats

Tous les résultats sont obtenus sur la FMU M2 (multicorps, pneus saturés). Le MPC tourne à 50 Hz, avec un QP de 2 ms en moyenne et 5 ms au maximum. C'est cinq fois plus rapide qu'au Lot 2, parce que le problème est plus petit (4 états au lieu de 6, horizon de 1,0 s).

### 3.1 Double changement de voie, conducteur simulé

Même chemin qu'au Lot 2 (3 m, 0,5 g). Seul le conducteur le connaît.

| Vitesse | Loi | LTR max | Charge de roue mini | Accél. tête max | Inclinaison max | Écart trajectoire | Volant max |
|---|---|---|---|---|---|---|---|
| 30 km/h | DTC | 0,60 | 378 N | 0,54 g | 29° | 0,52 m | 107° |
| 30 km/h | LQR | 0,61 | 360 N | 0,51 g | 27° | 0,50 m | 109° |
| 30 km/h | MPC volant figé | 0,48 | 534 N | 0,30 g | 12° | 0,44 m | 103° |
| 30 km/h | **MPC volant extrapolé** | **0,33** | **651 N** | **0,27 g** | 18° | 0,56 m | 106° |
| 50 km/h | DTC | 0,54 | 583 N | 0,53 g | 28° | 0,27 m | 44° |
| 50 km/h | LQR | 0,40 | 551 N | 0,44 g | 28° | 0,40 m | 47° |
| 50 km/h | MPC volant figé | 0,32 | 689 N | 0,21 g | 16° | 0,31 m | 44° |
| 50 km/h | **MPC volant extrapolé** | **0,20** | **790 N** | **0,20 g** | 20° | 0,53 m | 46° |
| 80 km/h | DTC | 0,59 | 503 N | 0,56 g | 28° | 0,13 m | 23° |
| 80 km/h | LQR | 0,33 | 621 N | 0,43 g | 30° | 0,45 m | 26° |
| 80 km/h | MPC volant figé | 0,18 | 822 N | 0,13 g | 17° | 0,49 m | 24° |
| 80 km/h | **MPC volant extrapolé** | **0,12** | **877 N** | **0,18 g** | 21° | 0,71 m | 26° |

![Double changement de voie, conducteur simulé, 50 km/h](../figures/lot2b_dlc_m2.png)

### 3.2 Ce que vaut l'anticipation

LTR maximal au double changement de voie, du moins informé au plus informé :

| Vitesse | LQR (demande instantanée) | MPC, volant figé | MPC, volant extrapolé | MPC avec trajectoire connue (Lot 2) |
|---|---|---|---|---|
| 30 km/h | 0,61 | 0,48 | 0,33 | 0,12 |
| 50 km/h | 0,40 | 0,32 | 0,20 | 0,12 |
| 80 km/h | 0,33 | 0,18 | 0,12 | 0,13 |

### 3.3 Sinus avec palier (essai d'homologation de l'ESC), 80 km/h

Volant à ±91° (6,5 fois l'angle qui donne 0,3 g), à 0,7 Hz, avec un palier de 0,5 s. Les seuils de la réglementation (UN R140) ne s'appliquent pas à un L7e : ils servent ici de référence.

| Loi | Lacet à T0 + 1 s (≤ 0,35) | Lacet à T0 + 1,75 s (≤ 0,20) | Déport à 1,07 s (≥ 1,83 m) | LTR max | Charge de roue mini | Inclinaison max |
|---|---|---|---|---|---|---|
| DTC | 12,99 | 24,15 | 1,62 m | 1,00 | 0 N | **chavire** |
| LQR | 0,00 | 0,00 | 1,95 m | 1,00 | 0 N (roues levées 0,5 s) | 47° |
| **MPC volant figé** | 0,05 | 0,01 | 1,33 m | **0,31** | **590 N** | 22° |
| MPC volant extrapolé | 0,05 | 0,00 | 1,43 m | 0,60 | 332 N | 27° |

![Sinus avec palier, 80 km/h](../figures/lot2b_sinus_palier_m2.png)

### 3.4 Échelon de volant (ISO 7401), 80 km/h, 0,4 g visés

| Loi | Temps de réponse du lacet | Dépassement | LTR max | Accél. tête max |
|---|---|---|---|---|
| DTC | 0,50 s | 17 % | 0,62 | 0,60 g |
| LQR | 0,36 s | 38 % | 0,37 | 0,36 g |
| MPC volant figé | 0,49 s | 17 % | 0,16 | 0,18 g |
| MPC volant extrapolé | **0,24 s** | 24 % | 0,21 | 0,29 g |

*Modèle de référence seul : 0,26 s. Le temps est mesuré de 50 % du volant à 90 % du lacet final.*

### 3.5 Le réglage de « ressenti » (M1, 50 km/h)

La tolérance sur le suivi du lacet (e_r) règle le compromis entre la vivacité et la marge au renversement. C'est le paramètre de mise au point par excellence.

![Compromis réactivité / marge](../figures/lot2b_compromis_m1.png)

## 4. Ce qu'on en retient

1. **Sans connaître la trajectoire, le MPC reste nettement meilleur que le LQR.** Le LTR est divisé par 1,8 à 2,8 (volant extrapolé), et l'accélération ressentie à la tête par 2 environ. Le facteur 4 du Lot 2 était **optimiste à basse vitesse et juste à 80 km/h**.
2. **L'anticipation vaut surtout à basse vitesse.** À 80 km/h, extrapoler le volant sur 0,3 s suffit à égaler le MPC qui connaît la trajectoire (0,12 contre 0,13). À 30 km/h, l'écart reste important (0,33 contre 0,12) : les manœuvres sont plus brèves, et 0,3 s d'intention en couvre une plus faible part. Un horizon électronique (carte, caméra) servirait donc surtout en ville, qui est précisément l'usage visé.
3. **Le steer-by-wire « achète » le temps d'incliner.** Le modèle de référence donne au conducteur un lacet de voiture en 0,26 s. Ce délai, imperceptible pour lui, suffit à la commande pour contre-braquer et incliner avant de tourner. Le conducteur braque comme en voiture, la commande pilote comme un motard.
4. **Vivacité contre marge : un seul paramètre.** Sur la figure du compromis, la courbe « volant extrapolé » est toujours sous la courbe « figé » : à réactivité égale, le LTR baisse de 30 à 50 %. Le LQR est dominé. Si on relâche trop le suivi de lacet, le véhicule devient paresseux et c'est le conducteur qui compense : l'écart de trajectoire monte à 1,4 m.
5. **L'extrapolation n'est pas toujours bonne conseillère.** Dans le sinus avec palier, elle double le LTR (0,60 contre 0,31). Prolonger la rotation du volant juste avant une inversion surestime l'intention. Une version produit choisirait le mode selon la situation, ou extrapolerait plus prudemment.
6. **Gérer les contraintes n'est pas un luxe.** Avec les mêmes limites d'actionneur, le DTC chavire au sinus avec palier, et le LQR lève des roues pendant 0,5 s à 47°. Au-delà d'environ 40°, le couple de gravité dépasse ce que l'actionneur peut fournir : une loi qui ne voit pas cette limite venir ne peut plus se rattraper. Le MPC reste sous 27° avec plus de 330 N sur chaque roue.
7. **Limiter la demande est la vraie protection, comme sur un ESP.** Avec une demande plafonnée à 0,85·μ·g, les pneus arrière du M2 saturent et le véhicule glisse. À 0,75·μ·g, tout rentre dans l'ordre. C'est le modèle de référence, et non la commande, qui fixe ce que le conducteur a le droit de demander.
8. **Le prix : la réactivité latérale en urgence.** Aucune loi stable n'atteint le déport de 1,83 m à 1,07 s (1,33 à 1,43 m pour le MPC). La limitation de la demande et le contre-braquage initial coûtent du déport. C'est un compromis à assumer explicitement face à la sécurité active d'une voiture.

## 5. Limites et suite

- **Le conducteur ne s'adapte pas.** Le même modèle (anticipation 0,6 s) conduit toutes les lois. Un humain réglerait son anticipation au véhicule, ce qui réduirait l'écart de trajectoire du MPC extrapolé (0,5 à 0,7 m, contre 0,4 à 0,5 m pour le LQR). Des essais en simulateur avec de vrais conducteurs permettraient de trancher.
- **Le MPC linéaire atteint sa limite à l'adhérence.** Pneus saturés, l'estimateur de perturbation compense en partie, mais il a fallu limiter la demande à 0,75·μ·g, et son réglage est sensible : avec un gain de 0,1, la caisse chavire au sinus avec palier, alors qu'elle tient avec 0,2 ou 0,3. Suite : MPC non linéaire avec modèle de pneu saturé (acados, Lot 5), et freinage différentiel, l'actionneur d'un vrai ESP, absent de ce modèle.
- **Les seuils UN R140 sont indicatifs.** Ils sont écrits pour des voitures (M1/N1) et ne s'appliquent pas à un L7e.
- **Pas encore de retour d'effort au volant.** C'est pourtant le canal naturel pour prévenir le conducteur qu'il approche de la limite, et le SBW le rend possible.
- Le modèle de prédiction est réglé pour une vitesse fixe (un MPC à paramètres variants reste à faire). Il repose toujours sur le M1, avec un CdG à 0,55 m alors que la CAO donne 0,42 m.
