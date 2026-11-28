# Lot 0 : hypothèses et ordres de grandeur du démonstrateur VEI-4

*Version du 28/11/2026. Démonstrateur indépendant de véhicule étroit inclinable à 4 roues (VEI-4).*

> **Statut des données.** Les valeurs ci-dessous sont nos hypothèses de concept. Elles s'appuient sur des ordres de grandeur publics : quadricycles L7e, véhicules inclinables de la littérature (Lumeneo Smera, Toyota i-Road, CLEVER, Carver) et cibles publiques de NTX (largeur 850 mm, ±35°, SBW, MPC, 150 km). Ce ne sont **pas** des données Jett. Les calculs sont reproductibles avec `uv run python -m m1.lot0`.

## 1. Architecture retenue

| Choix | Hypothèse | Pourquoi |
|---|---|---|
| Roues | 4 roues, 2 essieux inclinables | Cohérent avec les visuels publics et le précédent Smera |
| Mécanisme | Parallélogramme par essieu, roues et caisse inclinées ensemble | Solution classique. Le carrossage des roues contribue alors à l'effort latéral |
| Actionneur | Un actionneur électromécanique d'inclinaison par essieu | Permet de répartir le couple entre l'avant et l'arrière (degré de liberté du MPC) |
| Direction | Steer-by-wire sur l'essieu avant | Cible publique NTX. Le braquage devient une variable de commande de l'inclinaison |
| Catégorie | L7e (quadricycle lourd) | Le L6e plafonne à 45 km/h, ce qui est incompatible avec un usage urbain et périurbain. *Seuils à vérifier dans le règlement (UE) 168/2013.* |

## 2. Hypothèses chiffrées

| Paramètre | Valeur | Commentaire |
|---|---|---|
| Largeur hors tout | 850 mm | Cible publique NTX |
| Voie (par essieu) | 700 mm | Laisse environ 75 mm par côté pour le débattement des roues |
| Longueur / hauteur | 2,60 m / 1,50 m | Proportions des visuels publics |
| Empattement (a + b) | 1,00 + 0,90 = 1,90 m | 47 % du poids sur l'avant |
| Hauteur du CdG au-dessus de l'axe d'inclinaison | 0,55 m | Batterie au plancher |
| Masse en charge | 460 kg | 380 kg à vide (dont 60 kg de batterie) + 80 kg de conducteur |
| Rayons de giration roulis / lacet | 0,40 m / 0,78 m | Ixx = 74, Izz = 280 kg·m² |
| Rigidité de dérive AV / AR | 9 / 11 × Fz par rad | Léger sous-virage |
| Rigidité de carrossage | 0,5 × Fz par rad | Pneus à profil arrondi, entre auto et moto |
| Inclinaison maximale | ±35° | Cible publique NTX |
| Cx·S / Crr | 0,39 m² / 0,010 | |

## 3. Ordres de grandeur, et ce qu'ils imposent

### 3.1 Virage compensé
À 35°, la caisse compense **0,70 g** d'accélération latérale. Cela correspond à un rayon mini de 10 m à 30 km/h et de 28 m à 50 km/h. C'est en dessous de l'adhérence (μ ≈ 0,9) : la plage ±35° couvre toute la conduite normale.

### 3.2 Renversement : le point le plus contraignant est à l'arrêt
| Grandeur | Valeur |
|---|---|
| Seuil de renversement, caisse droite (T/2h) | 0,64 g |
| Seuil de renversement, caisse inclinée à 35° | 1,48 g : le véhicule glisse avant de basculer |
| Couple pour tenir 35° **à l'arrêt** | 1 424 N·m |
| LTR correspondant | **0,90** |
| Inclinaison maximale tenable à l'arrêt (LTR = 1) | 39,5° |

Le bilan de roulis du véhicule entier donne une relation simple : **LTR = 2·Tt / (m·g·voie)**. Le couple de l'actionneur se reporte entièrement en transfert de charge entre les roues gauche et droite. Conséquence : **à l'arrêt, il faut limiter l'inclinaison** (environ 22° pour garder LTR ≤ 0,6) et ramener la caisse à la verticale quand la vitesse baisse. C'est une exigence fonctionnelle, pas un détail de réglage.

### 3.3 Inclinaison libre : un pendule inversé rapide
- Pôle instable : √(m·g·h / Ixx_sol) = **3,4 rad/s**. L'angle double en **200 ms**.
- À l'arrêt, sans actionneur, la caisse passe de 2° à 35° en environ **1 s**.
- Il faut donc une boucle d'inclinaison d'au moins 2 Hz de bande passante, et un **verrouillage mécanique sûr** en cas de perte de l'actionneur (sujet de sûreté de fonctionnement n° 1).

### 3.4 Dimensionnement de l'actionneur (slalom ±35° à 0,5 Hz)
| Cas | Couple crête | Vitesse crête | Puissance crête |
|---|---|---|---|
| En virage compensé (en roulant) | 1 283 N·m | 110 °/s | 1,2 kW |
| À l'arrêt (gravité non compensée) | 2 706 N·m | 110 °/s | 2,6 kW |

En roulant, le couple sert seulement à accélérer l'inertie de roulis, soit environ **650 N·m par essieu**. Le cas « à l'arrêt » dépasse la limite de décollement de roue (1 580 N·m) : il est physiquement exclu, ce qui confirme le point 3.2.

### 3.5 Enveloppe dynamique
À 35°, le coin de toit se déporte de **1,21 m** depuis l'axe, contre 0,42 m caisse droite. La largeur balayée de −35° à +35° atteint **2,42 m**. Le véhicule n'est étroit que tant qu'il reste peu incliné : la remontée de files exige une inclinaison faible.

### 3.6 Énergie et catégorie
- Puissance résistante : 1,3 kW à 50 km/h et 4,8 kW à 90 km/h, très en dessous des 15 kW du L7e.
- 150 km de cycle urbain à 60–70 Wh/km demandent **9 à 10,5 kWh**, soit environ 60–65 kg de pack à 160 Wh/kg. C'est cohérent avec les 60 kg retenus, mais sans marge.
- Masse à vide hors batterie : 320 kg, sous le seuil de 450 kg du L7e (à vérifier).

## 4. Paramètres pour la CAO Onshape

À créer comme *Variables* dans le Part Studio, pour que la géométrie reste pilotée :

| Variable | Valeur | Rôle |
|---|---|---|
| `#largeur` | 850 mm | Enveloppe de caisse |
| `#voie` | 700 mm | Entraxe des roues gauche/droite |
| `#empattement` | 1900 mm | |
| `#longueur`, `#hauteur` | 2600 mm, 1500 mm | |
| `#phi_max` | 35 deg | Débattement du parallélogramme |
| `#h_axe` | 0 mm | Hauteur de l'axe d'inclinaison (au sol en M1, à affiner) |
| `#roue_d`, `#roue_l` | 500 mm, 115 mm | Diamètre et largeur des roues (hypothèse) |

À modéliser au niveau concept : plancher et batterie, cellule passager, deux essieux à parallélogramme (bras supérieur, bras inférieur, porte-moyeux, pivot central), actionneurs, colonne SBW.

**À renvoyer vers la simulation :** masse, position du CdG et inerties issues des *Mass properties* d'Onshape, pour recaler `m1/params.py`, puis le M2 Modelica.

## 5. Questions ouvertes

1. Répartition de l'inclinaison entre l'avant et l'arrière : deux essieux actifs, ou un actif et un suiveur ?
2. Position réelle de l'axe d'inclinaison. Un axe au-dessus du sol réduit le bras de levier de la gravité, mais complique le mécanisme.
3. Stratégie à basse vitesse et à l'arrêt : limitation de l'angle, verrouillage, comportement sur dévers.
4. Redondance du SBW et de l'actionneur d'inclinaison (niveau ASIL), et état sûr en cas de panne.
