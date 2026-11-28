# Lot 2 : MPC inclinaison + steer-by-wire

*Version du 28/11/2026. Code : `mpc/controller.py` (MPC), `mpc/sim.py` (boucle fermée sur M1), `mpc/run_mpc.py` (comparaison sur M2). Lancement : `uv run python -m mpc.run_mpc`.*

## 1. Formulation

**Modèle de prédiction.** Le M2 a montré que le M1 linéaire prédit le LTR à 0,02 près. On l'augmente des écarts au chemin et on le discrétise exactement (bloqueur d'ordre zéro, 20 ms) :

```
x = [vy, r, φ, p, e_y, e_ψ]     u = [δ, Tt]     perturbation connue : κ (courbure du chemin)
ė_y = vy + U·e_ψ                ė_ψ = r − U·κ
```

**Problème résolu à chaque pas (QP, OSQP via CasADi), horizon 60 × 20 ms = 1,2 s.**

| Terme | Rôle | Écart « acceptable » (Bryson) |
|---|---|---|
| e_y, e_ψ | Suivre le chemin | 0,10 m, 0,05 rad |
| Accélération ressentie au CdG (linéaire en x et u) | Confort | 0,10 g |
| LTR = 2·Tt / (m·g·voie) | Marge au décollement de roue | 0,30 |
| Vitesses de variation de δ et Tt | Ne pas exciter le mode de roue (leçon du M2) | 20 °/s, 4 000 N·m/s |
| Coût terminal | Riccati discrète, pour la stabilité de l'horizon fini | — |

| Contrainte | Valeur |
|---|---|
| \|Tt\| | LTR ≤ 0,8, soit 1 264 N·m |
| \|δ\|, \|δ̇\| | 25°, 60 °/s |
| \|Ṫt\| | 15 000 N·m/s |
| \|φ\| | ≤ 35°, contrainte souple (variable d'écart) pour rester toujours faisable |

**Anticipation.** La courbure du chemin est connue sur tout l'horizon. C'est la différence de fond avec le LQR : le MPC voit le virage arriver 1,2 s à l'avance.

**Temps de calcul.** 9 à 25 ms en moyenne par QP en Python (CasADi + OSQP), à la limite des 20 ms de la période à 50 Hz. Les pics (60 à 120 ms) viennent de quelques résolutions qui demandent plus d'itérations, plus le surcoût de l'interpréteur Python : le code généré (acados, Lot 5) sera nécessaire pour une garantie temps réel.

## 2. Résultats sur le M1 (modèle de prédiction = modèle simulé)

| Vitesse | Loi | LTR max | Accél. ressentie max | Écart trajectoire max |
|---|---|---|---|---|
| 30 km/h | DTC / LQR / **MPC** | 0,99 / 0,63 / **0,06** | 0,45 / 0,33 / **0,03 g** | 0,09 / 0,22 / **0,06 m** |
| 50 km/h | DTC / LQR / **MPC** | 0,77 / 0,44 / **0,08** | 0,30 / 0,22 / **0,03 g** | 0,22 / 0,40 / **0,02 m** |
| 80 km/h | DTC / LQR / **MPC** | 0,66 / 0,37 / **0,11** | 0,25 / 0,16 / **0,03 g** | 0,41 / 0,47 / **0,03 m** |

## 3. Résultats sur le M2 (modèle multicorps, le vrai test)

Mêmes correcteurs, sans retouche, appliqués à la FMU Modelica (4 roues, suspensions, pneus saturés, actionneurs de 5 ms). Le MPC tourne à 50 Hz.

| Vitesse | Loi | LTR max (pire essieu) | Charge de roue mini | Accél. ressentie CdG / tête | Écart trajectoire | Vitesse d'inclinaison max | QP moyen / max |
|---|---|---|---|---|---|---|---|
| 30 km/h | DTC | 0,99 | 17 N | 0,35 / 0,85 g | 0,22 m | 85 °/s | — |
| 30 km/h | LQR | 0,64 | 362 N | 0,32 / 0,53 g | 0,36 m | 76 °/s | — |
| 30 km/h | **MPC** | **0,12** | **921 N** | **0,02 / 0,14 g** | 0,11 m | 52 °/s | 9 / 104 ms |
| 50 km/h | DTC | 0,93 | 84 N | 0,28 / 0,82 g | 0,40 m | 88 °/s | — |
| 50 km/h | LQR | 0,46 | 552 N | 0,23 / 0,44 g | 0,53 m | 82 °/s | — |
| 50 km/h | **MPC** | **0,12** | **919 N** | **0,03 / 0,16 g** | **0,05 m** | 57 °/s | 10 / 61 ms |
| 80 km/h | DTC | 1,00 | **0 N** | 0,33 / 0,81 g | 0,58 m | 90 °/s | — |
| 80 km/h | LQR | 0,38 | 640 N | 0,19 / 0,40 g | 0,65 m | 85 °/s | — |
| 80 km/h | **MPC** | **0,13** | **920 N** | **0,03 / 0,17 g** | **0,03 m** | 59 °/s | 25 / 122 ms |

*Accélération à la tête (h = 1,10 m) = accélération au CdG + (1,10 − h)·φ̈, avec φ̈ obtenu par dérivation numérique. Les valeurs DTC sont gonflées par les pics liés au mode de roue.*

![DTC, LQR et MPC sur M2](../figures/mpc_comparaison_m2.png)

## 4. Ce qu'on en retient

1. **Le transfert de charge maximal est divisé par 4 face au LQR, et par 8 face au DTC.** La charge de roue minimale reste au-dessus de 900 N quelle que soit la vitesse, alors que le DTC lève une roue à 80 km/h. Le MPC garde **80 % de marge au décollement de roue** dans un évitement à 0,5 g.
2. **L'anticipation fait l'essentiel du travail.** Le MPC commence à incliner la caisse environ 0,5 s avant le virage, avec un léger contre-braquage. La caisse est donc déjà penchée quand l'effort latéral arrive : l'actionneur n'a plus à vaincre l'inertie de roulis en urgence. Le couple, donc le LTR, reste faible et régulier.
3. **Le chemin est suivi 10 fois mieux** (3 à 11 cm contre 0,4 à 0,65 m). Les écarts au chemin font partie du modèle et du critère, alors que DTC et LQR suivaient la courbure en boucle ouverte.
4. **Le MPC incline moins que « l'équilibre des roues »** (18° contre 28°). Les roues réalisent bien 0,47 g, mais le centre de gravité suit une trajectoire plus douce, parce que la caisse se balance comme un pendule (a_CdG = a_roues + h·φ̈). L'inclinaison utile est celle qui compense l'accélération du CdG.
5. **Plus de pics liés au mode de roue.** La pénalisation des vitesses de variation des commandes, ajoutée après le M2, donne des commandes lisses : la vitesse d'inclinaison maximale baisse de 30 %, et les pics de 50 ms du DTC disparaissent.
6. **Le MPC résiste à l'écart de modèle.** Il est construit sur le M1 linéaire et testé sur le M2 multicorps. Ses performances se dégradent à peine (LTR de 0,08 à 0,12, chemin de 2 à 5 cm à 50 km/h).

## 5. Limites et suite

- **Le critère « au CdG » se laisse exploiter.** Le MPC fait se balancer la caisse pour annuler l'accélération au centre de gravité. La tête, plus haute, ressent alors un reliquat (voir le tableau). La suite naturelle est de pondérer l'accélération à hauteur de tête, ou l'accélération d'inclinaison φ̈, directement dans le coût.
- Le modèle de prédiction est réglé pour une vitesse fixe. Sur route, il faudra recalculer les matrices selon la vitesse mesurée (MPC linéaire à paramètres variants).
- Le chemin est supposé connu, comme s'il venait d'une planification ou d'une carte. Sans planification, la consigne vient du conducteur via le SBW, et l'anticipation se réduit à ce que le conducteur exprime : c'est l'objet du [Lot 2b](lot2b_vehicule_conduit.md).
- Le temps réel n'est pas garanti en Python. Prochaine étape : génération de code C avec acados, puis mesure sur cible embarquée.
