# M2 : modèle multicorps Modelica et co-simulation FMU

*Version du 28/11/2026. Modèle : `m2/VEI4.mo` (OpenModelica 1.27.1, MSL 4.0.0). Co-simulation : `m2/cosim.py`, `m2/run_m2.py`.*

## 1. Architecture

```
            Python (100 Hz)                         FMU co-simulation (CVODE)
  ┌───────────────────────────────┐   delta    ┌──────────────────────────────────────┐
  │ loi de commande DTC / LQR     │ ─────────▶ │ VEI4.VehicleFMU                      │
  │ (puis MPC, même interface)    │   Tt_f     │  caisse libre (6 ddl)                │
  │ anticipation : virage stabilisé│ ─────────▶ │  2 × essieu inclinable à parallélo.  │
  │ M1 (x_ss, u_ss)               │   Tt_r     │  4 × suspension + pivot + pneu       │
  │                               │ ◀───────── │  actionneurs 1er ordre 5 ms          │
  └───────────────────────────────┘  mesures   │  régulation de vitesse (PI)          │
                                    vy r φ p…  └──────────────────────────────────────┘
```

C'est la chaîne utilisée chez les constructeurs : le véhicule est décrit en Modelica et exporté au standard FMI, et la commande est développée à part. La même FMU servira au MPC puis à une boucle temps réel.

## 2. Ce que le modèle contient

| Élément | Modélisation |
|---|---|
| Caisse | Corps libre, 400 kg, CdG à 0,59 m, inerties Ixx/Iyy/Izz = 64/250/243 kg·m² |
| Essieu inclinable | Traverse sur pivot central (z = 0,40 m), montants maintenus parallèles à la caisse, couple d'inclinaison entre caisse et traverse |
| Suspension | Glissière dans chaque montant, 9 kN/m et 800 N·s/m, précharge statique |
| Direction | Pivot sur les montants avant, consigne SBW filtrée à 15 Hz |
| Pneu | Contact ponctuel sur sol plat, raideur verticale 150 kN/m, dérive et carrossage linéaires saturés par μ·Fz (tanh) |
| Actionneurs | Un par essieu, premier ordre de 5 ms, couple réparti au prorata de la charge d'essieu |
| Mesures | vy, r, φ, p, cap, position, Fz des 4 roues, LTR par essieu, accélération latérale ressentie |

## 3. Cinq difficultés rencontrées, cinq décisions

1. **Le double parallélogramme est hyperstatique.** Une fois le montant gauche fermé, la fermeture du montant droit répète une contrainte. La réduction d'index échoue (« negative system rank »). → Le modèle passe en **structure arborescente**. La traverse inférieure n'a qu'un rôle cinématique (garder les montants parallèles à la caisse) : elle est remplacée par un couplage d'angle idéal de rapport −1. C'est cinématiquement équivalent, sans perte, et sa masse est reportée sur la traverse supérieure.
2. **Les sorties déclarées au niveau supérieur font échouer l'export FMI** : la sélection d'états d'OpenModelica 1.27 casse, alors que la simulation native fonctionne. → Une enveloppe `VehicleFMU` n'expose que les 3 entrées. Les mesures sont lues comme variables internes `v.*`.
3. **Avec un jeu d'états dynamique, l'initialisation de l'orientation est perdue.** La FMU démarrait caisse à l'envers (φ = π, roues enfoncées de 0,5 m). → `enforceStates = true` sur la caisse : ses angles de Cardan sont toujours des états.
4. **`fmi2FreeInstance` fait planter le processus** sous Windows. → On appelle seulement `fmi2Terminate`.
5. **Les mesures φ et ψ sautaient de 180° au-delà de 90° de cap** (corrigé le 30/11/2026). `axesRotationsAngles(R, {3, 2, 1})` renvoie la solution dont le lacet est le plus proche de 0 : passé 90°, elle bascule sur (ψ − π, π − θ, roulis − π). Le correcteur recevait alors une erreur d'inclinaison de 180° et renversait le véhicule. Les doubles changements de voie ne dépassent pas 90° de cap, d'où un défaut resté invisible. → Les angles sont calculés depuis les axes de la caisse (solution à tangage < 90°), et le cap est déroulé grâce à un cap intégré `psi_guide` : il est continu au-delà de ±180°. Vérifié sur un tour et demi à 0,49 g (602° de cap, φ constant à 28,2°). Sur les 9 doubles changements de voie, les écarts avec l'ancienne FMU sont du bruit numérique (φ ≤ 5·10⁻⁶ rad, LTR ≤ 2·10⁻⁴).

Le bilan multicorps **confirme la relation clé du M1** : en régime quasi statique, LTR mesuré = 2·Tt / (m·g·voie) à 0,001 près.

## 4. Résultats : même scénario, mêmes lois, M1 contre M2

Double changement de voie de 3 m à 0,5 g crête. Les correcteurs sont ceux du M1, sans retouche. Le correcteur est échantillonné à 100 Hz sur M2.

![M1 contre M2](../figures/m2_comparaison_m1.png)

| Vitesse | Loi | LTR max M1 | LTR max M2 (pire essieu) | Charge de roue mini M2 | Accél. ressentie M1 / M2 | Écart trajectoire M1 / M2 |
|---|---|---|---|---|---|---|
| 30 km/h | DTC | 0,99 | 0,99 | 17 N | 0,45 / 0,35 g | 0,09 / 0,22 m |
| 30 km/h | LQR | 0,63 | 0,64 | 362 N | 0,33 / 0,32 g | 0,22 / 0,36 m |
| 50 km/h | DTC | 0,77 | **0,93** | 84 N | 0,30 / 0,28 g | 0,22 / 0,40 m |
| 50 km/h | LQR | 0,44 | 0,46 | 552 N | 0,22 / 0,23 g | 0,40 / 0,53 m |
| 80 km/h | DTC | 0,66 | **1,00** | **0 N : roue levée** | 0,25 / 0,33 g | 0,41 / 0,58 m |
| 80 km/h | LQR | 0,37 | 0,38 | 640 N | 0,16 / 0,19 g | 0,47 / 0,65 m |

## 5. Ce qu'on en retient

1. **Le modèle linéaire suffit comme modèle de prédiction.** Avec le LQR, M1 et M2 concordent à 0,01–0,02 près en LTR, et les inclinaisons se superposent. C'est l'argument qui autorise un **MPC linéaire**, donc un QP rapide et embarquable.
2. **Le M2 révèle un risque que le M1 ne voit pas.** En DTC, des pics brefs de transfert de charge apparaissent aux instants où la pente de la consigne change. Ils durent environ 50 ms et oscillent vers 20 Hz, ce qui correspond au mode de roue (√(150 kN/m / 8 kg) / 2π ≈ 22 Hz). L'action dérivée du PD à gain élevé excite ce mode. À 80 km/h, **une roue décolle brièvement**. Pistes :
   - filtrer la dérivée et limiter la pente de la consigne ;
   - pondérer la vitesse de variation des commandes, ce qu'un MPC fait naturellement.
3. **La répartition du couple au prorata des charges fonctionne** : les LTR avant et arrière restent confondus. Le degré de liberté avant/arrière ne sera utile au MPC que dans les situations dissymétriques (bosse sous une roue, adhérence différente).
4. **Il manque une boucle de trajectoire.** Les deux modèles suivent la courbure en boucle ouverte, et le M2 dérive de 0,1 à 0,2 m de plus. Le MPC intégrera l'écart latéral et l'écart de cap.

## 6. Limites connues

- Pas de rotation propre des roues : ni effet gyroscopique, ni glissement longitudinal fin.
- Pas de couple d'auto-alignement ni de longueur de relaxation des pneus.
- Sol plat. Axe de pivot vertical sans chasse.
- Traverse inférieure idéalisée. Suspension logée dans les montants.
- Paramètres de concept à recaler avec la CAO Onshape (masses, inerties, géométrie des pivots).

## 7. Reproduire

```powershell
cd m2\build
& "C:\Program Files\OpenModelica1.27.1-64bit\bin\omc.exe" ..\build_fmu.mos   # génère VEI4_Vehicle.fmu
cd ..\..
uv run python -m m2.run_m2                                                     # environ 2 min 30
```

`m2/test_dtc.mos` simule nativement un essai DTC à braquage sinusoïdal, sans passer par la FMU.
