# Lot 3 : CAO de concept (build123d, export STEP pour Onshape)

*Version du 28/11/2026. Code : `cad/vei4_cad.py` (géométrie, cinématique, masses), `cad/rendu_blender.py` (rendus). Sorties : `cad/out/`.*

## 1. Principe : la CAO est du code

La géométrie est générée en Python avec build123d (noyau OpenCascade), à partir des **mêmes paramètres que la simulation** (`m1/params.py` : voie, empattement, inclinaison maximale). On obtient :

- `vei4_droit.step` et `vei4_incline35.step` : assemblages de 30 pièces nommées et colorées, importables dans Onshape ou dans n'importe quel outil de CAO ;
- `proprietes_masse.json` : masse, CdG et inerties, réinjectables dans les modèles M1 et M2 ;
- un STL par pièce, utilisé par Blender pour les rendus.

Une modification de paramètre se répercute partout à la fois (CAO, simulation, rendus). C'est la « source de vérité unique ».

![Trois-quarts avant](../figures/cad_droit_34.png)

| Profil | Inclinaison 35°, vue de face |
|---|---|
| ![Profil](../figures/cad_droit_profil.png) | ![Face 35°](../figures/cad_incline35_face.png) |

## 2. Architecture modélisée

| Sous-ensemble | Contenu |
|---|---|
| Caisse | Loft de 7 sections : cabine pleine largeur (850 mm) entre les essieux, nez et poupe étroits, vitrage au-dessus de la ceinture (0,90 m) |
| Intérieur | Plancher et équipements, batterie sous plancher, siège, occupant (mannequin simplifié, tête à 1,18 m), volant et colonne SBW |
| Essieux (× 2) | Deux traverses pivotant sur la caisse (z = 0,15 et 0,40 m), deux montants, fusées, roues de 500 mm, actionneur d'inclinaison au pivot supérieur |

**Cinématique d'inclinaison**, appliquée exactement dans les deux poses :

- la caisse tourne de φ autour de l'axe x au sol ;
- les montants restent parallèles à la caisse (parallélogramme) ;
- les roues étant déportées de w = 100 mm à l'extérieur des montants, les traverses doivent tourner de **β = asin(2·w·sin φ / L)** pour garder les 4 roues au sol. À 35°, on obtient β = 13,3°.

Par rapport à la caisse, chaque roue ne fait que **translater**, le long d'un arc de ±19 cm de hauteur. Les passages de roue sont découpés le long de cet arc, plus une surlargeur à l'avant pour le braquage.

## 3. Vérifications

| Contrôle | Résultat |
|---|---|
| Interférence pneu / coque, caisse droite | 0 cm³ pour les 4 roues |
| Interférence pneu / coque, inclinée à 35° | 0 cm³ pour les 4 roues |
| Validité B-rep de toutes les pièces | Vérifiée à chaque génération (le script s'arrête sinon) |
| Encombrement, caisse droite | 2,60 × 0,87 × 1,51 m |
| Encombrement, inclinée à 35° | 2,60 × 1,49 × 1,47 m |

## 4. Propriétés de masse comparées aux hypothèses de simulation

Les masses sont **affectées** aux pièces : coque 140 kg (calculée comme une coque de 6 mm), plancher et équipements 68 kg, batterie 60 kg, occupant 80 kg, etc. La caisse inclinable fait 400 kg et le véhicule 460 kg, comme dans le M2. La CAO fournit la **répartition** de ces masses.

| Grandeur | Hypothèse M1/M2 | CAO | Écart |
|---|---|---|---|
| CdG caisse, hauteur | 0,59 m | 0,446 m | −24 % |
| CdG véhicule, hauteur | 0,55 m | **0,421 m** | −23 % |
| CdG véhicule, longitudinal | 0 | −0,038 m (vers l'arrière) | 4 cm |
| Ixx caisse / véhicule | 64 / 74 kg·m² | 58 / 66 kg·m² | −10 % |
| Iyy caisse | 250 kg·m² | 151 kg·m² | −40 % |
| Izz caisse / véhicule | 243 / 280 kg·m² | 134 / 195 kg·m² | −45 % / −30 % |

**Ce que ça change**, avec un CdG à 0,42 m au lieu de 0,55 m :

| Grandeur (Lot 0) | h = 0,55 m | h = 0,42 m |
|---|---|---|
| LTR pour tenir 35° à l'arrêt | 0,90 | **0,69** |
| Inclinaison maximale tenable à l'arrêt | 39,5° | 56° |
| Seuil de renversement, caisse droite | 0,64 g | 0,83 g |
| Couple pour tenir 35° à l'arrêt | 1 424 N·m | 1 090 N·m |
| Pôle instable d'inclinaison | 3,4 rad/s | 3,6 rad/s |

Le concept est plus favorable que prévu, parce que la batterie et les équipements sont au plancher. Il faut toutefois rester prudent : ces écarts viennent autant de l'**affectation des masses** que de la géométrie. Le point dur du Lot 0 (inclinaison limitée à l'arrêt) demeure, avec plus de marge. Les inerties de lacet plus faibles rendront la réponse en lacet plus vive.

## 5. Importer dans Onshape

1. Créer un document Onshape. Avec le plan gratuit, il est public d'office.
2. Cliquer sur **+ → Import** et choisir `cad/out/vei4_droit.step`, puis `vei4_incline35.step`. Garder l'option d'import en assemblage.
3. Onshape crée un Part Studio avec les pièces nommées, plus un assemblage.
4. Partager le lien du document. Les pièces importées sont des corps figés : le paramétrique reste dans `cad/vei4_cad.py`.

## 6. Limites

- La CAO est un concept : pas d'épaisseurs ni de structure, pas d'ouvrants, mannequin simplifié.
- Le mécanisme est idéalisé : pas de rotules ni de paliers détaillés, pivots de direction verticaux.
- La caisse est géométriquement pleine. Sa masse est celle d'une coque mince, et les passages de roue sont ignorés dans ce calcul (quelques pourcents de la surface).
- Fragilité numérique d'OpenCascade sur le loft : la coupe à la ceinture échoue à certaines hauteurs, et une coque mince par offset donne un solide invalide. Le script contrôle la validité de toutes les pièces à chaque génération.
