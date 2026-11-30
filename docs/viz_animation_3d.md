# Animation 3D des essais (Three.js)

*Version du 30/11/2026. Code : `viz/export_runs.py` (données), `viz/index.html`, `viz/app.js`, `viz/vehicule.js`, `viz/courbes.js`.*

## 1. Ce que c'est

Une page web qui rejoue les essais du Lot 2b : le véhicule de la CAO (Lot 3) est animé par les sorties de la FMU M2, avec les courbes synchronisées à côté.

- **Essais** : double changement de voie avec conducteur simulé (30, 50, 80 km/h), sinus avec palier et échelon de volant (80 km/h), pour les quatre lois (DTC, LQR, MPC volant figé, MPC volant extrapolé). Soit 20 essais.
- **Comparaison** : un second essai du même scénario s'affiche en fantôme bleu, synchronisé par le temps ou par l'abscisse X (à X égal, on voit directement l'écart latéral entre les deux lois).
- **Caméras** : poursuite, dessus, cockpit (la caméra est liée à la caisse et s'incline avec elle), bord de piste, face, orbite libre, vue d'ensemble. Les touches 1 à 7 les sélectionnent, la barre d'espace lance ou arrête la lecture, les flèches avancent image par image.
- **Surcouches** : chemin du conducteur, point visé à 0,6 s (l'anticipation du modèle de Donges), trajectoire, efforts pneus (Fz en vert, rouge sous 15 % de la charge statique ; Fy en magenta), cônes.
- **Instruments** : volant, inclinaison vue de l'arrière avec la limite de 35°, charges des quatre roues, vitesse, accélération ressentie à la tête, lacet, LTR.

```powershell
uv run python -m viz.export_runs
```

```powershell
uv run python -m http.server 8765
```

Puis ouvrir http://127.0.0.1:8765/viz/. Le serveur doit tourner à la racine du dépôt, parce que la page lit les STL dans `cad/out/stl_droit/`. Three.js 0.160 est chargé depuis jsDelivr.

## 2. Du M2 à la CAO

Les deux modèles ne sont pas géométriquement identiques. Dans le M2, la roue est à l'aplomb du montant (w = 0) et les traverses mesurent la voie (0,70 m). Dans la CAO, la roue est déportée de w = 0,10 m et les traverses mesurent 0,50 m. On ne recopie donc pas les angles articulaires du M2. On rejoue la **cinématique de la CAO** (`cinematique()` de `cad/vei4_cad.py`), pilotée par l'inclinaison φ du M2 :

- la caisse tourne de −φ autour de l'axe x au sol ;
- les traverses tournent de β = asin(2·w·sin φ / L) ;
- les montants restent parallèles à la caisse, et les roues avant braquent de l'angle réel du pivot (`v.av.coinG.pivot.phi`, après la dynamique de l'actionneur) ;
- le volant SBW tourne de l'angle volant du conducteur.

Avec cette construction, les quatre roues touchent le sol par construction. C'est exact tant qu'elles sont toutes chargées. La flexion des ressorts du M2 (jusqu'à 12° d'écart entre traverses et caisse au DTC à 30 km/h) n'apparaît pas, puisque la CAO n'a pas de suspension.

**Roues levées.** Quand la charge d'un côté tombe sous 150 N, on fait basculer tout le véhicule autour des roues restées au sol. L'angle de la cinématique tend alors vers l'angle traverse / caisse du M2, et la caisse garde l'inclinaison φ du M2. C'est ce qu'on voit au sinus avec palier avec le LQR (roues gauches levées pendant 0,44 s).

**Chavirement.** Le M2 n'a pas de contact caisse / sol. Après le chavirement du DTC au sinus avec palier, il donne des valeurs sans signification physique (plus de 900 °/s de lacet). L'essai est donc coupé 0,2 s après le passage à 90°, et le basculement s'arrête véhicule couché sur le flanc.

## 3. Les cônes

Le chemin du Lot 2b (deux cycloïdes de 3 m à 0,5 g) n'est pas celui de l'ISO 3888. Les cônes sont posés sur ses parties droites, avec les largeurs de couloir de l'ISO 3888-1 (1,1·b + 0,25 m à l'entrée, 1,2·b + 0,25 dans la voie de gauche, 1,3·b + 0,25 à la sortie, b = 0,874 m). Un cône est touché quand il entre dans l'empreinte au sol de la caisse.

Le nombre de cônes touchés reprend donc la colonne « écart trajectoire » du Lot 2b. Il mesure surtout le **conducteur simulé**, qui ne s'adapte pas au véhicule, et non la loi de commande. Le MPC volant extrapolé touche le plus de cônes, alors qu'il a la meilleure marge au renversement (voir les limites du Lot 2b).

## 4. Données

`viz/data/runs.json` (1,6 Mo) contient, pour chaque essai, 27 canaux à 50 Hz et les métriques du Lot 2b, qu'on retrouve à l'identique dans `figures/lot2b_resultats.md`. Les canaux ajoutés pour l'animation sont lus dans la FMU par `PlanteM2(viz=True)` (`mpc/conduite.py`) : pose complète de la caisse, angle des traverses, braquage réel, Fz et Fy des quatre pneus.
