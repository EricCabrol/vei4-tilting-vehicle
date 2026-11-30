# VEI-4 : démonstrateur de véhicule étroit inclinable à 4 roues

Démonstrateur indépendant qui illustre la chaîne de développement d'un véhicule urbain étroit à inclinaison active et direction steer-by-wire : hypothèses, simulation, commande (jusqu'au MPC), CAO et rendus.

> Projet personnel, construit à partir de l'état de l'art public. Il n'utilise aucune donnée, aucun plan ni aucun élément de brevet d'un tiers.

## Avancement

| Lot | Contenu | État |
|---|---|---|
| 0 | Hypothèses et ordres de grandeur : [docs/lot0_hypotheses.md](docs/lot0_hypotheses.md) | ✅ |
| 1 · M1 | Modèle linéaire, stabilité, DTC contre LQR : [docs/m1_modele_lineaire.md](docs/m1_modele_lineaire.md) | ✅ |
| 1 · M2 | Modèle multicorps Modelica, export FMU, co-simulation, comparaison M1 : [docs/m2_modele_multicorps.md](docs/m2_modele_multicorps.md) | ✅ |
| 2 | MPC (CasADi + OSQP) en co-simulation avec la FMU : [docs/lot2_mpc.md](docs/lot2_mpc.md) | ✅ |
| 2b | Véhicule conduit : modèle de référence volant → lacet, MPC sur intention, conducteur simulé, essais ISO 7401 et sinus avec palier : [docs/lot2b_vehicule_conduit.md](docs/lot2b_vehicule_conduit.md) | ✅ |
| 3 | CAO de concept build123d, export STEP pour Onshape, rendus Blender : [docs/lot3_cao.md](docs/lot3_cao.md) | ✅ |
| 3b | Animation 3D (Three.js) des essais du Lot 2b : FMU M2 + CAO du Lot 3 : [docs/viz_animation_3d.md](docs/viz_animation_3d.md) | ✅ |
| 4 | Rendus Blender pilotés par la simulation | à faire |
| 5 | Code MPC embarqué (acados), boucle temps réel | à faire |

## Lancer

```powershell
uv sync
uv run python -m m1.lot0      # ordres de grandeur (tableaux Markdown)
uv run python -m m1.run_m1    # analyse M1, figures dans figures/
```

CAO : `uv run python -m cad.vei4_cad` (STEP et masses dans `cad/out/`), puis les rendus avec Blender (voir la note Lot 3).

Pour le M2, il faut OpenModelica 1.27 pour générer la FMU (voir la note M2), puis lancer `uv run python -m m2.run_m2` (M1 contre M2) ou `uv run python -m mpc.run_mpc` (DTC / LQR / MPC, environ 4 min), ou `uv run python -m mpc.run_lot2b` (véhicule conduit, environ 10 min).

Animation 3D, en ligne : **https://ericcabrol.github.io/vei4-tilting-vehicle/** (publiée par `.github/workflows/pages.yml` à chaque push qui touche `viz/`). En local : `uv run python -m viz.export_runs` (20 essais sur la FMU M2, environ 6 min), puis `uv run python -m http.server 8765` à la racine et ouvrir http://127.0.0.1:8765/viz/ (il faut les STL de `cad/out/stl_droit/`).

## Structure

```
m1/params.py        hypothèses du véhicule
m1/lot0.py          ordres de grandeur
m1/model.py         modèle linéaire, virage stabilisé, LTR
m1/controllers.py   DTC (PD) et LQR
m1/run_m1.py        pôles, double changement de voie, balayage en vitesse
m1/sim.py           scénario et simulation M1 (partagés avec M2)
m2/VEI4.mo          modèle multicorps Modelica (pneu, essieu inclinable, véhicule, enveloppe FMU)
m2/cosim.py         pilotage de la FMU depuis Python (FMPy)
m2/run_m2.py        comparaison M1 / M2
mpc/controller.py   MPC linéaire inclinaison + SBW (QP OSQP via CasADi)
mpc/sim.py          MPC en boucle fermée sur M1
mpc/run_mpc.py      DTC / LQR / MPC sur la FMU M2
mpc/reference.py    modèle de référence volant -> lacet (équivalent ESP)
mpc/intention.py    MPC sur intention conducteur (suivi de lacet, critère à la tête)
mpc/conduite.py     conducteur simulé, essais normalisés, boucle M1 / M2
mpc/run_lot2b.py    véhicule conduit : DTC / LQR / MPC sur la FMU M2
cad/vei4_cad.py     CAO paramétrique (build123d), cinématique d'inclinaison, STEP, masses
cad/rendu_blender.py  rendus Cycles des STL (Blender sans interface)
viz/export_runs.py  essais du Lot 2b sur la FMU M2 -> viz/data/runs.json
viz/index.html      animation Three.js (app.js : scène, caméras ; vehicule.js : CAO et cinématique ; courbes.js)
docs/               notes techniques
figures/            figures et tableaux générés
```
