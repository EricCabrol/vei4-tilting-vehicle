# VEI-4 : démonstrateur de véhicule étroit inclinable à 4 roues

Démonstrateur indépendant qui illustre la chaîne de développement d'un véhicule urbain étroit à inclinaison active et direction steer-by-wire : hypothèses, simulation, commande (jusqu'au MPC), CAO et rendus.

> Projet personnel, construit à partir de l'état de l'art public. Il n'utilise aucune donnée, aucun plan ni aucun élément de brevet d'un tiers.

## Avancement

| Lot | Contenu | État |
|---|---|---|
| 0 | Hypothèses et ordres de grandeur : [docs/lot0_hypotheses.md](docs/lot0_hypotheses.md) | ✅ |
| 1 · M1 | Modèle linéaire, stabilité, DTC contre LQR : [docs/m1_modele_lineaire.md](docs/m1_modele_lineaire.md) | ✅ |
| 1 · M2 | Modèle multicorps Modelica (2 parallélogrammes, 4 pneus), export FMU | à faire |
| 2 | MPC (CasADi) en co-simulation avec la FMU (FMPy) | à faire |
| 3 | CAO de concept Onshape | à faire |
| 4 | Rendus Blender pilotés par la simulation | à faire |
| 5 | Code MPC embarqué (acados), boucle temps réel | à faire |

## Lancer

```powershell
uv sync
uv run python -m m1.lot0      # ordres de grandeur (tableaux Markdown)
uv run python -m m1.run_m1    # analyse M1, figures dans figures/
```

## Structure

```
m1/params.py        hypothèses du véhicule
m1/lot0.py          ordres de grandeur
m1/model.py         modèle linéaire, virage stabilisé, LTR
m1/controllers.py   DTC (PD) et LQR
m1/run_m1.py        pôles, double changement de voie, balayage en vitesse
docs/               notes techniques
figures/            figures et tableaux générés
```
