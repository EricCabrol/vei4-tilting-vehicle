"""Lecture d'un résultat CSV OpenModelica en dictionnaire {nom: tableau numpy}."""
import csv

import numpy as np


def lire(chemin):
    with open(chemin, newline="") as f:
        lignes = list(csv.reader(f))
    noms = [n.strip('"') for n in lignes[0]]
    data = np.array(lignes[1:], dtype=float)
    return {n: data[:, i] for i, n in enumerate(noms)}
