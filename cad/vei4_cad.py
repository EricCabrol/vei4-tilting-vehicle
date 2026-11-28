"""Lot 3 : CAO de concept du VEI-4 en build123d (code = source de vérité, export STEP pour Onshape).

Usage : uv run python -m cad.vei4_cad
Sorties dans cad/out/ :
  vei4_droit.step, vei4_incline35.step   assemblages (pièces nommées et colorées)
  stl_droit/, stl_incline35/             une pièce par fichier, pour Blender
  proprietes_masse.json                  masses, CdG et inerties (caisse inclinable et véhicule)

Repère : x vers l'avant, y à gauche, z vers le haut, origine au sol à l'aplomb du CdG.
Cinématique d'inclinaison (inclinaison phi vers la gauche) :
- la caisse et tout ce qui lui est lié tournent de phi autour de l'axe x passant par le sol ;
- les montants restent parallèles à la caisse (parallélogramme) ;
- les traverses tournent de beta = asin(2.w.sin(phi)/L) pour garder les 4 roues au sol,
  w étant le déport de la roue par rapport à son montant et L la longueur des traverses.
"""
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from build123d import (Box, Color, Compound, Cylinder, Plane, Pos, RectangleRounded, Rot, Sphere,
                       Torus, export_step, export_stl, fillet, loft, offset, split, Keep, Axis)
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

from m1.params import P

OUT = Path(__file__).resolve().parent / "out"
Z_CEINTURE = 0.90      # ligne de ceinture ; à 0,92-1,00 m la coupe du loft donne un solide invalide


@dataclass(frozen=True)
class Geo:
    R: float = 0.25          # rayon de roue
    l_roue: float = 0.115    # largeur de pneu
    z_sup: float = 0.40      # pivot traverse supérieure (comme M2)
    z_inf: float = 0.15      # pivot traverse inférieure
    w: float = 0.10          # déport roue / montant (montant à l'intérieur de la roue)
    x_av: float = P.a
    x_ar: float = -P.b

    @property
    def L(self):             # longueur des traverses : voie = L + 2w
        return P.voie - 2 * self.w


G_ = Geo()

# Masses affectées aux pièces [kg] : caisse inclinable = 400 kg, comme le M2
MASSES = {
    "coque": 140.0, "plancher_equipements": 68.0, "vitrage": 15.0, "batterie": 60.0,
    "siege": 12.0, "occupant": 80.0, "volant_colonne_SBW": 5.0,
    "actionneur_AV": 10.0, "actionneur_AR": 10.0,
    "traverse": 3.0, "montant": 4.0, "pneu": 4.0, "jante": 4.0,
}

COULEURS = {
    "coque": "#E8E6E1", "plancher_equipements": "#3A3D42", "vitrage": "#2B3A4A", "batterie": "#1F6FB2",
    "siege": "#2A2A2A", "occupant": "#C8A27A", "volant_colonne_SBW": "#202020",
    "actionneur": "#E86A17", "traverse": "#8A9099", "montant": "#8A9099", "pneu": "#151515", "jante": "#B8BCC2",
}


# ---------------------------------------------------------------- pièces dans le repère caisse
def section(x, demi_largeur, z_bas, z_haut, rayon):
    h = z_haut - z_bas
    pl = Plane(origin=(x, 0, (z_bas + z_haut) / 2), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    return pl * RectangleRounded(2 * demi_largeur, h, min(rayon, 0.49 * min(2 * demi_largeur, h)))


def volumes_caisse():
    """Volume extérieur de la caisse (loft) et volume intérieur décalé de 6 mm (pour la masse de coque)."""
    # (x, demi-largeur, z bas, z haut, rayon d'arrondi) : cabine pleine largeur entre les essieux,
    # nez et poupe étroits pour laisser passer les roues (voie 0,70 m, flanc intérieur à 0,29 m)
    sections = [
        (-1.30, 0.17, 0.40, 0.85, 0.12),
        (-0.95, 0.24, 0.27, 1.22, 0.15),
        (-0.55, 0.425, 0.13, 1.45, 0.20),
        (0.10, 0.425, 0.13, 1.50, 0.22),
        (0.65, 0.425, 0.13, 1.33, 0.20),
        (1.00, 0.24, 0.27, 0.95, 0.15),
        (1.30, 0.15, 0.35, 0.62, 0.10),
    ]
    volume = loft([section(*s) for s in sections], ruled=False)
    return volume, offset(volume, amount=-0.006)


def ceinture(volume):
    """Sépare la caisse à la ligne de ceinture : (coque, vitrage)."""
    return (split(volume, bisect_by=Plane.XY.offset(Z_CEINTURE), keep=Keep.BOTTOM),
            split(volume, bisect_by=Plane.XY.offset(Z_CEINTURE), keep=Keep.TOP))


def caisse(bas, haut):
    """Pièces liées à la caisse (repère caisse = repère monde caisse droite).

    bas, haut : coque (avec passages de roue) et vitrage. La géométrie est le volume plein
    (une coque mince par offset donne un solide invalide pour les booléens) ; sa masse est
    calculée comme une coque de 6 mm.
    """
    p = {
        "coque": bas,
        "vitrage": haut,
        "plancher_equipements": Pos(0.05, 0, 0.165) * Box(1.15, 0.66, 0.05),
        "batterie": Pos(-0.10, 0, 0.215) * Box(1.00, 0.60, 0.05),
        "siege": (Pos(-0.15, 0, 0.36) * Box(0.45, 0.48, 0.08))
                 + (Pos(-0.40, 0, 0.72) * Rot(Y=-12) * Box(0.08, 0.48, 0.70)),
        "occupant": (Pos(-0.12, 0, 0.47) * Box(0.45, 0.38, 0.15))           # cuisses
                    + (Pos(-0.30, 0, 0.78) * Rot(Y=-12) * Box(0.22, 0.40, 0.55))  # torse
                    + (Pos(-0.36, 0, 1.18) * Sphere(0.11))                  # tête (z ~ 1,18 m)
                    + (Pos(0.20, 0, 0.30) * Box(0.30, 0.30, 0.12)),          # jambes
        "volant_colonne_SBW": (Pos(0.22, 0, 0.88) * Rot(Y=-65) * Torus(0.16, 0.015))
                              + (Pos(0.36, 0, 0.80) * Rot(Y=-65) * Cylinder(0.02, 0.30)),
    }
    for nom, x in (("actionneur_AV", G_.x_av), ("actionneur_AR", G_.x_ar)):
        p[nom] = Pos(x - np.sign(x) * 0.12, 0, G_.z_sup) * Rot(Y=90) * Cylinder(0.065, 0.16)
    return p


# ---------------------------------------------------------------- pièces d'essieu (repères locaux)
def traverse():
    return Box(0.05, G_.L + 0.06, 0.045)


def montant(s):
    """Origine à l'articulation haute, axe vers le bas ; fusée vers la roue (côté s = ±1)."""
    h = G_.z_sup - G_.z_inf
    corps = Pos(0, 0, -h / 2) * Box(0.045, 0.045, h + 0.05)
    fusee = Pos(0, s * G_.w / 2, -(G_.z_sup - G_.R)) * Rot(X=90) * Cylinder(0.022, G_.w)
    return corps + fusee


def roue():
    """Axe de roue selon y."""
    pneu = Rot(X=90) * Cylinder(G_.R, G_.l_roue)
    pneu = fillet(pneu.edges(), 0.04) - Rot(X=90) * Cylinder(G_.R - 0.065, G_.l_roue)
    jante = Rot(X=90) * Cylinder(G_.R - 0.065, G_.l_roue - 0.02)
    jante = jante - Pos(0, 0, 0) * Rot(X=90) * Cylinder(G_.R - 0.09, G_.l_roue - 0.05)
    moyeu = Rot(X=90) * Cylinder(0.05, G_.l_roue - 0.02)
    return pneu, jante + moyeu


# ---------------------------------------------------------------- cinématique
def cinematique(phi_deg):
    """Placements (repère monde) pour une inclinaison phi : caisse, traverses, montants, centres roue."""
    phi = np.radians(phi_deg)
    beta_deg = np.degrees(np.arcsin(2 * G_.w * np.sin(phi) / G_.L))
    rot_caisse = Rot(X=-phi_deg)
    k = {"rot_caisse": rot_caisse, "beta": beta_deg, "traverses": {}, "montants": {}, "roues": {}}
    for tag, x in (("AV", G_.x_av), ("AR", G_.x_ar)):
        for niveau, z in (("sup", G_.z_sup), ("inf", G_.z_inf)):
            P0 = (rot_caisse * Pos(x, 0, z)).position
            k["traverses"][(tag, niveau)] = Pos(P0) * Rot(X=beta_deg)
        P0 = (rot_caisse * Pos(x, 0, G_.z_sup)).position
        for s_, cote in ((1, "G"), (-1, "D")):
            bout = Pos(P0) * Rot(X=beta_deg) * Pos(0, s_ * G_.L / 2, 0)
            haut = Pos(bout.position) * rot_caisse
            k["montants"][(tag, cote, s_)] = haut
            k["roues"][(tag, cote)] = haut * Pos(0, s_ * G_.w, -(G_.z_sup - G_.R))
    return k


def decouper_passages_de_roue(coque, n=5, marge=0.03, surlargeur_av=0.08):
    """Retire de la coque l'enveloppe balayée par chaque roue, dans le repère caisse.

    Les montants restant parallèles à la caisse, une roue ne fait que translater par rapport à elle,
    le long d'un arc (±19 cm en hauteur à ±35°). On soustrait n cylindres le long de cet arc, un par un
    (plus robuste qu'une grosse union). À l'avant, une surlargeur couvre le braquage (environ ±15°).
    """
    for phi in np.linspace(-P.phi_max_deg, P.phi_max_deg, n):
        k = cinematique(phi)
        for (tag, _), loc in k["roues"].items():
            largeur = G_.l_roue + 2 * marge + (surlargeur_av if tag == "AV" else 0.0)
            cyl = Rot(X=phi) * loc * Rot(X=90) * Cylinder(G_.R + marge, largeur)
            coque = coque - cyl
    return coque


# ---------------------------------------------------------------- assemblage pour une inclinaison
def assemblage(phi_deg, coque, vitrage):
    """Liste de (nom, forme en repère monde, nom de masse, groupe)."""
    k = cinematique(phi_deg)
    rot_caisse = k["rot_caisse"]
    pieces = []
    for nom, forme in caisse(coque, vitrage).items():
        pieces.append((nom, rot_caisse * forme, nom, "caisse"))
    pneu, jante = roue()
    for (tag, niveau), loc in k["traverses"].items():
        pieces.append((f"traverse_{niveau}_{tag}", loc * traverse(), "traverse", "essieu"))
    for (tag, cote, s_), loc in k["montants"].items():
        pieces.append((f"montant_{tag}{cote}", loc * montant(s_), "montant", "essieu"))
    for (tag, cote), loc in k["roues"].items():
        pieces.append((f"pneu_{tag}{cote}", loc * pneu, "pneu", "essieu"))
        pieces.append((f"jante_{tag}{cote}", loc * jante, "jante", "essieu"))
    return pieces, k["beta"]


# ---------------------------------------------------------------- propriétés de masse
def proprietes(forme):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(forme.wrapped, g)
    c = g.CentreOfMass()
    M = g.MatrixOfInertia()
    I = np.array([[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    return g.Mass(), np.array([c.X(), c.Y(), c.Z()]), I


def _a_origine(V, c, I):
    return I + V * (c @ c * np.eye(3) - np.outer(c, c))


def difference(a, b):
    """Propriétés (densité 1) du volume a privé du volume b, b inclus dans a."""
    (V1, c1, I1), (V2, c2, I2) = a, b
    V = V1 - V2
    c = (V1 * c1 - V2 * c2) / V
    I_O = _a_origine(V1, c1, I1) - _a_origine(V2, c2, I2)
    return V, c, I_O - V * (c @ c * np.eye(3) - np.outer(c, c))


def bilan(pieces, remplacements=None):
    """Masse, CdG et inertie (au CdG) d'un ensemble ; chaque pièce reçoit sa masse affectée.

    remplacements : {nom: (V, c, I)} pour les pièces dont la répartition de masse n'est pas
    celle du volume plein (la coque).
    """
    remplacements = remplacements or {}
    elems = []
    for nom, forme, cle, _ in pieces:
        V, c, I_unit = remplacements[nom] if nom in remplacements else proprietes(forme)
        m = MASSES[cle]
        elems.append((m, c, I_unit * m / V))
    m_tot = sum(e[0] for e in elems)
    cg = sum(e[0] * e[1] for e in elems) / m_tot
    I = np.zeros((3, 3))
    for m, c, Ic in elems:
        d = c - cg
        I += Ic + m * (d @ d * np.eye(3) - np.outer(d, d))
    return m_tot, cg, I


def couleur(cle):
    return Color(COULEURS["actionneur"] if cle.startswith("actionneur") else COULEURS[cle])


def interferences(pieces):
    """Volume commun entre chaque roue et la coque (0 attendu)."""
    coque = next(f for n, f, _, _ in pieces if n == "coque")
    res = {}
    for n, f, _, _ in pieces:
        if n.startswith("pneu"):
            try:
                res[n] = (coque & f).volume * 1e6        # cm³
            except Exception:
                res[n] = 0.0
    return res


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    rapport = {}
    # Ordre robuste : séparation à la ceinture, puis passages de roue dans la partie basse seulement
    ext, inte = volumes_caisse()
    (cq_e, vt_e), (cq_i, vt_i) = ceinture(ext), ceinture(inte)
    coque = decouper_passages_de_roue(cq_e)
    for nom, f in (("coque", coque), ("vitrage", vt_e), ("coque int.", cq_i), ("vitrage int.", vt_i)):
        if not f.is_valid:
            raise RuntimeError(f"solide invalide : {nom}")
    print("caisse construite, solides valides", flush=True)
    for pose, phi in (("droit", 0.0), ("incline35", 35.0)):
        pieces, beta = assemblage(phi, coque, vt_e)
        invalides = [n for n, f, _, _ in pieces if not f.is_valid]
        if invalides:
            raise RuntimeError(f"pièces invalides : {invalides}")
        enfants = []
        dossier_stl = OUT / f"stl_{pose}"
        dossier_stl.mkdir(exist_ok=True)
        for nom, forme, cle, _ in pieces:
            forme.label = nom
            forme.color = couleur(cle)
            enfants.append(forme)
            export_stl(forme, str(dossier_stl / f"{nom}.stl"), tolerance=0.001, angular_tolerance=0.2)
        export_step(Compound(children=enfants, label=f"VEI-4 {pose}"), str(OUT / f"vei4_{pose}.step"))
        bb = Compound(children=enfants).bounding_box()
        rapport[pose] = {
            "beta_traverses_deg": round(beta, 2),
            "encombrement_m": {"x": round(bb.size.X, 3), "y": round(bb.size.Y, 3), "z": round(bb.size.Z, 3)},
            "interference_pneu_coque_cm3": {k: round(v, 1) for k, v in interferences(pieces).items()},
        }
        print(f"{pose} : beta = {beta:.1f}°, encombrement {bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f} m", flush=True)

    # Masse de coque : lofts extérieur et intérieur non découpés (les passages de roue
    # ne retirent que quelques % de la surface)
    pieces, _ = assemblage(0.0, coque, vt_e)
    coques = {"coque": difference(proprietes(cq_e), proprietes(cq_i)),
              "vitrage": difference(proprietes(vt_e), proprietes(vt_i))}
    m_c, cg_c, I_c = bilan([p for p in pieces if p[3] == "caisse"], coques)
    m_v, cg_v, I_v = bilan(pieces, coques)
    rapport["caisse_inclinable"] = {"masse_kg": round(m_c, 1), "cdg_m": cg_c.round(3).tolist(),
                                    "Ixx_Iyy_Izz_kgm2": np.diag(I_c).round(1).tolist(),
                                    "Ixz_kgm2": round(I_c[0, 2], 1)}
    rapport["vehicule_complet"] = {"masse_kg": round(m_v, 1), "cdg_m": cg_v.round(3).tolist(),
                                   "Ixx_Iyy_Izz_kgm2": np.diag(I_v).round(1).tolist()}
    rapport["hypotheses_simulation"] = {"m_caisse": 400, "h_caisse": 0.59, "Ixx": 64, "Iyy": 250, "Izz": 243,
                                        "m_totale": P.m, "h_cdg_global": P.h}
    (OUT / "proprietes_masse.json").write_text(json.dumps(rapport, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(rapport, indent=2, ensure_ascii=False))
