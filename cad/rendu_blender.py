"""Rendu d'aperçu des STL du VEI-4 avec Blender en mode sans interface (Cycles).

Usage :
  blender -b --factory-startup -P cad/rendu_blender.py -- <dossier_stl> <image.png> <vue>
  vue : "34" (trois-quarts avant), "face" (de face), "profil" (de côté)
"""
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

dossier, sortie, vue = sys.argv[sys.argv.index("--") + 1:][:3]

MATERIAUX = {   # préfixe de pièce : (couleur RGB, métal, rugosité, transmission)
    "coque": ((0.86, 0.85, 0.82), 0.0, 0.32, 0.0),
    "vitrage": ((0.10, 0.14, 0.18), 0.0, 0.03, 0.85),
    "plancher": ((0.10, 0.10, 0.11), 0.0, 0.6, 0.0),
    "batterie": ((0.05, 0.25, 0.55), 0.0, 0.5, 0.0),
    "siege": ((0.06, 0.06, 0.06), 0.0, 0.7, 0.0),
    "occupant": ((0.55, 0.42, 0.32), 0.0, 0.8, 0.0),
    "volant": ((0.03, 0.03, 0.03), 0.0, 0.5, 0.0),
    "actionneur": ((0.95, 0.38, 0.05), 0.2, 0.35, 0.0),
    "traverse": ((0.55, 0.57, 0.60), 1.0, 0.30, 0.0),
    "montant": ((0.55, 0.57, 0.60), 1.0, 0.30, 0.0),
    "pneu": ((0.02, 0.02, 0.02), 0.0, 0.85, 0.0),
    "jante": ((0.75, 0.76, 0.78), 1.0, 0.22, 0.0),
}


def materiau(nom, couleur, metal, rugo, trans):
    m = bpy.data.materials.new(nom)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*couleur, 1.0)
    b.inputs["Metallic"].default_value = metal
    b.inputs["Roughness"].default_value = rugo
    for cle in ("Transmission Weight", "Transmission"):
        if cle in b.inputs:
            b.inputs[cle].default_value = trans
    return m


def regarder(obj, cible):
    obj.rotation_euler = (Vector(cible) - obj.location).to_track_quat("-Z", "Y").to_euler()


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
mats = {k: materiau(k, *v) for k, v in MATERIAUX.items()}

for stl in sorted(Path(dossier).glob("*.stl")):
    bpy.ops.wm.stl_import(filepath=str(stl))
    obj = bpy.context.selected_objects[0]
    obj.name = stl.stem
    cle = next(k for k in MATERIAUX if stl.stem.startswith(k))
    obj.data.materials.append(mats[cle])
    bpy.ops.object.shade_auto_smooth() if hasattr(bpy.ops.object, "shade_auto_smooth") else None

# Sol et éclairage
bpy.ops.mesh.primitive_plane_add(size=40, location=(0, 0, 0))
sol = bpy.context.object
sol.data.materials.append(materiau("sol", (0.80, 0.80, 0.80), 0.0, 0.55, 0.0))
bpy.ops.object.light_add(type="SUN", location=(4, 3, 6))
soleil = bpy.context.object
soleil.data.energy = 3.0
soleil.data.angle = math.radians(8)
regarder(soleil, (0, 0, 0))
bpy.ops.object.light_add(type="AREA", location=(-3, -4, 3))
fill = bpy.context.object
fill.data.energy = 600
fill.data.size = 4
regarder(fill, (0, 0, 0.6))
scene.world = bpy.data.worlds.new("monde")
scene.world.use_nodes = True
scene.world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.92, 0.93, 0.95, 1)
scene.world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.8

# Caméra
vues = {"34": ((3.9, 3.0, 1.55), (0.0, 0.0, 0.62), 45),
        "face": ((6.5, 0.0, 0.85), (0.0, 0.0, 0.70), 60),
        "profil": ((0.0, 6.5, 0.85), (0.0, 0.0, 0.70), 50)}
pos, cible, focale = vues[vue]
bpy.ops.object.camera_add(location=pos)
cam = bpy.context.object
cam.data.lens = focale
regarder(cam, cible)
scene.camera = cam

# Rendu
scene.render.engine = "CYCLES"
scene.cycles.samples = 64
scene.cycles.use_denoising = True
scene.render.resolution_x, scene.render.resolution_y = 1600, 1000
scene.view_settings.view_transform = "AgX" if "AgX" in [i.identifier for i in scene.view_settings.bl_rna.properties["view_transform"].enum_items] else "Filmic"
scene.render.filepath = str(Path(sortie).resolve())
bpy.ops.render.render(write_still=True)
print("rendu écrit :", scene.render.filepath)
