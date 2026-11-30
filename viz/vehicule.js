// VEI-4 en Three.js : pièces STL de la CAO (cad/out/stl_droit) et cinématique d'inclinaison
// reprise de cad/vei4_cad.py :: cinematique().
// Repère véhicule : x avant, y gauche, z haut, origine au sol à l'aplomb du CdG.
// Inclinaison phi > 0 vers la gauche : la caisse tourne de -phi autour de l'axe x au sol.
import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js';

const DOSSIER_STL = '../cad/out/stl_droit/';

const PIECES_CAISSE = ['coque', 'vitrage', 'plancher_equipements', 'batterie', 'siege', 'occupant',
  'volant_colonne_SBW', 'actionneur_AV', 'actionneur_AR'];
const PIECES_ESSIEU = ['traverse_sup_AV', 'traverse_inf_AV', 'traverse_sup_AR', 'traverse_inf_AR',
  'montant_AVG', 'montant_AVD', 'montant_ARG', 'montant_ARD', 'pneu_AVG', 'jante_AVG'];

// Couleurs de cad/vei4_cad.py (COULEURS), sauf la coque, mise en peinture
const MATIERES = {
  coque: { color: '#1d6f8c', metalness: 0.55, roughness: 0.32, clearcoat: 1.0, clearcoatRoughness: 0.08 },
  vitrage: { color: '#1b2833', metalness: 0.1, roughness: 0.05, transparent: true, opacity: 0.45 },
  plancher_equipements: { color: '#3A3D42', roughness: 0.8 },
  batterie: { color: '#1F6FB2', roughness: 0.6 },
  siege: { color: '#2A2A2A', roughness: 0.9 },
  occupant: { color: '#C8A27A', roughness: 0.8 },
  volant_colonne_SBW: { color: '#202020', roughness: 0.5 },
  actionneur: { color: '#E86A17', metalness: 0.3, roughness: 0.4 },
  traverse: { color: '#8A9099', metalness: 0.7, roughness: 0.35 },
  montant: { color: '#8A9099', metalness: 0.7, roughness: 0.35 },
  pneu: { color: '#151515', roughness: 0.92 },
  jante: { color: '#B8BCC2', metalness: 0.85, roughness: 0.25 },
};

export async function chargerGeometries() {
  const loader = new STLLoader();
  const noms = [...PIECES_CAISSE, ...PIECES_ESSIEU];
  const geoms = await Promise.all(noms.map(n => loader.loadAsync(`${DOSSIER_STL}${n}.stl`)));
  // Normales lissées sous 35° d'écart, arêtes vives au-delà (boîtes, chanfreins)
  return Object.fromEntries(noms.map((n, i) => [n, toCreasedNormals(geoms[i], THREE.MathUtils.degToRad(35))]));
}

function matiere(cle, fantome) {
  const p = { ...MATIERES[cle] };
  if (fantome) {
    Object.assign(p, { color: cle === 'pneu' ? '#2a3d55' : '#6fa8ff', transparent: true, opacity: 0.28,
      depthWrite: false, metalness: 0.1, roughness: 0.6, clearcoat: 0 });
  }
  return new THREE.MeshPhysicalMaterial(p);
}

const cleMatiere = n => n.startsWith('actionneur') ? 'actionneur' : n.split('_')[0] === 'volant' ? 'volant_colonne_SBW'
  : ['traverse', 'montant', 'pneu', 'jante'].find(k => n.startsWith(k)) ?? n;

export class Vehicule {
  /**
   * geoms : géométries STL (repère monde, caisse droite) ; geo : géométrie CAO (Geo de vei4_cad.py).
   */
  constructor(geoms, geo, { fantome = false } = {}) {
    this.geo = geo;
    this.fantome = fantome;
    const mats = {};
    const mesh = (nom, geom) => {
      const cle = cleMatiere(nom);
      mats[cle] ??= matiere(cle, fantome);
      const m = new THREE.Mesh(geom, mats[cle]);
      m.castShadow = !fantome;
      m.receiveShadow = !fantome && cle !== 'vitrage';
      if (fantome) m.renderOrder = 2;
      return m;
    };

    // pose monde (X, Y, cap) > levage (roues décollées : rotation autour de la ligne de contact extérieure)
    // > corps (repère véhicule) > caisse inclinée / pièces d'essieu placées par la cinématique
    this.racine = new THREE.Group();
    this.levage = new THREE.Group();
    this.corps = new THREE.Group();
    this.racine.add(this.levage);
    this.levage.add(this.corps);
    this.caisse = new THREE.Group();
    this.corps.add(this.caisse);
    for (const n of PIECES_CAISSE.filter(n => n !== 'volant_colonne_SBW')) this.caisse.add(mesh(n, geoms[n]));
    // Volant : tourne autour de sa colonne (Rot(Y=-65) en (0,22, 0, 0,88) dans la CAO), axe vers le conducteur
    this.axeVolant = new THREE.Vector3(Math.sin(THREE.MathUtils.degToRad(-65)), 0, Math.cos(THREE.MathUtils.degToRad(-65)));
    this.volant = new THREE.Group();
    this.volant.position.set(0.22, 0, 0.88);
    this.volant.add(mesh('volant_colonne_SBW', geoms.volant_colonne_SBW.clone().translate(-0.22, 0, -0.88)));
    // Le tore de la CAO n'a pas de branches : on en ajoute trois et un repère jaune en haut,
    // dans le plan du volant (repère local : +x vers le haut du volant, z = axe de colonne)
    const plan = new THREE.Group();
    plan.rotation.set(0, THREE.MathUtils.degToRad(-65), 0);
    const matVolant = mats.volant_colonne_SBW;
    for (const a of [Math.PI, Math.PI / 2 + 0.25, -Math.PI / 2 - 0.25]) {
      const b = new THREE.Mesh(new THREE.BoxGeometry(0.15, 0.025, 0.012).translate(0.075, 0, 0), matVolant);
      b.rotation.z = a;
      plan.add(b);
    }
    const repere = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.03, 0.035),
      fantome ? matVolant : new THREE.MeshStandardMaterial({ color: '#f5c518', roughness: 0.4 }));
    repere.position.x = 0.16;
    plan.add(repere);
    this.volant.add(plan);
    this.caisse.add(this.volant);

    const { x_av, x_ar, z_sup, z_inf, R, w, L } = geo;
    // Géométries recentrées sur leur articulation
    const centre = (g, x, y, z) => g.clone().translate(-x, -y, -z);
    const pneu = centre(geoms.pneu_AVG, x_av, L / 2 + w, R);
    const jante = centre(geoms.jante_AVG, x_av, L / 2 + w, R);
    const rayons = this._rayons(mats, mesh);

    this.essieux = [];
    for (const [tag, x] of [['AV', x_av], ['AR', x_ar]]) {
      const e = { tag, x, directeur: tag === 'AV', traverses: {}, coins: [] };
      for (const [niv, z] of [['sup', z_sup], ['inf', z_inf]]) {
        const g = new THREE.Group();
        g.add(mesh(`traverse_${niv}_${tag}`, centre(geoms[`traverse_${niv}_${tag}`], x, 0, z)));
        this.corps.add(g);
        e.traverses[niv] = { groupe: g, z };
      }
      for (const [s, cote] of [[1, 'G'], [-1, 'D']]) {
        const montant = new THREE.Group();
        montant.add(mesh(`montant_${tag}${cote}`, centre(geoms[`montant_${tag}${cote}`], x, s * L / 2, z_sup)));
        const fusee = new THREE.Group();                       // centre roue, axe de pivot // montant
        fusee.position.set(0, s * w, -(z_sup - R));
        const braquage = new THREE.Group();
        const rotation = new THREE.Group();
        rotation.add(mesh('pneu', pneu), mesh('jante', jante), rayons.clone());
        braquage.add(rotation);
        fusee.add(braquage);
        montant.add(fusee);
        this.corps.add(montant);
        e.coins.push({ s, cote, montant, braquage, rotation });
      }
      this.essieux.push(e);
    }
  }

  // Jante pleine dans la CAO : on ajoute cinq branches pour voir la roue tourner
  _rayons(mats) {
    const g = new THREE.Group();
    mats.rayon ??= matiere('jante', this.fantome);
    const geom = new THREE.BoxGeometry(0.028, 0.07, 0.13).translate(0, 0, 0.1);
    for (let k = 0; k < 5; k++) {
      const m = new THREE.Mesh(geom, mats.rayon);
      m.rotation.y = k * 2 * Math.PI / 5;
      m.castShadow = !this.fantome;
      g.add(m);
    }
    return g;
  }

  /**
   * e : { X, Y, psi, phi_c (inclinaison cinématique), tau (levage), braq, spin, volant }
   */
  poser(e) {
    const { z_sup, w, L } = this.geo;
    this.racine.position.set(e.X, e.Y, 0);
    this.racine.rotation.set(0, 0, e.psi);

    // Roues décollées : pivot sur la ligne de contact du côté qui reste au sol
    const yp = -Math.sign(e.tau || 1) * (L / 2 + w);
    this.levage.position.set(0, yp, 0);
    this.levage.rotation.set(e.tau, 0, 0);
    this.corps.position.set(0, -yp, 0);

    const phi = e.phi_c;
    const beta = Math.asin(THREE.MathUtils.clamp(2 * w * Math.sin(phi) / L, -1, 1));
    this.caisse.rotation.set(-phi, 0, 0);
    this.volant.quaternion.setFromAxisAngle(this.axeVolant, e.volant ?? 0);
    const Rc = new THREE.Matrix4().makeRotationX(-phi);
    const Rb = new THREE.Matrix4().makeRotationX(beta);
    for (const ess of this.essieux) {
      for (const tr of Object.values(ess.traverses)) {
        tr.groupe.position.set(ess.x, 0, tr.z).applyMatrix4(Rc);
        tr.groupe.rotation.set(beta, 0, 0);
      }
      const pSup = new THREE.Vector3(ess.x, 0, z_sup).applyMatrix4(Rc);
      for (const c of ess.coins) {
        c.montant.position.copy(pSup).add(new THREE.Vector3(0, c.s * L / 2, 0).applyMatrix4(Rb));
        c.montant.rotation.set(-phi, 0, 0);
        c.braquage.rotation.set(0, 0, ess.directeur ? e.braq : 0);
        c.rotation.rotation.set(0, e.spin, 0);
      }
    }
  }

  /** Points de contact des roues (repère monde), pour les efforts pneus. Ordre AVG, AVD, ARG, ARD. */
  contacts() {
    const out = [];
    const v = new THREE.Vector3();
    for (const ess of this.essieux) {
      for (const c of ess.coins) {
        c.braquage.getWorldPosition(v);
        out.push({ p: new THREE.Vector3(v.x, v.y, 0), cle: `${ess.tag}${c.cote}` });
      }
    }
    return out;
  }

  /** Point du repère caisse (tête de l'occupant en (-0,36, 0, 1,18) dans la CAO) vers le monde. */
  versMonde(x, y, z) {
    this.racine.updateMatrixWorld(true);
    return this.caisse.localToWorld(new THREE.Vector3(x, y, z));
  }
}
