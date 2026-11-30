// Animation 3D des essais du Lot 2b : FMU M2 + conducteur simulé, caisse et essieux de la CAO.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { chargerGeometries, Vehicule } from './vehicule.js';
import { Courbe } from './courbes.js';

const DEG = 180 / Math.PI;
const T_ANT = 0.6;                          // anticipation du conducteur (mpc/conduite.py)
const SCEN = { dlc: 'Double changement de voie', swd: 'Sinus avec palier', echelon: 'Échelon de volant' };
const GROUPES = {
  dlc: 'Double changement de voie (3 m), conducteur simulé',
  swd: 'Sinus avec palier, 80 km/h (essai ESC)',
  echelon: 'Échelon de volant (ISO 7401), 80 km/h, 0,4 g',
};
const COUL = { principal: '#f08c1a', compare: '#5aa9ff', consigne: '#c8ccd2' };
const LARGEUR = 0.874;                      // encombrement de la CAO, caisse droite [m]
const DEMI_LONGUEUR = 1.30;
const R_CONE = 0.15;                        // rayon du cercle de base des cônes [m]
const I_S = 12;                             // démultiplication volant / roues (mpc/reference.py)
const TT_MAX = 0.8 * 460 * 9.81 * 0.70 / 2; // saturation du couple d'inclinaison = LTR 0,8 (mpc/conduite.py)
const PART_AV = 0.9 / 1.9;                  // part du couple sur l'essieu avant, b / L (mpc/conduite.py)
const CAMERAS = [['poursuite', 'Poursuite'], ['dessus', 'Vue de dessus'], ['cockpit', 'Cockpit'],
  ['bord', 'Bord de piste'], ['face', 'Face'], ['orbite', 'Orbite libre'], ['ensemble', 'Vue d\'ensemble']];

const $ = id => document.getElementById(id);
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const fr = (v, n = 2) => v.toFixed(n).replace('.', ',');

// ------------------------------------------------------------------ données
const [donnees, geoms] = await Promise.all([
  fetch('data/runs.json').then(r => {
    if (!r.ok) throw new Error('viz/data/runs.json introuvable : lancer « uv run python -m viz.export_runs »');
    return r.json();
  }),
  chargerGeometries(),
]);
const geo = donnees.geo;
const essais = donnees.runs.map(preparer);
const parId = Object.fromEntries(essais.map(e => [e.id, e]));

function preparer(run) {
  let c = run.canaux;
  const dt = c.t[1] - c.t[0];
  // Chavirement : le M2 n'a pas de contact caisse / sol, la suite n'a plus de sens physique.
  // On arrête l'essai 0,2 s après le passage à 90°.
  const k90 = c.phi.findIndex(p => Math.abs(p) > Math.PI / 2);
  if (k90 >= 0) {
    c = Object.fromEntries(Object.entries(c).map(([k, v]) => [k, v.slice(0, k90 + Math.round(0.2 / dt))]));
    run = { ...run, canaux: c, coupe: c.t[k90] };
  }
  const n = c.t.length;
  const d = { ...c, s: [], ltr: [], fzmin: [], tau: [], phic: [], vit: [], puiss: [], cheminY: [] };
  let s = 0;
  for (let i = 0; i < n; i++) {
    if (i > 0) s += Math.hypot(c.X[i] - c.X[i - 1], c.Y[i] - c.Y[i - 1]);
    d.s.push(s);
    d.ltr.push(Math.max(Math.abs(c.LTR_f[i]), Math.abs(c.LTR_r[i])));
    d.fzmin.push(Math.min(c.Fz_AVG[i], c.Fz_AVD[i], c.Fz_ARG[i], c.Fz_ARD[i]));
    // phic : angle de la cinématique CAO (caisse / essieux) ; tau : basculement de l'ensemble autour
    // des roues restées au sol. La caisse est inclinée de tau - phic = -phi (bornée à 100°).
    // Quatre roues chargées : phic = phi, tau = 0 (l'écart q - phi du M2 n'est alors que la flexion
    // des ressorts, absente de la CAO). Un côté déchargé : phic tend vers l'angle traverse / caisse q
    // du M2, borné à ±52° (roues en l'air, rien n'arrête les traverses, qui font des tours).
    const q = clamp((c.q_f[i] + c.q_r[i]) / 2, -0.9, 0.9);
    const fzCote = q > c.phi[i] ? (c.Fz_AVG[i] + c.Fz_ARG[i]) / 2 : (c.Fz_AVD[i] + c.Fz_ARD[i]) / 2;
    const leve = clamp(1 - fzCote / 150, 0, 1);
    const phic = (1 - leve) * c.phi[i] + leve * q;
    d.phic.push(phic);
    d.tau.push(phic - clamp(c.phi[i], -1.75, 1.75));
  }
  for (let i = 0; i < n; i++) {
    const a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1);
    d.vit.push((d.s[b] - d.s[a]) / ((b - a) * dt));
    // Puissance mécanique des deux actionneurs : couple d'essieu x vitesse traverse / caisse [kW].
    // > 0 : le moteur fournit ; < 0 : il freine (énergie récupérable).
    const qp = q => (q[b] - q[a]) / ((b - a) * dt);
    d.puiss.push(c.Tt[i] * (PART_AV * qp(c.q_f) + (1 - PART_AV) * qp(c.q_r)) / 1000);
  }
  if (run.chemin) {
    const { X, Y } = run.chemin;
    for (const x of c.X) d.cheminY.push(interp(X, Y, x));
  }
  return { ...run, n, dt, tMax: c.t[n - 1], d };
}

function interp(xs, ys, x) {
  if (x <= xs[0]) return ys[0];
  if (x >= xs[xs.length - 1]) return ys[ys.length - 1];
  let lo = 0, hi = xs.length - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; (xs[m] <= x ? lo = m : hi = m); }
  const a = (x - xs[lo]) / (xs[hi] - xs[lo]);
  return ys[lo] * (1 - a) + ys[hi] * a;
}

const CLES = ['X', 'Y', 'psi', 'phi', 'phic', 'tau', 'braq', 'dv', 'r', 'a_tete', 'ltr', 'fzmin', 's', 'vit',
  'Fz_AVG', 'Fz_AVD', 'Fz_ARG', 'Fz_ARD', 'Fy_AVG', 'Fy_AVD', 'Fy_ARG', 'Fy_ARD'];

function echantillon(run, t) {
  const f = clamp(t / run.dt, 0, run.n - 1);
  const i = Math.floor(f), j = Math.min(i + 1, run.n - 1), a = f - i;
  const o = { t, i: f };
  for (const k of CLES) o[k] = run.d[k][i] * (1 - a) + run.d[k][j] * a;
  return o;
}

function tPourX(run, X) {
  const xs = run.d.X;
  for (let i = 1; i < run.n; i++) {
    if (xs[i] >= X) return run.d.t[i - 1] + run.dt * (X - xs[i - 1]) / Math.max(1e-6, xs[i] - xs[i - 1]);
  }
  return run.tMax;
}

// ------------------------------------------------------------------ scène
const vue = $('vue');
const rendu = new THREE.WebGLRenderer({ antialias: true });
rendu.setPixelRatio(Math.min(2, window.devicePixelRatio));
rendu.shadowMap.enabled = true;
rendu.shadowMap.type = THREE.PCFSoftShadowMap;
rendu.toneMapping = THREE.ACESFilmicToneMapping;
rendu.toneMappingExposure = 1.0;
vue.prepend(rendu.domElement);

const scene = new THREE.Scene();
scene.fog = new THREE.Fog('#c9dcef', 160, 1100);
scene.environment = new THREE.PMREMGenerator(rendu).fromScene(new RoomEnvironment(rendu), 0.04).texture;

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const camera = new THREE.PerspectiveCamera(50, 1, 0.05, 3000);
camera.up.set(0, 0, 1);
const orbite = new OrbitControls(camera, rendu.domElement);
orbite.enableDamping = true;
orbite.maxPolarAngle = Math.PI * 0.495;
orbite.enabled = false;

const ciel = new THREE.Mesh(new THREE.SphereGeometry(2000, 32, 16), new THREE.ShaderMaterial({
  side: THREE.BackSide, depthWrite: false, fog: false, toneMapped: false,
  uniforms: { haut: { value: new THREE.Color('#3f7fd0') }, bas: { value: new THREE.Color('#d4e5f4') } },
  vertexShader: 'varying vec3 vP; void main(){ vP = normalize(position); gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
  fragmentShader: 'uniform vec3 haut; uniform vec3 bas; varying vec3 vP; void main(){ float h = clamp(vP.z * 3.0, 0.0, 1.0); gl_FragColor = vec4(mix(bas, haut, pow(h, 0.55)), 1.0); \n#include <colorspace_fragment>\n }',
}));
scene.add(ciel);

scene.add(new THREE.HemisphereLight('#dbe8ff', '#4f5a3a', 0.9));
const soleil = new THREE.DirectionalLight('#fff4e0', 2.4);
soleil.castShadow = true;
soleil.shadow.mapSize.set(2048, 2048);
Object.assign(soleil.shadow.camera, { left: -14, right: 14, top: 14, bottom: -14, near: 1, far: 200 });
soleil.shadow.bias = -0.0004;
soleil.shadow.normalBias = 0.02;
scene.add(soleil, soleil.target);

function textureBruit(base, amplitude, { taille = 256, repet = 1, taches = 0 } = {}) {
  const cv = document.createElement('canvas');
  cv.width = cv.height = taille;
  const ctx = cv.getContext('2d');
  const img = ctx.createImageData(taille, taille);
  for (let p = 0; p < taille * taille; p++) {
    const k = (Math.random() - 0.5) * amplitude + (Math.random() < taches ? 40 : 0);
    img.data[4 * p] = clamp(base[0] + k, 0, 255);
    img.data[4 * p + 1] = clamp(base[1] + k, 0, 255);
    img.data[4 * p + 2] = clamp(base[2] + k * 0.9, 0, 255);
    img.data[4 * p + 3] = 255;
  }
  ctx.putImageData(img, 0, 0);
  const tex = new THREE.CanvasTexture(cv);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(repet, repet);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = rendu.capabilities.getMaxAnisotropy();
  return tex;
}

// Emprise de tous les essais : une aire d'essais en enrobé, de l'herbe autour
const tous = essais.flatMap(e => [[Math.min(...e.d.X), Math.min(...e.d.Y)], [Math.max(...e.d.X), Math.max(...e.d.Y)]]);
const emprise = {
  x0: Math.min(...tous.map(p => p[0])) - 60, x1: Math.max(...tous.map(p => p[0])) + 80,
  y0: Math.min(...tous.map(p => p[1])) - 30, y1: Math.max(...tous.map(p => p[1])) + 30,
};

const herbe = new THREE.Mesh(new THREE.PlaneGeometry(4000, 4000),
  new THREE.MeshStandardMaterial({ map: textureBruit([78, 112, 52], 46, { repet: 900 }), roughness: 1 }));
herbe.position.z = -0.03;
herbe.receiveShadow = true;
scene.add(herbe);

const largeurAire = emprise.x1 - emprise.x0, hauteurAire = emprise.y1 - emprise.y0;
const texEnrobe = textureBruit([72, 73, 76], 34, { taille: 512, taches: 0.004 });
texEnrobe.repeat.set(largeurAire / 6, hauteurAire / 6);
const aire = new THREE.Mesh(new THREE.PlaneGeometry(largeurAire, hauteurAire),
  new THREE.MeshStandardMaterial({ map: texEnrobe, roughness: 0.93, metalness: 0 }));
aire.position.set((emprise.x0 + emprise.x1) / 2, (emprise.y0 + emprise.y1) / 2, 0);
aire.receiveShadow = true;
scene.add(aire);

// Marquage : deux voies de 3 m (le changement de voie fait 3 m), bords pleins, axe en tirets
const matMarquage = new THREE.MeshStandardMaterial({ color: '#e9e9e4', roughness: 0.7,
  polygonOffset: true, polygonOffsetFactor: -2 });
const matJaune = matMarquage.clone();
matJaune.color.set('#e2b93b');
function bande(x0, x1, y, larg, mat) {
  const m = new THREE.Mesh(new THREE.PlaneGeometry(x1 - x0, larg), mat);
  m.position.set((x0 + x1) / 2, y, 0.004);
  m.receiveShadow = true;
  scene.add(m);
}
bande(emprise.x0 + 10, emprise.x1 - 10, -1.5, 0.15, matMarquage);
bande(emprise.x0 + 10, emprise.x1 - 10, 4.5, 0.15, matMarquage);
for (let x = emprise.x0 + 10; x < emprise.x1 - 13; x += 9) bande(x, x + 3, 1.5, 0.12, matJaune);

// Balises et arbres, pour la sensation de vitesse et la profondeur
{
  const balise = new THREE.CylinderGeometry(0.05, 0.05, 1.0, 8).rotateX(Math.PI / 2).translate(0, 0, 0.5);
  const xs = [];
  for (let x = emprise.x0 + 10; x < emprise.x1 - 10; x += 10) xs.push(x);
  const inst = new THREE.InstancedMesh(balise, new THREE.MeshStandardMaterial({ color: '#f2f2f2', roughness: 0.6 }), xs.length * 2);
  const m = new THREE.Matrix4();
  xs.forEach((x, k) => { inst.setMatrixAt(2 * k, m.makeTranslation(x, -3.2, 0)); inst.setMatrixAt(2 * k + 1, m.makeTranslation(x, 6.2, 0)); });
  inst.castShadow = true;
  scene.add(inst);

  const N = 140;
  const tronc = new THREE.InstancedMesh(new THREE.CylinderGeometry(0.25, 0.35, 3, 6).rotateX(Math.PI / 2).translate(0, 0, 1.5),
    new THREE.MeshStandardMaterial({ color: '#5b4636', roughness: 1 }), N);
  const feuillage = new THREE.InstancedMesh(new THREE.IcosahedronGeometry(2.6, 1),
    new THREE.MeshStandardMaterial({ color: '#3f6b33', roughness: 1, flatShading: true }), N);
  let k = 0, graine = 7;
  const alea = () => (graine = (graine * 16807) % 2147483647) / 2147483647;
  while (k < N) {
    const x = emprise.x0 - 120 + alea() * (largeurAire + 240), y = emprise.y0 - 120 + alea() * (hauteurAire + 240);
    if (x > emprise.x0 - 8 && x < emprise.x1 + 8 && y > emprise.y0 - 8 && y < emprise.y1 + 8) continue;
    const ech = 0.7 + alea() * 0.8;
    tronc.setMatrixAt(k, m.compose(new THREE.Vector3(x, y, 0), new THREE.Quaternion(), new THREE.Vector3(ech, ech, ech)));
    feuillage.setMatrixAt(k, m.compose(new THREE.Vector3(x, y, 3 * ech + 1.6 * ech), new THREE.Quaternion(), new THREE.Vector3(ech, ech, ech * 1.3)));
    k++;
  }
  scene.add(tronc, feuillage);
}

// ------------------------------------------------------------------ véhicules
const principal = new Vehicule(geoms, geo);
const fantome = new Vehicule(geoms, geo, { fantome: true });
scene.add(principal.racine, fantome.racine);

function poser(v, e) {
  v.poser({ X: e.X, Y: e.Y, psi: e.psi, phi_c: e.phic, tau: e.tau, braq: e.braq, spin: e.s / geo.R, volant: e.dv });
}

// ------------------------------------------------------------------ chemin, cônes, traces, efforts
const objetsEssai = new THREE.Group();
scene.add(objetsEssai);
let cones = [];

function geometrieCone() {
  const g = new THREE.Group();
  const orange = new THREE.MeshStandardMaterial({ color: '#ff5a1f', roughness: 0.55 });
  const blanc = new THREE.MeshStandardMaterial({ color: '#f4f4f4', roughness: 0.5 });
  // Cône de 500 mm (hauteur minimale de l'ISO 3888-2), cercle de base de rayon R_CONE
  const corps = new THREE.Mesh(new THREE.CylinderGeometry(0.025, R_CONE - 0.02, 0.48, 20).rotateX(Math.PI / 2), orange);
  corps.position.z = 0.26;
  const bandeau = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.092, 0.09, 20).rotateX(Math.PI / 2), blanc);
  bandeau.position.z = 0.25;
  const socle = new THREE.Mesh(new THREE.CylinderGeometry(R_CONE, R_CONE, 0.025, 24).rotateX(Math.PI / 2), orange);
  socle.position.z = 0.0125;
  for (const m of [corps, bandeau, socle]) { m.castShadow = true; g.add(m); }
  return g;
}
const MODELE_CONE = geometrieCone();

/**
 * Couloirs de l'ISO 3888-2:2011 (évitement d'obstacle, tableau 1), W = largeur du véhicule :
 *   section 1 (entrée)    12 m, b = 1,1·W + 0,25
 *   section 3 (évitement) 11 m, b = W + 1
 *   section 5 (sortie)    12 m, b = 1,3·W + 0,25, au moins 3 m
 * Les limites de piste sont tangentes aux cercles de base des cônes : les cônes sont dehors.
 * Seules les largeurs et les longueurs viennent de la norme. Les couloirs sont posés sur les parties
 * droites du chemin du Lot 2b (cycloïdes de 3 m à 0,5 g, plus longues que les sections 2 et 4 de
 * 13,5 et 12,5 m, et déport de 3 m au lieu d'environ 2,5 m).
 */
function placerCones(run) {
  const { X, Y } = run.chemin;
  const zones = [];
  let deb = null;
  for (let i = 1; i < X.length; i++) {
    const plat = Math.abs(Y[i] - Y[i - 1]) < 1e-4;
    if (plat && deb === null) deb = i - 1;
    if ((!plat || i === X.length - 1) && deb !== null) { zones.push({ x0: X[deb], x1: X[i - 1], y: Y[deb] }); deb = null; }
  }
  const out = [];
  zones.forEach((z, k) => {
    const entree = k === 0, sortie = k === zones.length - 1;
    const larg = entree ? 1.1 * LARGEUR + 0.25 : sortie ? Math.max(1.3 * LARGEUR + 0.25, 3.0) : LARGEUR + 1;
    let x0, x1;
    if (entree) [x0, x1] = [Math.max(z.x0, z.x1 - 12), z.x1];
    else if (sortie) [x0, x1] = [z.x0, z.x0 + 12];
    else {                                    // 11 m au milieu du palier (plus court à 30 km/h)
      const m = (z.x0 + z.x1) / 2, l = Math.min(11, z.x1 - z.x0);
      [x0, x1] = [m - l / 2, m + l / 2];
    }
    const n = Math.max(2, Math.round((x1 - x0) / 3) + 1);
    for (let j = 0; j < n; j++) {
      const x = x0 + (x1 - x0) * j / (n - 1);
      for (const s of [1, -1]) out.push({ x, y: z.y + s * (larg / 2 + R_CONE) });
    }
  });
  return out;
}

/** Premier contact de chaque cône (cercle de base) avec l'empreinte au sol de la caisse (2,6 × 0,87 m). */
function contactsCones(run, liste) {
  const d = run.d, r = R_CONE;
  for (const c of liste) {
    c.tTouche = null;
    for (let i = 0; i < run.n; i++) {
      const dx = c.x - d.X[i], dy = c.y - d.Y[i], cp = Math.cos(d.psi[i]), sp = Math.sin(d.psi[i]);
      const lx = cp * dx + sp * dy, ly = -sp * dx + cp * dy;
      if (Math.abs(lx) < DEMI_LONGUEUR + r && Math.abs(ly) < LARGEUR / 2 + r) {
        c.tTouche = d.t[i];
        c.cap = d.psi[i];
        c.cote = Math.sign(ly) || 1;
        break;
      }
    }
  }
}

function ligne(points, couleur, z = 0.012, opts = {}) {
  const g = new THREE.BufferGeometry().setFromPoints(points.map(([x, y]) => new THREE.Vector3(x, y, z)));
  const mat = opts.tirets ? new THREE.LineDashedMaterial({ color: couleur, dashSize: 0.6, gapSize: 0.4 })
    : new THREE.LineBasicMaterial({ color: couleur, transparent: true, opacity: opts.opacite ?? 1 });
  const l = new THREE.Line(g, mat);
  if (opts.tirets) l.computeLineDistances();
  return l;
}

let cheminObj = null, traceP = null, traceC = null;
const viseur = new THREE.Group();
{
  const boule = new THREE.Mesh(new THREE.SphereGeometry(0.12, 16, 12), new THREE.MeshBasicMaterial({ color: '#ffd400' }));
  boule.position.z = 0.12;
  viseur.add(boule);
  viseur.userData.ligne = ligne([[0, 0], [1, 0]], '#ffd400', 0, { tirets: true });
  scene.add(viseur, viseur.userData.ligne);
}

const fleches = [];
for (let k = 0; k < 4; k++) {
  const fz = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 1, '#3ad17a', 0.12, 0.08);
  const fy = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 1, '#e64fd2', 0.12, 0.08);
  fleches.push({ fz, fy });
  scene.add(fz, fy);
}

// ------------------------------------------------------------------ interface
const selEssai = $('essai'), selCmp = $('compare'), selSync = $('synchro');
for (const sc of Object.keys(GROUPES)) {
  const og = document.createElement('optgroup');
  og.label = GROUPES[sc];
  for (const e of essais.filter(e => e.scenario === sc)) {
    og.appendChild(new Option(`${e.v_kmh} km/h · ${e.loi} · ${e.verdict}`, e.id));
  }
  selEssai.appendChild(og);
}

let mode = 'poursuite';
for (const [m, nom] of CAMERAS) {
  const b = document.createElement('button');
  b.textContent = nom;
  b.dataset.mode = m;
  b.onclick = () => choisirCamera(m);
  $('cameras').appendChild(b);
}

const options = {};
for (const k of ['chemin', 'plan', 'trace', 'efforts', 'cones']) {
  options[k] = $(`opt-${k}`).checked;
  $(`opt-${k}`).onchange = ev => { options[k] = ev.target.checked; majVisibilite(); sale = true; };
}

const panneau = $('courbes');
const DEF_COURBES = [
  { titre: 'Position latérale [m]', y: d => d.Y, consigne: d => d.cheminY.length ? d.cheminY : null },
  { titre: 'Angle volant [°]', y: d => d.dv.map(v => v * DEG) },
  // Braquage réel des roues avant (pivot du M2), comparé à volant / i_s : ce que ferait une direction
  // mécanique. L'écart est ce que décide le steer-by-wire (contre-braquage du MPC en début de manœuvre).
  { titre: 'Braquage des roues avant [°]', y: d => d.braq.map(v => v * DEG), consigne: d => d.dv.map(v => v * DEG / I_S) },
  { titre: 'Vitesse de lacet [°/s]', y: d => d.r.map(v => v * DEG), consigne: d => d.r_ref.map(v => v * DEG) },
  { titre: 'Inclinaison [°]', y: d => d.phi.map(v => v * DEG), refs: [{ y: 35 }, { y: -35 }] },
  // L'accélération ressentie suit presque le couple (Tt = m.h.g.a_ressentie + Ixx.phi'') : elle reste
  // dans les instruments, et sa place va à la puissance, qui dimensionne le moteur d'inclinaison.
  { titre: 'Puissance des actionneurs d\'inclinaison [kW]', y: d => d.puiss, refs: [{ y: 0 }] },
  // Couple total des deux actionneurs (réparti au prorata des charges d'essieu). En quasi statique,
  // LTR = 2.Tt / (m.g.voie) : cette courbe remplace celle du LTR, qui reste dans les instruments.
  { titre: 'Couple d\'inclinaison, 2 essieux [N·m]', y: d => d.Tt,
    refs: [{ y: TT_MAX, couleur: '#c98a0b' }, { y: -TT_MAX, couleur: '#c98a0b' }] },
  { titre: 'Charge de roue mini [N]', y: d => d.fzmin, refs: [{ y: 0 }], ymin: 0 },
];
const courbes = DEF_COURBES.map(def => {
  const c = new Courbe(panneau, def.titre, { refs: def.refs ?? [], ymin: def.ymin ?? null });
  c.onSeek = t => { allerA(t); };
  return { def, c, cache: new Map() };
});

let run = null, cmp = null, t = 0, lecture = false, sale = true;

function serie(courbe, essai, couleur, consigne = false) {
  const cle = `${essai.id}|${consigne}`;
  if (!courbe.cache.has(cle)) {
    const f = consigne ? courbe.def.consigne : courbe.def.y;
    const y = f && f(essai.d);
    courbe.cache.set(cle, y ? { t: essai.d.t, y } : null);
  }
  const s = courbe.cache.get(cle);
  return s && { ...s, couleur, tirets: consigne, largeur: consigne ? 1.2 : 1.6 };
}

function choisirEssai(id) {
  run = parId[id];
  selEssai.value = id;
  // Comparaison : mêmes scénario et vitesse, autre loi
  const ancienne = cmp?.loi;
  selCmp.innerHTML = '';
  selCmp.appendChild(new Option('— aucun —', ''));
  for (const e of essais.filter(e => e.scenario === run.scenario && e.v_kmh === run.v_kmh && e.id !== run.id)) {
    selCmp.appendChild(new Option(`${e.loi} · ${e.verdict}`, e.id));
  }
  const memeLoi = essais.find(e => e.scenario === run.scenario && e.v_kmh === run.v_kmh && e.loi === ancienne && e.id !== run.id);
  choisirCompare(memeLoi ? memeLoi.id : '');
  construireObjetsEssai();
  t = Math.min(t, run.tMax);
  if (lecture === false && t >= run.tMax) t = 0;
  cadrerEnsemble();
  sale = true;
}

function choisirCompare(id) {
  cmp = id ? parId[id] : null;
  selCmp.value = id;
  fantome.racine.visible = !!cmp;
  if (traceC) { objetsEssai.remove(traceC); traceC = null; }
  if (cmp) {
    traceC = ligne(cmp.d.X.map((x, i) => [x, cmp.d.Y[i]]), COUL.compare, 0.016);
    objetsEssai.add(traceC);
  }
  majLegende();
  majVisibilite();
  sale = true;
}

function construireObjetsEssai() {
  objetsEssai.clear();
  traceC = null;
  cones = [];
  cheminObj = null;
  if (run.chemin) {
    cheminObj = ligne(run.chemin.X.map((x, i) => [x, run.chemin.Y[i]]), '#ff8a1f', 0.01, { opacite: 0.9 });
    objetsEssai.add(cheminObj);
    cones = placerCones(run).map(c => ({ ...c, obj: MODELE_CONE.clone() }));
    contactsCones(run, cones);
    for (const c of cones) { c.obj.position.set(c.x, c.y, 0); objetsEssai.add(c.obj); }
  }
  traceP = ligne(run.d.X.map((x, i) => [x, run.d.Y[i]]), COUL.principal, 0.018);
  objetsEssai.add(traceP);
  if (cmp) choisirCompare(cmp.id);
  majVisibilite();
}

function majVisibilite() {
  if (cheminObj) cheminObj.visible = options.chemin;
  if (traceP) traceP.visible = options.trace;
  if (traceC) traceC.visible = options.trace;
  for (const c of cones) c.obj.visible = options.cones;
  viseur.visible = viseur.userData.ligne.visible = options.plan && !!run?.chemin;
  for (const f of fleches) f.fz.visible = f.fy.visible = options.efforts;
}

function majLegende() {
  $('legende').innerHTML = `<span><i style="background:${COUL.principal}"></i>${run.loi}</span>`
    + (cmp ? `<span><i style="background:${COUL.compare}"></i>${cmp.loi}</span>` : '')
    + `<span><i style="background:repeating-linear-gradient(90deg,${COUL.consigne} 0 5px,transparent 5px 8px)"></i>consigne (chemin, r<sub>ref</sub>, volant / ${I_S})</span>`;
}

function badge() {
  const b = $('badge');
  const touches = cones.filter(c => c.tTouche !== null).length;
  b.textContent = `${run.loi} · ${SCEN[run.scenario]} ${run.v_kmh} km/h · ${run.verdict}`;
  b.className = 'surcouche ' + (run.verdict === 'chavire' ? 'ko' : run.verdict === 'roue levée' ? 'warn' : '');
  const m = e => `LTR max ${fr(e.metriques.ltr)} · inclinaison max ${Math.round(e.metriques.phi)}° · tête max ${fr(e.metriques.a_tete)} g`
    + (e.metriques.e_y !== undefined ? ` · écart au chemin ${fr(e.metriques.e_y)} m` : '');
  $('info').innerHTML = m(run) + (run.chemin ? ` · cônes touchés ${touches}` : '')
    + (run.coupe ? `<br>Couché à t = ${fr(run.coupe)} s : essai arrêté (le M2 n'a pas de contact caisse / sol)` : '')
    + (cmp ? `<br><span class="cmp">${cmp.loi} : ${m(cmp)}</span>` : '');
}

selEssai.onchange = () => choisirEssai(selEssai.value);
selCmp.onchange = () => { choisirCompare(selCmp.value); badge(); };
selSync.onchange = () => { sale = true; };

const btn = $('lecture'), curseur = $('curseur');
function basculer(etat = !lecture) {
  lecture = etat;
  if (lecture && t >= run.tMax - 1e-6) t = 0;
  btn.textContent = lecture ? '❚❚' : '▶';
}
btn.onclick = () => basculer();
curseur.oninput = () => allerA(curseur.value / 1000 * run.tMax);
function allerA(tt) { t = clamp(tt, 0, run.tMax); sale = true; }
window.addEventListener('keydown', ev => {
  if (ev.target.tagName === 'SELECT') return;
  if (ev.code === 'Space') { ev.preventDefault(); basculer(); }
  if (ev.code === 'ArrowRight') allerA(t + run.dt);
  if (ev.code === 'ArrowLeft') allerA(t - run.dt);
  if (ev.code === 'Home') allerA(0);
  const k = Number(ev.key);
  if (k >= 1 && k <= CAMERAS.length) choisirCamera(CAMERAS[k - 1][0]);
});

// ------------------------------------------------------------------ caméras
const camLisse = { pos: new THREE.Vector3(), cible: new THREE.Vector3(), cap: 0, init: false };
let ensemble = null;

function cadrerEnsemble() {
  const xs = run.d.X, ys = run.d.Y;
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  const span = Math.max(x1 - x0, (y1 - y0) * 1.6, 30);
  ensemble = { cible: new THREE.Vector3((x0 + x1) / 2, (y0 + y1) / 2, 0),
    pos: new THREE.Vector3((x0 + x1) / 2 - span * 0.12, y0 - span * 0.62, span * 0.38) };
}

function choisirCamera(m) {
  mode = m;
  for (const b of $('cameras').children) b.classList.toggle('actif', b.dataset.mode === m);
  orbite.enabled = m === 'orbite';
  camera.up.set(0, 0, 1);
  camLisse.init = false;
  if (m === 'orbite') {
    const e = echantillon(run, t);
    orbite.target.set(e.X, e.Y, 0.7);
    camera.position.set(e.X - 5, e.Y - 6, 3);
    orbite.update();
  }
  sale = true;
}

function majCamera(e, dtReel) {
  const voiture = new THREE.Vector3(e.X, e.Y, 0);
  let pos, cible, lissage = 0;
  const auCap = (av, lat, h, cap = e.psi) =>
    new THREE.Vector3(e.X + av * Math.cos(cap) - lat * Math.sin(cap), e.Y + av * Math.sin(cap) + lat * Math.cos(cap), h);
  camLisse.cap = camLisse.init ? camLisse.cap + (e.psi - camLisse.cap) * (1 - Math.exp(-dtReel * 4)) : e.psi;
  switch (mode) {
    case 'poursuite':
      pos = auCap(-7.0, 0, 2.5, camLisse.cap); cible = auCap(2, 0, 0.7, camLisse.cap); lissage = 10; break;
    case 'dessus':
      pos = auCap(-0.6, 0, 26); cible = voiture; lissage = 12; break;
    case 'face':
      pos = auCap(5.2, -0.9, 1.05, camLisse.cap); cible = auCap(0, 0, 0.65); lissage = 10; break;
    case 'bord': {
      const station = Math.ceil((e.X + 12) / 40) * 40;
      pos = new THREE.Vector3(station, -9, 1.5); cible = new THREE.Vector3(e.X, e.Y, 0.7); break;
    }
    case 'ensemble':
      pos = ensemble.pos; cible = new THREE.Vector3().lerpVectors(ensemble.cible, voiture, 0.35); lissage = 3; break;
    case 'cockpit': {
      camera.position.copy(principal.versMonde(-0.32, 0, 1.17));
      camera.up.copy(principal.versMonde(-0.32, 0, 2.17).sub(camera.position));
      camera.lookAt(principal.versMonde(8, 0, 0.6));
      camLisse.init = false;
      return;
    }
    case 'orbite': {
      if (camLisse.init) {
        const delta = voiture.clone().sub(camLisse.cible);
        delta.z = 0;
        camera.position.add(delta);
        orbite.target.add(delta);
      }
      camLisse.cible.copy(voiture);
      camLisse.init = true;
      orbite.update();
      return;
    }
  }
  if (!camLisse.init || !lissage || pos.distanceTo(camLisse.pos) > 25) {
    camLisse.pos.copy(pos); camLisse.cible.copy(cible);
  } else {
    const a = 1 - Math.exp(-dtReel * lissage);
    camLisse.pos.lerp(pos, a); camLisse.cible.lerp(cible, a);
  }
  camLisse.init = true;
  camera.position.copy(camLisse.pos);
  camera.lookAt(camLisse.cible);
}

// ------------------------------------------------------------------ mise à jour d'une image
function majTraces(trace, essai, tt) {
  if (trace) trace.geometry.setDrawRange(0, Math.max(2, Math.floor(clamp(tt / essai.dt, 0, essai.n - 1)) + 1));
}

function majEfforts(v, e) {
  if (!options.efforts) return;
  const contacts = v.contacts();
  const cles = ['AVG', 'AVD', 'ARG', 'ARD'];
  contacts.forEach((c, k) => {
    const cle = cles[k];
    const fz = e[`Fz_${cle}`], fy = e[`Fy_${cle}`];
    const f = fleches[k];
    f.fz.position.copy(c.p);
    f.fz.setLength(Math.max(0.02, fz / 2000), 0.1, 0.07);
    f.fz.setColor(fz < 0.15 * geo.Fz_statique ? '#ff4040' : '#3ad17a');
    const cap = e.psi + (k < 2 ? e.braq : 0);
    f.fy.position.copy(c.p).setZ(0.03);
    f.fy.setDirection(new THREE.Vector3(-Math.sin(cap) * Math.sign(fy || 1), Math.cos(cap) * Math.sign(fy || 1), 0));
    f.fy.setLength(Math.max(0.02, Math.abs(fy) / 1500), 0.1, 0.07);
  });
}

function majHUD(e) {
  $('volant').setAttribute('transform', `rotate(${-e.dv * DEG})`);
  $('v-volant').textContent = `${Math.round(e.dv * DEG)}°`;
  $('incli').setAttribute('transform', `rotate(${-e.phi * DEG} 0 40)`);
  $('v-incli').textContent = `${fr(e.phi * DEG, 1)}°`;
  for (const cle of ['AVG', 'AVD', 'ARG', 'ARD']) {
    const fz = e[`Fz_${cle}`], el = $(`fz-${cle}`);
    el.style.height = `${clamp(fz / (2 * geo.Fz_statique), 0, 1) * 100}%`;
    el.style.background = fz < 0.15 * geo.Fz_statique ? 'var(--ko)' : fz < 0.4 * geo.Fz_statique ? 'var(--warn)' : 'var(--ok)';
  }
  const touches = cones.filter(c => c.tTouche !== null && c.tTouche <= e.t).length;
  const lignes = [
    ['vitesse', `${fr(e.vit * 3.6, 1)} km/h`],
    ['accél. tête', `${fr(e.a_tete)} g`],
    ['lacet', `${fr(e.r * DEG, 1)} °/s`],
    ['LTR', fr(e.ltr)],
    ['charge mini', `${Math.round(e.fzmin)} N`],
  ];
  if (run.chemin) lignes.push(['cônes touchés', String(touches)]);
  $('valeurs').innerHTML = lignes.map(([a, b]) => `<span>${a}</span><span>${b}</span>`).join('');
}

function majCones(tt) {
  for (const c of cones) {
    const o = c.obj;
    if (c.tTouche === null || tt < c.tTouche) { o.position.set(c.x, c.y, 0); o.rotation.set(0, 0, 0); continue; }
    const k = clamp((tt - c.tTouche) / 0.25, 0, 1);
    // renversé vers l'avant de la voiture et projeté de côté
    o.position.set(c.x + Math.cos(c.cap) * 0.6 * k - Math.sin(c.cap) * 0.15 * c.cote * k,
      c.y + Math.sin(c.cap) * 0.6 * k + Math.cos(c.cap) * 0.15 * c.cote * k, 0.1 * k);
    o.rotation.set(0, 0, 0);
    o.rotateOnWorldAxis(new THREE.Vector3(-Math.sin(c.cap), Math.cos(c.cap), 0), k * 1.45);
  }
}

function majCourbes() {
  const tMax = Math.ceil(Math.max(run.tMax, cmp ? cmp.tMax : 0));
  for (const k of courbes) {
    const series = [];
    if (k.def.consigne) series.push(serie(k, run, COUL.consigne, true));
    if (cmp) series.push(serie(k, cmp, COUL.compare));
    series.push(serie(k, run, COUL.principal));
    k.c.dessiner(series.filter(Boolean), t, tMax);
  }
}

let precedent = performance.now();
function image(maintenant) {
  const dtReel = Math.min(0.1, (maintenant - precedent) / 1000);
  precedent = maintenant;
  if (lecture) {
    t += dtReel * Number($('vitesse').value);
    if (t >= run.tMax) { t = run.tMax; basculer(false); }
    sale = true;
  }
  const e = echantillon(run, t);
  poser(principal, e);
  let tCmp = t;
  if (cmp) {
    tCmp = selSync.value === 'X' ? tPourX(cmp, e.X) : t;
    poser(fantome, echantillon(cmp, Math.min(tCmp, cmp.tMax)));
    majTraces(traceC, cmp, tCmp);
  }
  majTraces(traceP, run, t);
  majCones(t);
  majEfforts(principal, e);
  if (options.plan && run.chemin) {
    const xv = e.X + run.v_kmh / 3.6 * T_ANT;
    const yv = interp(run.chemin.X, run.chemin.Y, xv);
    viseur.position.set(xv, yv, 0);
    const tete = principal.versMonde(-0.32, 0, 1.17);
    viseur.userData.ligne.geometry.setFromPoints([tete, new THREE.Vector3(xv, yv, 0.12)]);
    viseur.userData.ligne.computeLineDistances();
  }
  soleil.position.set(e.X - 25, e.Y - 35, 55);
  soleil.target.position.set(e.X, e.Y, 0);
  ciel.position.copy(camera.position);
  majCamera(e, dtReel);
  if (sale) {
    majHUD(e);
    majCourbes();
    curseur.value = String(Math.round(t / run.tMax * 1000));
    $('temps').textContent = `t = ${fr(t)} s · X = ${fr(e.X, 1)} m`;
    sale = false;
  }
  rendu.render(scene, camera);
  requestAnimationFrame(image);
}

function redimensionner() {
  const w = vue.clientWidth, h = vue.clientHeight;
  rendu.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  sale = true;
}
new ResizeObserver(redimensionner).observe(vue);

// ------------------------------------------------------------------ démarrage
choisirEssai(essais.find(e => e.id === 'dlc-50-MPC volant extrapolé')?.id ?? essais[0].id);
badge();
selEssai.addEventListener('change', badge);
choisirCamera('poursuite');
redimensionner();
$('chargement').remove();
requestAnimationFrame(image);
