// Petites courbes temporelles sur canvas (essai principal, essai comparé, lignes de référence, curseur).

export class Courbe {
  constructor(parent, titre, { refs = [], ymin = null, ymax = null } = {}) {
    this.titre = titre;
    this.refs = refs;           // [{ y, label }]
    this.yminFixe = ymin;
    this.ymaxFixe = ymax;
    const bloc = document.createElement('div');
    bloc.className = 'courbe';
    bloc.innerHTML = `<div class="courbe-titre">${titre}</div>`;
    this.canvas = document.createElement('canvas');
    bloc.appendChild(this.canvas);
    parent.appendChild(bloc);
    this.ctx = this.canvas.getContext('2d');
    this.onSeek = null;
    this.canvas.addEventListener('pointerdown', ev => this._seek(ev));
    this.canvas.addEventListener('pointermove', ev => ev.buttons && this._seek(ev));
  }

  _seek(ev) {
    if (!this.onSeek || !this._x2t) return;
    const r = this.canvas.getBoundingClientRect();
    this.onSeek(this._x2t(ev.clientX - r.left));
  }

  /** series : [{ t, y, couleur, tirets, largeur }] ; tCurseur : temps courant ; tMax : fin de l'axe */
  dessiner(series, tCurseur, tMax) {
    const dpr = window.devicePixelRatio || 1;
    const W = this.canvas.clientWidth, H = this.canvas.clientHeight;
    if (this.canvas.width !== Math.round(W * dpr) || this.canvas.height !== Math.round(H * dpr)) {
      this.canvas.width = Math.round(W * dpr);
      this.canvas.height = Math.round(H * dpr);
    }
    const c = this.ctx;
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.clearRect(0, 0, W, H);
    const st = getComputedStyle(document.documentElement);
    const coulAxe = st.getPropertyValue('--axe').trim(), coulGrille = st.getPropertyValue('--grille').trim();

    // Échelle verticale
    let lo = Infinity, hi = -Infinity;
    for (const s of series) for (const v of s.y) if (Number.isFinite(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
    for (const r of this.refs) if (r.dansEchelle !== false) { lo = Math.min(lo, r.y); hi = Math.max(hi, r.y); }
    if (this.yminFixe !== null) lo = Math.max(this.yminFixe, Math.min(lo, 0));
    if (this.ymaxFixe !== null) hi = Math.min(this.ymaxFixe, hi);
    if (!(hi > lo)) { lo -= 1; hi += 1; }
    const pas = pasGraduation((hi - lo) / 3);
    lo = Math.floor(lo / pas) * pas;
    hi = Math.ceil(hi / pas) * pas;

    const g = 46, d = 10, h = 8, b = 19;
    const X = t => g + (W - g - d) * t / tMax;
    const Y = v => h + (H - h - b) * (1 - (v - lo) / (hi - lo));
    this._x2t = x => Math.min(tMax, Math.max(0, (x - g) / (W - g - d) * tMax));

    c.font = '12px system-ui, sans-serif';
    c.lineWidth = 1;
    c.strokeStyle = coulGrille;
    c.fillStyle = coulAxe;
    c.textAlign = 'right';
    c.textBaseline = 'middle';
    for (let v = lo; v <= hi + 1e-9; v += pas) {
      c.beginPath(); c.moveTo(g, Y(v)); c.lineTo(W - d, Y(v)); c.stroke();
      c.fillText(formater(v, pas), g - 4, Y(v));
    }
    c.textAlign = 'center';
    c.textBaseline = 'top';
    const pasT = tMax > 6 ? 2 : 1;
    for (let t = 0; t <= tMax + 1e-9; t += pasT) {
      c.beginPath(); c.moveTo(X(t), h); c.lineTo(X(t), H - b); c.stroke();
      c.fillText(String(t), X(t), H - b + 3);
    }

    for (const r of this.refs) {
      if (r.y < lo || r.y > hi) continue;
      c.save();
      c.strokeStyle = r.couleur ?? '#e5484d';
      c.setLineDash([4, 3]);
      c.beginPath(); c.moveTo(g, Y(r.y)); c.lineTo(W - d, Y(r.y)); c.stroke();
      c.restore();
    }

    c.save();
    c.beginPath(); c.rect(g, 0, W - g - d, H - b); c.clip();
    for (const s of series) {
      c.strokeStyle = s.couleur;
      c.lineWidth = s.largeur ?? 1.6;
      c.setLineDash(s.tirets ? [5, 4] : []);
      c.beginPath();
      let debut = true;
      for (let i = 0; i < s.t.length; i++) {
        const v = s.y[i];
        if (!Number.isFinite(v)) { debut = true; continue; }
        const x = X(s.t[i]), y = Y(Math.min(hi, Math.max(lo, v)));
        debut ? c.moveTo(x, y) : c.lineTo(x, y);
        debut = false;
      }
      c.stroke();
    }
    c.restore();

    c.strokeStyle = st.getPropertyValue('--curseur').trim();
    c.lineWidth = 1;
    c.setLineDash([]);
    c.beginPath(); c.moveTo(X(tCurseur), h); c.lineTo(X(tCurseur), H - b); c.stroke();
  }
}

function pasGraduation(brut) {
  const e = Math.pow(10, Math.floor(Math.log10(brut)));
  const f = brut / e;
  return (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10) * e;
}

function formater(v, pas) {
  const n = pas >= 1 ? 0 : Math.min(3, Math.ceil(-Math.log10(pas)));
  return (Math.abs(v) < 1e-9 ? 0 : v).toFixed(n);
}
