// Bonsai plate stand geometry: a port of tree_stand.scad to manifold-3d,
// plus a kit (base, trunk halves, branch halves, plates) and print-bed layout.
// All sizes in mm. Coordinates: x right, y back, z up (same as the .scad).
//
// Kit idea: the trunk centre line lies in one vertical plane (the lean plane), and each branch
// centre line lies in its own vertical plane. Every shape is a sphere/cylinder/revolve centred
// on that plane, so cutting along it gives halves that lie flat on the bed with no overhang.
// Halves are held by separate snap pins (square, split, barbed) that print lying flat. A branch snaps
// into the trunk with a split diamond tenon (a square standing on its corner) whose side corners carry
// barbs; the base has the same snap pointing up. No glue needed; everything prints without overhang.
export const DEFAULTS = {
  heights: [38.1, 76.2, 152.4, 165.1], // rim top of each plate, from the table
  rotate: 5,          // turns every branch around the trunk
  twist: -100,        // angle between neighbouring branches (bottom to top)
  reach: 0,           // extra distance of every plate from the trunk
  item_height: 76.2,  // free height wanted above a plate
  plate_d: 76.2, plate_t: 5, rim_h: 2.5, rim_w: 3, plate_gap: 4, auto_turn: true,
  pattern: 'plain', // relief band on the side of the plates
  bark: 'smooth',    // tree surface
  base_d: 127, base_h: 14,
  trunk_d: 32, trunk_top: 20, lean: 22, lean_dir: 20, bulge: 12, flare: 1,
  branch_d: 14, branch_taper: 1.5, under: [0, 0, 0, 0], under_d: [0, 0, 0, 0], under_a: [0, 0, 0, 0], branch_rise: 30, branch_dip: 6, pad_d: 24, pad_h: 5,
  pegs: true, peg_d: 8, peg_h: 3, peg_clear: 0.2,
  mode: 'kit',        // kit = halves + plug-in branches, one = one tree + plates
  fit: 0.15,          // clearance per side in kit joints
};

const dirv = a => [Math.cos(a * Math.PI / 180), Math.sin(a * Math.PI / 180)];
const bez3 = (p, t) => p[0].map((_, k) =>
  (1 - t) ** 3 * p[0][k] + 3 * (1 - t) ** 2 * t * p[1][k] + 3 * (1 - t) * t * t * p[2][k] + t ** 3 * p[3][k]);
const norm2 = v => Math.hypot(v[0], v[1]);
const clamp = (v, a, b) => Math.min(Math.max(v, a), b);
const sstep = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };

// 3x4 row-major affine matrices
export const I = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0];
export const T = (x, y, z) => [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z];
export const Rz = a => { const c = Math.cos(a), s = Math.sin(a); return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0]; };
export function mul(A, B) {
  const r = [];
  for (let i = 0; i < 3; i++) for (let j = 0; j < 4; j++)
    r.push(A[i * 4] * B[j] + A[i * 4 + 1] * B[4 + j] + A[i * 4 + 2] * B[8 + j] + (j === 3 ? A[i * 4 + 3] : 0));
  return r;
}
const colMajor = M => [M[0], M[4], M[8], 0, M[1], M[5], M[9], 0, M[2], M[6], M[10], 0, M[3], M[7], M[11], 1];
// frame of a vertical plane through point O with in-plane horizontal direction d=[dx,dy]:
// local (along, up, side) -> world, and the two "lay half flat" print transforms
const frame = (d, O) => [d[0], 0, d[1], O[0], d[1], 0, -d[0], O[1], 0, 1, 0, O[2]];
function halfPrn(d, O, side) {   // side +1: keeps (p-O)·n >= 0 with n=[d1,-d0]; print z = distance from the plane
  const [a, b] = d, n = [b, -a], s = side;
  // rows: x = s·d·(p-O), y = z - Oz, z = s·n·(p-O)   (det = +1 for both sides)
  return [s * a, s * b, 0, -s * (a * O[0] + b * O[1]), 0, 0, 1, -O[2], s * n[0], s * n[1], 0, -s * (n[0] * O[0] + n[1] * O[1])];
}

// Everything that does not need manifold: trunk curve, plate centres, branch curves, joints, report.
export function layout(P) {
  const n = P.heights.length, kit = P.mode === 'kit', plate_th = P.plate_t + P.rim_h;
  // a plate can not sit lower than the base plus a short trunk
  const minH = Math.max(P.base_h + 6, P.trunk_d / 2 + 4) + plate_th + P.pad_h, Hs = P.heights.map(h => Math.max(h, minH)), H = i => Hs[i], zb = i => H(i) - plate_th;
  const notes = [];
  if (P.heights.some(h => h < minH)) notes.push({ warn: true, text: `Plates can not sit lower than ${(minH / 25.4).toFixed(2)} in (${Math.round(minH)} mm) with this base and rim — lower ones are raised.` });
  const up = [...Array(n).keys()].sort((a, b) => H(a) - H(b));   // lowest first
  const top = up[n - 1];
  const ang = {};
  up.slice(0, -1).forEach((i, k) => ang[i] = P.rotate + k * P.twist);

  const zt = zb(top) - P.pad_h, tip = dirv(P.lean_dir).map(v => v * P.lean), z0 = P.trunk_d / 2;
  const TQ = [[0, 0, z0], [0, 0, z0 + (zt - z0) * 0.33], [tip[0], tip[1], z0 + (zt - z0) * 0.62], [tip[0], tip[1], zt]];
  const ld = dirv(P.lean_dir);
  const trunk_pt = t => { const b = bez3(TQ, t), s = -P.bulge * Math.sin(Math.PI * t) ** 2; return [b[0] + s * ld[0], b[1] + s * ld[1], b[2]]; };
  const trunk_r = t => P.trunk_d / 2 + (P.trunk_top - P.trunk_d) / 2 * Math.max(t, 0) ** 0.7;
  const tz = z => { z = Math.min(Math.max(z, 0), zt); let lo = 0, hi = 1;
    for (let k = 0; k < 22; k++) { const m = (lo + hi) / 2; if (trunk_pt(m)[2] < z) lo = m; else hi = m; } return (lo + hi) / 2; };
  const f_rb = P.trunk_d / 2, f_h = Math.min(f_rb * 2.4 * P.flare, 0.45 * (zt - P.base_h)), f_w = f_rb * (1.7 * P.flare + 0.35), f_z0 = P.base_h;
  const flare_r = z => (P.flare <= 0 || z >= f_z0 + f_h) ? 0 : f_rb * 0.6 + f_w * (1 - Math.max(z - f_z0, 0) / f_h) ** 3;

  const too_close = (i, j) => Math.abs(H(i) - H(j)) - plate_th < P.item_height;
  const push1 = (s0, T, u, c, D) => {
    const w = [c[0] - T[0], c[1] - T[1]], b = u[0] * w[0] + u[1] * w[1], disc = b * b - (w[0] ** 2 + w[1] ** 2 - D * D);
    if (disc <= 0) return s0; const lo = b - Math.sqrt(disc), hi = b + Math.sqrt(disc);
    return (s0 <= lo || s0 >= hi) ? s0 : hi;
  };
  const reach_at = (i, acc, a) => {
    const t = tz(zb(i) + plate_th / 2), p = trunk_pt(t), T = [p[0], p[1]], u = dirv(a);
    let s = P.plate_d / 2 + Math.max(trunk_r(t), flare_r(zb(i))) + P.plate_gap + P.reach;
    for (let pass = 0; pass < 3; pass++)
      for (const [j, c] of acc) if (too_close(i, j)) s = push1(s, T, u, c, P.plate_d + P.plate_gap);
    return [s, T, u];
  };
  const turns = P.auto_turn ? [...Array(19).keys()].map(k => (k % 2 ? -1 : 1) * 5 * Math.ceil(k / 2)) : [0];
  const placed = new Map([[top, tip]]);
  const underOf = i => { const j = (P.under || [])[i] - 1; return Number.isInteger(j) && j >= 0 && j < n && j !== i && H(j) > H(i) ? j : -1; };
  for (const i of [...up].reverse().slice(1)) {   // highest branch first, like the .scad
    const acc = [...placed];
    if (underOf(i) >= 0 && placed.has(underOf(i))) {
      const c0 = placed.get(underOf(i)), sd = dirv((P.under_a || [])[i] || 0), so = (P.under_d || [])[i] || 0;   // optional shift away from the exact spot
      placed.set(i, [c0[0] + sd[0] * so, c0[1] + sd[1] * so]); continue; }   // user put this plate right under a higher one
    let best = null;
    for (const d of turns) {
      const [s, T, u] = reach_at(i, acc, ang[i] + d), c = [T[0] + s * u[0], T[1] + s * u[1]];
      const cost = s + 0.5 * norm2(c) + 0.4 * Math.abs(d);
      if (!best || cost < best[0]) best = [cost, c];
    }
    placed.set(i, best[1]);
  }
  const C = i => placed.get(i);

  // branch curves (+ kit joint where the branch leaves the trunk)
  const zmin = P.base_h + P.branch_d / 2 + 2;
  const br = {};
  for (let i = 0; i < n; i++) if (i !== top) {
    const c = C(i), E = [c[0], c[1], zb(i) - P.pad_h];
    const t0 = tz(Math.max(E[2] - P.branch_rise, zmin)), P0 = trunk_pt(t0);
    const d = [E[0] - P0[0], E[1] - P0[1]], len = norm2(d), u = len > 0 ? [d[0] / len, d[1] / len] : [1, 0];
    const P1 = [P0[0] + u[0] * len * 0.55, P0[1] + u[1] * len * 0.55, Math.max(P0[2] - P.branch_dip, zmin)];
    const P2 = [E[0], E[1], Math.max(E[2] - Math.max((E[2] - P0[2]) * 0.6, 4), Math.min(zmin, E[2]))];
    // kit: a branch stays under 2/3 of the trunk so its end, which hugs the trunk, has no overhang
    const re = kit ? Math.min(P.branch_d / 2, 0.65 * trunk_r(t0)) : P.branch_d / 2;
    const rs = kit ? Math.max(0.65 * trunk_r(t0), re) : Math.max(trunk_r(t0) * 0.8, re);
    if (re < P.branch_d / 2 - 0.5 && !notes.some(n => n.thin)) notes.push({ warn: false, thin: true, text: 'Branches are kept to about 2/3 of the trunk thickness so the halves print cleanly.' });
    if (E[2] - re < P.base_h + 2) notes.push({ warn: true, text: `Plate ${i + 1} sits so low that its branch is flattened on the base — raise it a little.` });
    // the thick root may not rise into its own plate (low plates): cap the radius under the plate, blend out near the pad
    const Q = [P0, P1, P2, E], zcap = zb(i) - 1.5;
    const b = { E, P0, u, Q, rs, re, r: v => { const raw = re + (rs - re) * (1 - v) ** P.branch_taper, w = sstep(0.6, 0.85, v), lim = Math.max(re, zcap - bez3(Q, v)[2]);
      return (1 - w) * Math.min(raw, lim) + w * raw; } };
    // first point of the branch centre line that is clear of trunk and root flare
    let X = E, Rx = trunk_r(t0), tx = 1;
    for (let s = 0; s <= 200; s++) {
      const p = bez3(b.Q, s / 200), tp = trunk_pt(tz(p[2])), R = Math.max(trunk_r(tz(p[2])), flare_r(p[2]));
      if (norm2([p[0] - tp[0], p[1] - tp[1]]) > R + 0.5) { X = p; Rx = R; tx = s / 200; break; }
    }
    b.X = X; b.tx = tx; b.Rx = Rx; b.D = Math.min(clamp(1.25 * Rx, 8, 22), 2 * Rx - 4);   // long enough for a springy snap
    b.s = clamp(1.25 * (b.r(tx) - 1.5), 6, 12);       // tenon side; its corners point up, down and sideways
    // the socket must stay inside the trunk: not too long, not so far off the middle that it breaks out the side
    { const ax = trunk_pt(tz(X[2])), w = [X[0] - ax[0], X[1] - ax[1]], bb = w[0] * u[0] + w[1] * u[1], off = Math.abs(w[0] * u[1] - w[1] * u[0]);
      const h = Math.min(b.s / Math.SQRT2, Rx - off - 2.2); if (h < b.s / Math.SQRT2) b.s = Math.max(h, 3) * Math.SQRT2;
      const dExit = bb + Math.sqrt(Math.max(bb * bb - (w[0] ** 2 + w[1] ** 2 - Rx * Rx), 0));
      b.D = Math.max(5, Math.min(b.D, dExit - b.s / Math.SQRT2 - 2.5)); }
    br[i] = b;
  }
  if (kit) {
    const ids = Object.keys(br).map(Number), half = b => b.s / Math.SQRT2 + P.fit + 1.5;
    const segd = (a, b) => { let m = 1e9; for (let s = 0; s <= 12; s++) for (let q = 0; q <= 12; q++) {
      const pa = [a.X[0] - a.u[0] * a.D * s / 12, a.X[1] - a.u[1] * a.D * s / 12], pb = [b.X[0] - b.u[0] * b.D * q / 12, b.X[1] - b.u[1] * b.D * q / 12];
      m = Math.min(m, norm2([pa[0] - pb[0], pa[1] - pb[1]])); } return m; };
    for (const i of ids) for (const j of ids) if (i < j) {
      const a = br[i], b = br[j];
      if (Math.abs(a.X[2] - b.X[2]) > half(a) + half(b)) continue;
      // first make the tenons slimmer, then shorter
      while (segd(a, b) < half(a) + half(b) && (a.s > 6 || b.s > 6)) { if (a.s >= b.s) a.s -= 0.5; else b.s -= 0.5; }
      while (segd(a, b) < half(a) + half(b) && (a.D > 5 || b.D > 5)) { if (a.D >= b.D) a.D--; else b.D--; }
      if (segd(a, b) < half(a) + half(b)) notes.push({ warn: true, text: `Branches ${i + 1} and ${j + 1} meet inside the trunk — move them apart (turn or height).` });
    }
    for (const i of ids) for (const j of ids) if (i < j) {   // branches that rub against each other outside the trunk
      const a = br[i], b = br[j]; let m = 1e9;
      for (let s = 0; s <= 20; s++) for (let q = 0; q <= 20; q++) { const va = a.tx + (1 - a.tx) * s / 20, vb = b.tx + (1 - b.tx) * q / 20, pa = bez3(a.Q, va), pb = bez3(b.Q, vb);
        m = Math.min(m, Math.hypot(pa[0] - pb[0], pa[1] - pb[1], pa[2] - pb[2]) - a.r(va) - b.r(vb)); }
      if (m < 0.5) notes.push({ warn: true, text: `Branches ${i + 1} and ${j + 1} touch each other — turn them apart or change a height.` });
    }
    // long, sharp tip (faces 25° off the axis): prints inside the trunk at any branch direction
    for (const i of ids) br[i].tip = Math.min(2.1 * br[i].s / Math.SQRT2, br[i].D * 0.4);
    for (const i of ids) if (br[i].X[2] - half(br[i]) < P.base_h + 1)
      notes.push({ warn: true, text: `Branch ${i + 1} joins too close to the base — raise plate ${i + 1}.` });
  }

  for (const i of Object.keys(br).map(Number)) for (let j = 0; j < n; j++) if (j !== i) {   // a branch running into another plate gets cut by it
    const b = br[i], cj = C(j); let hit = false;
    for (let s = 0; s <= 30 && !hit; s++) { const v = b.tx + (1 - b.tx) * s / 30, p = bez3(b.Q, v);
      if (norm2([p[0] - cj[0], p[1] - cj[1]]) < P.plate_d / 2 + b.r(v) && p[2] + b.r(v) > zb(j) && p[2] - b.r(v) < H(j)) hit = true; }
    if (hit) { notes.push({ warn: true, text: `Branch ${i + 1} runs into plate ${j + 1} — turn the branches or change a height.` }); continue; }
    for (let s = 0; s <= 30 && !hit; s++) { const v = b.tx + (1 - b.tx) * s / 30, p = bez3(b.Q, v);
      if (norm2([p[0] - cj[0], p[1] - cj[1]]) < P.plate_d / 2 && p[2] - b.r(v) < H(j) + P.item_height && p[2] > H(j)) hit = true; }
    if (hit) notes.push({ warn: false, text: `Branch ${i + 1} passes low over plate ${j + 1} and takes some of its free height.` });
  }
  for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) {
    const d = norm2([C(i)[0] - C(j)[0], C(i)[1] - C(j)[1]]);
    const stacked = (a, b) => underOf(a) === b || underOf(b) === a;
    if (stacked(i, j)) { const lo = H(i) < H(j) ? i : j, hi = lo === i ? j : i;
      if (d < P.plate_d && zb(hi) - H(lo) < P.pad_h + 2) notes.push({ warn: true, text: `Plate ${lo + 1} is too close under plate ${hi + 1} — raise plate ${hi + 1} or lower plate ${lo + 1}.` }); continue; }
    if (too_close(i, j) && d < P.plate_d - 0.01) notes.push({ warn: true, text: `Plates ${i + 1} and ${j + 1} overlap with less free height than you asked for.` });
  }
  const R = P.base_d / 2;
  const out = [...Array(n).keys()].filter(i => norm2(C(i)) > R).map(i => i + 1);
  if (out.length) notes.push({ warn: false, text: `Plate${out.length > 1 ? 's' : ''} ${out.join(', ')} reach${out.length > 1 ? '' : 'es'} past the base edge — fine for light minis; for heavier pieces make the base bigger.` });
  return { n, H, zb, plate_th, top, up, C, zt, tip, ld, trunk_pt, trunk_r, tz, flare_r, f_rb, f_h, f_w, f_z0, br, pegR: P.peg_d / 2, kit, notes };
}

// ---------- surface reliefs (shared with the page's picture tiles) ----------
// value 0..1 = how deep the groove is at that spot; slopes are kept under ~45° so nothing overhangs
const groove = (d, hw, soft = 1.0) => 1 - sstep(hw, hw + soft, d);
const per = (x, p) => x - p * Math.round(x / p);
// plate side band: u = mm around the rim (already made periodic), z = mm up inside the band, H = band height
export const PATTERNS = {
  plain: { name: 'Plain' },
  flutes: { name: 'Flutes', p: 3.6, f: (u, z, H) => groove(Math.abs(per(u, 3.6)), 0.5) },
  rope: { name: 'Rope', p: 4, f: (u, z, H) => groove(Math.abs(per(u + 1.2 * z, 4)) / Math.hypot(1, 1.2), 0.45) },
  diamonds: { name: 'Diamonds', p: 5, f: (u, z, H) => Math.max(groove(Math.abs(per(u + z, 5)) / Math.SQRT2, 0.35), groove(Math.abs(per(u - z, 5)) / Math.SQRT2, 0.35)) },
  zigzag: { name: 'Zigzag', p: 6, f: (u, z, H) => { const a = H / 2 - 1.2, t = Math.abs(per(u, 6)) / 3, zc = H / 2 + a * (2 * t - 1); return groove(Math.abs(z - zc) / Math.hypot(1, 4 * a / 6), 0.5); } },
  waves: { name: 'Waves', p: 8, f: (u, z, H) => { const a = H / 2 - 1.2, ph = 2 * Math.PI * u / 8, zc = H / 2 + a * Math.sin(ph), k = a * 2 * Math.PI / 8 * Math.cos(ph); return groove(Math.abs(z - zc) / Math.hypot(1, k), 0.5); } },
  dots: { name: 'Dots', p: 4.4, f: (u, z, H) => { const rows = H > 5.5 ? 2 : 1; let m = 1e9;
    for (let r = 0; r < rows; r++) m = Math.min(m, Math.hypot(per(u - (r % 2 ? 2.2 : 0), 4.4), z - H * (r + 0.5) / rows)); return groove(m, 0.5); } },
  bricks: { name: 'Bricks', p: 6, f: (u, z, H) => { const rh = H / 2, row = z < rh ? 0 : 1, du = Math.abs(per(u - (row ? 3 : 0), 6));
    return Math.max(groove(Math.abs(z - rh), 0.3), groove(du, 0.3)); } },
};
export const PLATE_DEPTH = 0.5;
// tree bark: th = angle around the branch/trunk axis, s = mm along it, C = typical circumference
export const BARKS = {
  smooth: { name: 'Smooth' },
  bark: { name: 'Bark', depth: 0.65, f: (th, s, C) => { const N = Math.max(4, Math.round(C / 6.5));
    const g = 0.5 + 0.5 * Math.cos(N * th + 1.6 * Math.sin(s / 13 + 2 * th) + 0.5 * Math.sin(s / 5.3 - 3 * th));
    return g ** 2.2 * (0.75 + 0.25 * Math.cos(2 * Math.PI * s / 17 + 5 * th)); } },
  grain: { name: 'Wood grain', depth: 0.35, f: (th, s, C) => { const N = Math.max(6, Math.round(C / 3.2));
    return (0.5 + 0.5 * Math.cos(N * th + 4.3 * Math.sin(s / 21 + th))) ** 2; } },
  twist: { name: 'Twisted', depth: 0.7, f: (th, s, C) => { const N = Math.max(3, Math.round(C / 7));
    return (0.5 + 0.5 * Math.cos(N * th + 2 * Math.PI * 0.45 * s / 7)) ** 2; } },
};

// Returns parts: {name, kind:'tree'|'plate', mesh, asm (local->assembly), prn (local->print, z>=0), explode:[x,y,z]}
export function build(wasm, P, { fine = false, normals = !fine } = {}) {
  const { Manifold, Mesh } = wasm, L = layout(P), junk = new Set();
  const keep = m => (junk.add(m), m);
  const segs = fine ? 32 : 16, steps = fine ? 32 : 14, round = fine ? 128 : 56, c = P.fit;
  const U = list => keep(Manifold.union(list));
  const sphere = (p, r) => keep(keep(Manifold.sphere(r, segs)).translate(p));
  const seg = (a, ra, b, rb) => keep(Manifold.hull([sphere(a, ra), sphere(b, rb)]));
  const revolve = (pts, n = round) => keep(Manifold.revolve([pts], n));
  const flare_up = (p, r0, r1, h, linear = false) => keep(revolve([[0, 0],
    ...Array.from({ length: 9 }, (_, k) => [r0 + (r1 - r0) * (k / 8) ** (linear ? 1 : 2.2), h * k / 8]), [0, h]], segs * 2).translate(p));
  const cyl = (p, d, h, fn = round) => keep(keep(Manifold.cylinder(h, d / 2, d / 2, fn)).translate(p));
  const box = (lo, hi) => keep(keep(Manifold.cube([hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]])).translate(lo));
  const xf = (m, M) => keep(m.transform(colMajor(M)));
  const fromMesh = (pos, tri) => keep(new Manifold(new Mesh({ numProp: 3, vertProperties: pos, triVerts: tri })));
  // lofted prisms: hull of consecutive cross-section slices along local x
  const rhomb = (x, hy, hz) => [[x, hy, 0], [x, -hy, 0], [x, 0, hz], [x, 0, -hz]];
  const rect = (x, hy, hz) => [[x, hy, hz], [x, -hy, hz], [x, hy, -hz], [x, -hy, -hz]];
  const loft = (prof, sl) => U(prof.slice(1).map((q, k) => keep(Manifold.hull([...sl(...prof[k]), ...sl(...q)]))));

  // ---- snap joints ----
  // tenon (diamond, corners up/down/sideways), tip at x=-Ln, barbs on the ±y corners, split by a slit at y=0
  const snapLip = (Ls, h, sl) => { const t = 0.6 * (h - sl / 2), lip = clamp(0.012 * Ls * Ls / t + 0.5 * c, 0, 0.45); return lip - c < 0.12 ? 0 : lip; };
  const tenon = (Ln, h, tip, xEnd) => {
    const Ls = Ln - 3, sl0 = 1.2, lip = snapLip(Ls, h, sl0), sl = 2 * lip + 0.3, cl = lip;
    const prof = lip ? [[-Ln, 0.35, 0.35], [-Ln + tip, h + lip, h], [-Ln + tip + cl, h, h], [xEnd, h, h]] : [[-Ln, 0.35, 0.35], [-Ln + tip, h, h], [xEnd, h, h]];
    let m = loft(prof, rhomb);
    if (lip) m = keep(m.subtract(box([-Ln - 1, -sl / 2, -h - 2], [-Ln + Ls, sl / 2, h + 2])));
    return { m, lip };
  };
  const socket = (Ln, h, tip, lip, xEnd) => loft(lip
    ? [[-Ln - 0.6, 0.35 + c, 0.35 + c], [-Ln - 0.6 + tip, h + lip + c, h + c], [-Ln + tip + lip + c, h + lip + c, h + c], [-Ln + tip + 2 * lip + c, h + c, h + c], [xEnd, h + c, h + c]]
    : [[-Ln - 0.6, 0.35 + c, 0.35 + c], [-Ln - 0.6 + tip, h + c, h + c], [xEnd, h + c, h + c]], rhomb);
  // separate snap pin joining two halves: square 4.2 mm, split prongs with a barb at both ends
  const PA = 4.2, PL = 0.3, cp = Math.min(0.12, c * 0.7);
  const pinCache = new Map();
  const pin = dep => { if (pinCache.has(dep)) return pinCache.get(dep);
    const a = PA / 2, lip = dep >= 4.5 ? PL : 0, half = lip ? [[0, a, a], [dep - 1 - lip, a, a], [dep - 1, a + lip, a], [dep, a - 0.35, a]] : [[0, a, a], [dep - 0.5, a, a], [dep, a - 0.35, a]];
    const prof = [...half.slice(1).reverse().map(([x, y, z]) => [-x, y, z]), ...half];
    let m = loft(prof, rect);
    if (lip) { const sl = 2 * lip + 0.3, Ls = dep - 0.8;
      m = keep(m.subtract(U([box([dep - Ls, -sl / 2, -a - 1], [dep + 1, sl / 2, a + 1]), box([-dep - 1, -sl / 2, -a - 1], [-dep + Ls, sl / 2, a + 1])]))); }
    pinCache.set(dep, m); return m; };
  const pinHole = dep => { const a = PA / 2 + cp, lip = dep >= 4.5 ? PL : 0, e = dep + 0.4, w = a + lip;
    const half = lip ? [[0, a, a], [dep - 1 - lip - cp, a, a], [dep - 1 - cp, w, w], [e, w, w], [e + w - 0.2, 0.2, 0.2]] : [[0, a, a], [e, a, a], [e + a - 0.2, 0.2, 0.2]];
    return loft([...half.slice(1).reverse().map(([x, y, z]) => [-x, y, z]), ...half], rect); };
  const pinAt = (p, d) => [d[1], d[0], 0, p[0], -d[0], d[1], 0, p[1], 0, 0, 1, p[2]];   // local x -> plane normal, y -> d, z -> up

  // ---- shared solids ----
  const R = P.base_d / 2, e = P.base_h * 0.6, zs = P.base_h, bch = Math.min(1.2, e / 3);
  const rp = clamp(P.flare > 0 ? L.f_rb * 0.6 + L.f_w + 1 : L.trunk_r(0) + 1, 5, R - e);
  const base = revolve([[0, 0], [R - bch, 0], [R, bch],     // 45° foot, no rounded overhang at the bottom
    ...Array.from({ length: 13 }, (_, k) => { const a = (90 * k / 12) * Math.PI / 180; return [R - e / 2 + Math.cos(a) * e / 2, e / 2 + Math.sin(a) * e / 2]; }),
    ...Array.from({ length: 12 }, (_, k) => { const s = (k + 1) / 12; return [R - e / 2 - s * (R - e / 2 - rp), e + (zs - e) * (1 - Math.cos(Math.PI * s)) / 2]; }),
    [0, zs]]);
  const flare = ro => !(P.flare > 0 && L.f_h > 0.5) ? sphere(L.trunk_pt(0.05), 0.5) : keep(revolve([[0, 0], ...Array.from({ length: 17 }, (_, k) => [L.f_rb * 0.6 + L.f_w * (1 - k / 16) ** 3 + ro, L.f_h * k / 16]), [0, L.f_h]]).translate([0, 0, L.f_z0]));
  const trunk = ro => U(Array.from({ length: steps }, (_, k) =>
    seg(L.trunk_pt(k / steps), L.trunk_r(k / steps) + ro, L.trunk_pt((k + 1) / steps), L.trunk_r((k + 1) / steps) + ro)));
  const r1 = L.trunk_r(1), topPad = flare_up([L.tip[0], L.tip[1], L.zt], r1, Math.min(Math.max(P.pad_d / 2 * 1.25, r1), r1 + P.pad_h), P.pad_h + 0.01, true);
  // nothing of the tree may enter a plate: the plate itself plus 1 mm, and a taller narrow column above its own pad
  const cuts = U(Array.from({ length: L.n }, (_, i) => [
    cyl([L.C(i)[0], L.C(i)[1], L.zb(i)], P.plate_d + 1, L.plate_th + 1, 96),
    cyl([L.C(i)[0], L.C(i)[1], L.zb(i)], P.pad_d * 1.25 + 2, Math.max(P.trunk_top, P.branch_d) / 2 + P.pad_h + L.plate_th + 1, 48)]).flat());
  const pegH = Math.max(1, Math.min(P.peg_h, P.plate_t - 1.6));   // the peg hole must stay blind, 1.2 mm of floor above it
  const peg = i => cyl([L.C(i)[0], L.C(i)[1], L.zb(i) - 0.01], 2 * L.pegR, pegH, 32);
  const branchBody = i => { const b = L.br[i], parts = [];
    for (let k = 0; k < steps; k++) parts.push(seg(bez3(b.Q, k / steps), b.r(k / steps), bez3(b.Q, (k + 1) / steps), b.r((k + 1) / steps)));
    parts.push(flare_up(b.E, b.re, Math.max(P.pad_d / 2, b.re), P.pad_h + 0.01));
    return U(parts); };

  // ---- bark: push surface points inward along the radius from the centre line ----
  const bark = BARKS[P.bark];
  const texture = (man, at) => {   // at(p) -> null or [radial unit vector, depth 0..1]
    if (!bark || !bark.f) return man;
    try {
      const m = keep(man.refineToLength(fine ? 0.8 : 1.6)).getMesh(), v = m.vertProperties, np = m.numProp, n = v.length / np, pos = new Float32Array(n * 3);
      for (let k = 0; k < n; k++) { const p = [v[k * np], v[k * np + 1], v[k * np + 2]], hit = at(p);
        if (hit) { const [dir, g] = hit, dd = bark.depth * g; p[0] -= dir[0] * dd; p[1] -= dir[1] * dd; p[2] -= dir[2] * dd; }
        pos.set(p, k * 3); }
      const out = fromMesh(pos, m.triVerts);
      return out.status() === 'NoError' && !out.isEmpty() ? out : man;
    } catch { return man; }
  };

  // ---- plate (at the origin) with an optional relief band around its side ----
  const pr = P.plate_d / 2, ch = 0.8, th = L.plate_th, rw = P.rim_w, pat = PATTERNS[P.pattern];
  const z0b = ch + 0.6, z1b = th - 1.0, Hb = z1b - z0b, wall = [];
  if (pat && pat.f && Hb > 2.5) { const dz = fine ? 0.2 : 0.4; for (let z = z0b; z < z1b; z += dz) wall.push([pr, z]); }
  let plate = revolve([[0, 0], [pr - ch, 0], [pr, ch], ...wall, [pr, th - 0.6], [pr - 0.6, th], [pr - rw + 0.6, th],
    [pr - rw, th - 0.6], [pr - rw, P.plate_t], [0, P.plate_t]], wall.length ? (fine ? 720 : 360) : (fine ? 160 : 72));
  if (wall.length) {
    const Cc = 2 * Math.PI * pr, k = Math.max(1, Math.round(Cc / pat.p)) * pat.p / Cc;
    const m = plate.getMesh(), v = m.vertProperties, np = m.numProp, n = v.length / np, pos = new Float32Array(n * 3);
    for (let q = 0; q < n; q++) { let x = v[q * np], y = v[q * np + 1]; const z = v[q * np + 2], r = Math.hypot(x, y);
      if (r > pr - 0.01 && z > z0b - 0.01 && z < z1b + 0.01) { const u = (Math.atan2(y, x) + Math.PI) * pr * k, zb = z - z0b;
        const g = pat.f(u, zb, Hb) * sstep(0, 0.7, zb) * sstep(0, 0.7, Hb - zb), nr = r - PLATE_DEPTH * g; x *= nr / r; y *= nr / r; }
      pos[q * 3] = x; pos[q * 3 + 1] = y; pos[q * 3 + 2] = z; }
    const out = fromMesh(pos, m.triVerts); if (out.status() === 'NoError') plate = out;
  }
  const plateFit = L.kit ? c : P.peg_clear;
  // blind peg hole: 45° roof as far as the floor allows, then a small flat top; the plate top stays whole
  const rh = L.pegR + plateFit, hh = pegH + 0.4, top = Math.max(hh, P.plate_t - 1.2), cone = Math.min(rh, top - hh);
  if (L.kit || P.pegs) plate = keep(plate.subtract(revolve([[0, -0.01], [rh, -0.01], [rh, hh], [rh - cone, hh + cone], [0, hh + cone]], 48)));

  const parts = [];
  const plateAt = i => T(L.C(i)[0], L.C(i)[1], L.zb(i));
  if (!L.kit) {
    let tree = keep(U([base, flare(0), trunk(0), topPad, ...Object.keys(L.br).map(i => branchBody(+i))]).subtract(cuts));
    if (P.pegs) tree = U([tree, ...Array.from({ length: L.n }, (_, i) => peg(i))]);
    else tree = U([tree, ...Array.from({ length: L.n }, (_, i) => xf(plate, plateAt(i)))]);
    parts.push({ name: 'Tree', kind: 'tree', man: tree, asm: I, prn: I, explode: [0, 0, 0] });
    if (P.pegs) for (let i = 0; i < L.n; i++)
      parts.push({ name: `Plate ${i + 1}`, kind: 'plate', man: plate, asm: plateAt(i), prn: I, explode: [0, 0, 35] });
  } else {
    const ld = L.ld, nt = [ld[1], -ld[0]];                     // trunk plane: through the z axis along the lean
    const ids = Object.keys(L.br).map(Number), TU = [0, 0, 28], pins = [];
    // ---- base: snap peg pointing up into the trunk ----
    const sb = clamp(L.trunk_r(0) * 0.8, 8, 16), hb = sb / Math.SQRT2, tb = Math.min(hb * 1.2, 5);
    // a low branch socket must miss the base snap: shorten that branch's tenon, or else the base snap
    let Lb = 14;
    for (const i of ids) { const b = L.br[i], h = b.s / Math.SQRT2, reachIn = norm2(b.X) - (hb + 0.45 + c + h + c + 1.5);
      if (b.X[2] - h - 1 > zs + Lb + 1) continue;
      if (reachIn >= 7) { b.D = Math.min(b.D, reachIn); b.tip = Math.min(b.tip, b.D * 0.4); }
      else Lb = Math.min(Lb, b.X[2] - h - 2.5 - zs); }
    if (Lb < 6) { Lb = 6; L.notes.push({ warn: true, text: 'The lowest branch plugs in very close to the base — raise it a little.' }); }
    const MB = [0, ld[0], nt[0], 0, 0, ld[1], nt[1], 0, -1, 0, 0, zs];   // local x -> down, y -> lean dir, z -> plane normal
    const bt = tenon(Lb, hb, tb, 1);
    parts.push({ name: 'Base', kind: 'tree', man: U([base, xf(bt.m, MB)]), asm: I, prn: I, explode: [0, 0, 0] });

    // ---- trunk ----
    const trunkC = U([trunk(c), flare(c)]);
    let tk = keep(keep(U([trunk(0), flare(0), topPad]).trimByPlane([0, 0, 1], zs)).subtract(cuts));
    tk = U([tk, cyl([L.tip[0], L.tip[1], L.zb(L.top) - 0.01], 2 * L.pegR, pegH, 48)]);
    const holes = [xf(socket(Lb, hb, tb, bt.lip, 1), MB)], tens = {};
    for (const i of ids) { const b = L.br[i], h = b.s / Math.SQRT2;
      tens[i] = tenon(b.D, h, b.tip, 3);
      holes.push(xf(socket(b.D, h, b.tip, tens[i].lip, 4), frame(b.u, b.X))); }
    const nearTunnel = (p, pad) => ids.some(i => { const b = L.br[i];
      for (let s = 0; s <= 12; s++) { const q = [b.X[0] - b.u[0] * b.D * s / 12, b.X[1] - b.u[1] * b.D * s / 12, b.X[2]];
        if (Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) < b.s / Math.SQRT2 + pad) return true; } return false; });
    // snap pins along the trunk centre line (clear of tunnels, the base socket and the top)
    const depFor = r => { const d = Math.floor(2 * Math.min(7, r - 3.8)) / 2; return d >= 3 ? d : 0; };
    const trunkPins = [];
    const pinClear = (p, dep) => { for (let k = -1; k <= 1; k += 0.125) { const q = [p[0] + nt[0] * k * (dep + 3), p[1] + nt[1] * k * (dep + 3), p[2]]; if (nearTunnel(q, PA / 2 + 2)) return false; } return true; };
    for (const t of [0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.75, 0.9]) { const p = L.trunk_pt(t), dep = depFor(L.trunk_r(t));
      if (dep && p[2] > zs + Lb + 5 && p[2] < L.zt - 4 && pinClear(p, dep) && trunkPins.every(([q]) => Math.abs(q[2] - p[2]) > 15)) trunkPins.push([p, dep]); }
    if (P.flare > 0.3) for (const s of [-1, 1]) { const r = L.flare_r(zs + 4) - 6, p = [s * r * ld[0], s * r * ld[1], zs + 4];
      if (r > hb + 8 && pinClear(p, 8)) trunkPins.push([p, depFor(Math.min(L.flare_r(zs + 4) - r, 8))]); }
    for (const [p, dep] of trunkPins) if (dep) { holes.push(xf(pinHole(dep), pinAt(p, ld))); pins.push({ dep, M: pinAt(p, ld), explode: TU }); }
    tk = keep(tk.subtract(U(holes)));
    tk = texture(tk, p => {   // bark on the outside of trunk and roots only
      if (p[2] < zs + 0.6 || p[2] > L.zt - 0.5) return null;
      const t = L.tz(p[2]), cc = L.trunk_pt(t), rx = p[0] - cc[0], ry = p[1] - cc[1], d = Math.hypot(rx, ry);
      const Rr = Math.max(L.trunk_r(t), L.flare_r(p[2]));
      if (d < Rr - 1.5 || d < 1e-6 || nearTunnel(p, c + 1.5)) return null;
      const g = bark.f(Math.atan2(rx * nt[0] + ry * nt[1], rx * ld[0] + ry * ld[1]), p[2], 2 * Math.PI * (P.trunk_d + P.trunk_top) / 4)
        * sstep(zs + 0.6, zs + 3, p[2]) * sstep(L.zt - 0.5, L.zt - 4, p[2]);
      return [[rx / d, ry / d, 0], g];
    });
    for (const s of [1, -1]) parts.push({ name: `Trunk ${s > 0 ? 'A' : 'B'}`, kind: 'tree', man: keep(tk.trimByPlane([s * nt[0], s * nt[1], 0], 0)),
      asm: I, prn: mul(T(0, -zs, 0), halfPrn(ld, [0, 0, 0], s)), explode: [TU[0] + s * nt[0] * 8, TU[1] + s * nt[1] * 8, TU[2]] });

    // ---- branches ----
    for (const i of ids) {
      const b = L.br[i], [ux, uy] = b.u, M = frame(b.u, b.X), nb = [uy, -ux];
      let body = U([keep(branchBody(i).subtract(trunkC)), xf(tens[i].m, M)]);
      body = U([keep(keep(body.subtract(cuts)).trimByPlane([0, 0, 1], zs + 0.6)), peg(i)]);
      const ex = [TU[0] + ux * 32, TU[1] + uy * 32, TU[2]], ph = [];
      for (const f of [0.3, 0.7]) { const v = b.tx + (1 - b.tx) * f, p = bez3(b.Q, v), dep = depFor(b.r(v));
        if (dep) { ph.push(xf(pinHole(dep), pinAt(p, b.u))); pins.push({ dep, M: pinAt(p, b.u), explode: ex }); } }
      if (ph.length) body = keep(body.subtract(U(ph)));
      const len = norm2([b.E[0] - b.P0[0], b.E[1] - b.P0[1]]) + Math.abs(b.E[2] - b.P0[2]);
      body = texture(body, p => {   // bark only on the round surface between the trunk and the pad
        let best = 0, bd = 1e9; for (let s = 0; s <= 48; s++) { const q = bez3(b.Q, s / 48), d = Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]); if (d < bd) { bd = d; best = s / 48; } }
        for (let h = 1 / 96; h > 1e-4; h /= 2) for (const v of [best - h, best + h]) if (v >= 0 && v <= 1) { const q = bez3(b.Q, v), d = Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]); if (d < bd) { bd = d; best = v; } }
        const v = best, q = bez3(b.Q, v), q2 = bez3(b.Q, Math.min(1, v + 1e-3)), q1 = bez3(b.Q, Math.max(0, v - 1e-3));
        let tg = [q2[0] - q1[0], q2[1] - q1[1], q2[2] - q1[2]]; const tl = Math.hypot(...tg); tg = tg.map(x => x / tl);
        let r = [p[0] - q[0], p[1] - q[1], p[2] - q[2]]; const dt = r[0] * tg[0] + r[1] * tg[1] + r[2] * tg[2]; r = r.map((x, k) => x - dt * tg[k]);
        const d = Math.hypot(...r); if (d < 1e-6 || Math.abs(d - b.r(v)) > 0.8) return null;
        const g = sstep(b.tx + 0.02, b.tx + 0.08, v) * sstep(0.88, 0.8, v); if (g <= 0) return null;
        const bn = [tg[1] * nb[1] * 0 - tg[2] * nb[1], tg[2] * nb[0] - tg[0] * 0, tg[0] * nb[1] - tg[1] * nb[0]];   // tangent x side
        const th = Math.atan2(r[0] * nb[0] + r[1] * nb[1], r[0] * bn[0] + r[1] * bn[1] + r[2] * bn[2]);
        return [r.map(x => x / d), g * bark.f(th, v * len, 2 * Math.PI * (b.re + b.rs) / 2)];
      });
      for (const s of [1, -1]) parts.push({ name: `Branch ${i + 1}${s > 0 ? 'A' : 'B'}`, kind: 'tree', man: keep(body.trimByPlane([s * nb[0], s * nb[1], 0], s * (nb[0] * b.P0[0] + nb[1] * b.P0[1]))),
        asm: I, prn: halfPrn(b.u, b.P0, s), explode: [ex[0] + s * nb[0] * 6, ex[1] + s * nb[1] * 6, ex[2]], holder: i });
    }
    pins.forEach((q, k) => parts.push({ name: `Pin ${k + 1}`, kind: 'tree', pin: true, man: pin(q.dep), asm: q.M, prn: T(0, 0, PA / 2), explode: q.explode }));
    for (let i = 0; i < L.n; i++) {
      const hold = parts.filter(p => p.holder === i), ex = hold.length ? [(hold[0].explode[0] + hold[1].explode[0]) / 2, (hold[0].explode[1] + hold[1].explode[1]) / 2, hold[0].explode[2]] : TU;
      parts.push({ name: `Plate ${i + 1}`, kind: 'plate', man: plate, asm: plateAt(i), prn: I, explode: [ex[0], ex[1], ex[2] + 36] });
    }
  }
  // a failed boolean must never make a part vanish silently
  for (const p of parts) if (p.man.status() !== "NoError" || p.man.isEmpty())
    L.notes.push({ warn: true, text: `${p.name} could not be built with these settings — move the last slider back a little.` });
  // drop slivers left by the booleans
  for (const p of parts) if (p.kind === 'tree' && !p.pin) { const pcs = p.man.decompose(); pcs.forEach(keep);
    if (pcs.length > 1) p.man = U(pcs.filter(q => q.volume() > 1)); }
  const cache = new Map();
  for (const p of parts) {
    if (!cache.has(p.man)) cache.set(p.man, normals ? keep(p.man.calculateNormals(0, 50)).getMesh(0) : p.man.getMesh());
    p.mesh = cache.get(p.man); delete p.man;
  }
  for (const m of junk) m.delete();
  return { L, parts };
}

export function overhangs(parts) {
  return parts.map(p => {
    const v = p.mesh.vertProperties, np = p.mesh.numProp, t = p.mesh.triVerts, M = p.prn; let steep = 0, bridge = 0;
    const q = k => [M[0] * v[k * np] + M[1] * v[k * np + 1] + M[2] * v[k * np + 2] + M[3], M[4] * v[k * np] + M[5] * v[k * np + 1] + M[6] * v[k * np + 2] + M[7], M[8] * v[k * np] + M[9] * v[k * np + 1] + M[10] * v[k * np + 2] + M[11]];
    let zmin = 1e9; for (let k = 0; k < v.length / np; k++) zmin = Math.min(zmin, q(k)[2]);
    for (let f = 0; f < t.length; f += 3) {
      const A = q(t[f]), B = q(t[f + 1]), Cc = q(t[f + 2]);
      if (Math.min(A[2], B[2], Cc[2]) < zmin + 0.3) continue;
      const a = [B[0] - A[0], B[1] - A[1], B[2] - A[2]], b = [Cc[0] - A[0], Cc[1] - A[1], Cc[2] - A[2]];
      const nn = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]], l = Math.hypot(...nn);
      if (!l) continue; const nz = nn[2] / l, area = l / 2;
      if (nz < -0.985) bridge += area; else if (nz < -0.75) steep += area;
    }
    return { name: p.name, steep, bridge };
  });
}

// ---------- print beds ----------
function hull2(pts) {
  pts.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo = [], hi = [];
  for (const p of pts) { while (lo.length > 1 && cr(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop(); lo.push(p); }
  for (const p of pts.slice().reverse()) { while (hi.length > 1 && cr(hi[hi.length - 2], hi[hi.length - 1], p) <= 0) hi.pop(); hi.push(p); }
  return lo.slice(0, -1).concat(hi.slice(0, -1));
}
const apply = (M, x, y, z) => [M[0] * x + M[1] * y + M[2] * z + M[3], M[4] * x + M[5] * y + M[6] * z + M[7], M[8] * x + M[9] * y + M[10] * z + M[11]];

// Lays parts flat on beds of bed.w x bed.d; tree parts first, plates on a new bed when split.
export function pack(parts, bed, split = true, gap = 5, margin = 5) {
  const notes = [], items = parts.map((p, idx) => {
    const v = p.mesh.vertProperties, np = p.mesh.numProp, pts = []; let zmin = 1e9, zmax = -1e9;
    for (let k = 0; k < v.length; k += np) { const q = apply(p.prn, v[k], v[k + 1], v[k + 2]); pts.push([q[0], q[1]]); zmin = Math.min(zmin, q[2]); zmax = Math.max(zmax, q[2]); }
    const h = hull2(pts); let best = null;
    for (let a = 0; a < 180; a += 5) {
      const c = Math.cos(a * Math.PI / 180), s = Math.sin(a * Math.PI / 180); let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
      for (const [x, y] of h) { const X = c * x - s * y, Y = s * x + c * y; x0 = Math.min(x0, X); x1 = Math.max(x1, X); y0 = Math.min(y0, Y); y1 = Math.max(y1, Y); }
      let w = x1 - x0, d = y1 - y0, ang = a, ox = x0, oy = y0;
      if (d > w) { ang = a + 90; [w, d] = [d, w]; const c2 = Math.cos(ang * Math.PI / 180), s2 = Math.sin(ang * Math.PI / 180);
        ox = 1e9; oy = 1e9; for (const [x, y] of h) { ox = Math.min(ox, c2 * x - s2 * y); oy = Math.min(oy, s2 * x + c2 * y); } }
      if (!best || w * d < best.w * best.d - 1) best = { w, d, ang, ox, oy };
    }
    if (zmax - zmin > bed.h) notes.push({ warn: true, text: `${p.name} is ${Math.round(zmax - zmin)} mm tall — more than this printer's height.` });
    return { idx, p, ...best, zmin };
  });
  const beds = [];
  const place = list => {
    let b = -1, x = 0, y = 0, rowH = 0;
    const newBed = () => { beds.push([]); b = beds.length - 1; x = margin; y = margin; rowH = 0; };
    newBed();
    for (const it of list.sort((a, c) => c.d - a.d || c.w - a.w)) {
      let { w, d } = it;
      if (w > bed.w - 2 * margin || d > bed.d - 2 * margin) notes.push({ warn: true, text: `${it.p.name} does not fit this printer's bed.` });
      if (x + w > bed.w - margin && x > margin) { x = margin; y += rowH + gap; rowH = 0; }
      if (y + d > bed.d - margin && y > margin) newBed();
      const R = Rz(it.ang * Math.PI / 180);
      it.bed = b; it.M = mul(T(x - it.ox, y - it.oy, -it.zmin), mul(R, it.p.prn));
      beds[b].push(it); x += w + gap; rowH = Math.max(rowH, d);
    }
  };
  const tree = items.filter(i => i.p.kind === 'tree'), plates = items.filter(i => i.p.kind === 'plate');
  if (split && plates.length) { place(tree); place(plates); }
  else place(tree.concat(plates));
  return { beds, notes };
}

function bedTris(bedItems) {
  return bedItems.map(it => {
    const v = it.p.mesh.vertProperties, np = it.p.mesh.numProp, n = v.length / np, pos = new Float32Array(n * 3);
    for (let k = 0; k < n; k++) pos.set(apply(it.M, v[k * np], v[k * np + 1], v[k * np + 2]), k * 3);
    return { name: it.p.name, kind: it.p.kind, pos, tri: it.p.mesh.triVerts };
  });
}

export function stl(bedItems) {
  const objs = bedTris(bedItems), ntri = objs.reduce((s, o) => s + o.tri.length / 3, 0);
  const buf = new ArrayBuffer(84 + 50 * ntri), dv = new DataView(buf);
  dv.setUint32(80, ntri, true);
  let o = 84;
  for (const { pos, tri } of objs) for (let f = 0; f < tri.length; f += 3) {
    const p = [0, 1, 2].map(k => [pos[tri[f + k] * 3], pos[tri[f + k] * 3 + 1], pos[tri[f + k] * 3 + 2]]);
    const a = p[1].map((x, i) => x - p[0][i]), b = p[2].map((x, i) => x - p[0][i]);
    const nn = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]], l = Math.hypot(...nn) || 1;
    nn.forEach((x, i) => dv.setFloat32(o + 4 * i, x / l, true)); o += 12;
    for (const q of p) { q.forEach((x, i) => dv.setFloat32(o + 4 * i, x, true)); o += 12; }
    o += 2;
  }
  return new Uint8Array(buf);
}

// 3MF: every part is its own object, already placed on the bed
export function threemf(bedItems, colors) {
  const objs = bedTris(bedItems), f = x => +x.toFixed(4);
  let xml = `<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">\n<resources>\n<basematerials id="1"><base name="Tree" displaycolor="${colors.tree}FF"/><base name="Plate" displaycolor="${colors.plate}FF"/></basematerials>\n`;
  objs.forEach((o, k) => {
    const parts = [`<object id="${k + 2}" name="${o.name}" type="model" pid="1" pindex="${o.kind === 'plate' ? 1 : 0}"><mesh><vertices>`];
    for (let i = 0; i < o.pos.length; i += 3) parts.push(`<vertex x="${f(o.pos[i])}" y="${f(o.pos[i + 1])}" z="${f(o.pos[i + 2])}"/>`);
    parts.push('</vertices><triangles>');
    for (let i = 0; i < o.tri.length; i += 3) parts.push(`<triangle v1="${o.tri[i]}" v2="${o.tri[i + 1]}" v3="${o.tri[i + 2]}"/>`);
    parts.push('</triangles></mesh></object>\n');
    xml += parts.join('');
  });
  xml += '</resources>\n<build>' + objs.map((_, k) => `<item objectid="${k + 2}"/>`).join('') + '</build>\n</model>\n';
  return zip([
    ['[Content_Types].xml', '<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>'],
    ['_rels/.rels', '<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>'],
    ['3D/3dmodel.model', xml]]);
}

const CRC = (() => { const t = new Uint32Array(256); for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320 ^ (c >>> 1) : c >>> 1; t[n] = c >>> 0; } return t; })();
const crc32 = b => { let c = 0xFFFFFFFF; for (let i = 0; i < b.length; i++) c = CRC[(c ^ b[i]) & 255] ^ (c >>> 8); return (c ^ 0xFFFFFFFF) >>> 0; };
function zip(files) {   // stored (no compression), enough for a 3MF
  const enc = new TextEncoder(), chunks = [], central = []; let off = 0;
  for (const [name, text] of files) {
    const nb = enc.encode(name), data = enc.encode(text), crc = crc32(data);
    const h = new DataView(new ArrayBuffer(30));
    h.setUint32(0, 0x04034b50, true); h.setUint16(4, 20, true); h.setUint32(14, crc, true);
    h.setUint32(18, data.length, true); h.setUint32(22, data.length, true); h.setUint16(26, nb.length, true);
    chunks.push(new Uint8Array(h.buffer), nb, data);
    const c = new DataView(new ArrayBuffer(46));
    c.setUint32(0, 0x02014b50, true); c.setUint16(4, 20, true); c.setUint16(6, 20, true); c.setUint32(16, crc, true);
    c.setUint32(20, data.length, true); c.setUint32(24, data.length, true); c.setUint16(28, nb.length, true); c.setUint32(42, off, true);
    central.push(new Uint8Array(c.buffer), nb);
    off += 30 + nb.length + data.length;
  }
  const csize = central.reduce((s, a) => s + a.length, 0), end = new DataView(new ArrayBuffer(22));
  end.setUint32(0, 0x06054b50, true); end.setUint16(8, files.length, true); end.setUint16(10, files.length, true);
  end.setUint32(12, csize, true); end.setUint32(16, off, true);
  const all = [...chunks, ...central, new Uint8Array(end.buffer)], out = new Uint8Array(all.reduce((s, a) => s + a.length, 0));
  let p = 0; for (const a of all) { out.set(a, p); p += a.length; }
  return out;
}
