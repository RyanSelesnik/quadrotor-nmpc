// The scroll-driven scenes of index.html. Course units are metres with z down; scenes use
// decimetres with z up, so a 0.6 m room is 6 units wide.
(() => {
  "use strict";
  const S = window.Scene3D, K = window.StoryKit, D = window.NMPC_STORY;
  if (!S || !K || !D) return;
  const C = S.colours, { key, clamp, lerp, createStage, faded, spinAt, still } = K, rgba = S.rgba;
  const world = (p) => [p[0] * 10, p[1] * 10, -p[2] * 10], TAU = Math.PI * 2;
  const ramp = (p, a, b) => { const v = clamp((p - a) / (b - a)); return v * v * (3 - 2 * v); };
  const live = (section, name) => section.querySelector(`[data-live="${name}"]`);
  const say = (node, words) => { if (node && node.textContent !== words) node.textContent = words; };

  // Attitude of a recorded state [x, y, z, roll, pitch, yaw], converted to z-up axes.
  function pose(s) {
    const [cf, sf, ct, st, cy, sy] = [Math.cos(s[3]), Math.sin(s[3]), Math.cos(s[4]), Math.sin(s[4]), Math.cos(s[5]), Math.sin(s[5])];
    const f = [cy * ct, sy * ct, st], u = [cy * st * cf + sy * sf, sy * st * cf - cy * sf, ct * cf].map((v, i) => i < 2 ? -v : v);
    const l = [u[1] * f[2] - u[2] * f[1], u[2] * f[0] - u[0] * f[2], u[0] * f[1] - u[1] * f[0]];
    return { p: world(s), R: [0, 1, 2].map((i) => [f[i], l[i], u[i]]) };
  }
  const between = (states, t) => { const i = clamp(Math.floor(t), 0, states.length - 2), a = clamp(t - i); return states[i].map((v, k) => lerp(v, states[i + 1][k], a)); };

  // ---- Pieces shared by the scenes ----
  const target = world(D.course.target), begin = world(D.course.start), wallY = D.course.wall.y * 10, wallB = D.course.wall.b * 10, thinB = D.course.wall.thin * 10, wallH = -D.course.wall.h * 10;
  const PAPER = "#FAF9F6", AMBER = "#86683A", ROOM = [[0, 0], [6, 0], [6, 6], [0, 6]];
  // wallOn above 1 highlights the wall. Close up (near → 1), only the piece of wall around `patch` is drawn.
  function room({ view }, wallOn = 1, boxOn = 0, { b = wallB, patch = null, near = 0 } = {}) {
    view.grid({ x: [0, 6, 1], y: [0, 6, 1] });
    const edge = boxOn > 0.02 ? { color: rgba(C.blue, 0.3 + 0.7 * boxOn), width: 1 + boxOn } : { color: C.post, dash: [2, 4] };
    ROOM.forEach(([x, y]) => view.line([[x, y, 0], [x, y, 6]], edge)); [0, 6].forEach((z) => (z || boxOn > 0.02) && view.line(ROOM.map(([x, y]) => [x, y, z]), { ...edge, close: true }));
    const cut = (lo, hi, c) => patch ? [lerp(lo, c - 0.26, near), lerp(hi, c + 0.26, near)] : [lo, hi], [xa, xb] = cut(0, 6, patch?.[0]), [za, zb] = cut(0, wallH, patch?.[2]);
    const on = Math.min(1, wallOn), extra = Math.max(0, wallOn - 1), fill = (pts, a) => view.fill(pts, rgba(C.alert, a * on));
    const side = (y) => [[xa, y, za], [xb, y, za], [xb, y, zb], [xa, y, zb]], end = (x) => [[x, wallY - b, za], [x, wallY + b, za], [x, wallY + b, zb], [x, wallY - b, zb]];
    const top = [[xa, wallY - b, zb], [xa, wallY + b, zb], [xb, wallY + b, zb], [xb, wallY - b, zb]], solid = patch ? lerp(0.1, 0.5, near) : 0.14;
    fill(side(wallY - b), 0.1 + 0.08 * extra); fill(end(xb), solid); fill(end(xa), solid); fill(top, solid + 0.12); fill(side(wallY + b), 0.1 + 0.08 * extra);
    const line = { color: rgba(C.alert, (0.55 + 0.4 * extra) * on), width: 1 + extra, close: true };
    [side(wallY - b), side(wallY + b), end(xa), end(xb)].forEach((q) => view.line(q, line));
  }
  function goal({ view }, p, on = 0, r = 0.2) {
    const c = [[-r, -r], [r, -r], [r, r], [-r, r]], low = c.map(([x, y]) => [p[0] + x, p[1] + y, p[2] - r]), top = c.map(([x, y]) => [p[0] + x, p[1] + y, p[2] + r]);
    view.fill(low, rgba(C.plum, 0.12)); view.fill(top, rgba(C.plum, 0.18 + 0.2 * on));
    [low, top].forEach((q) => view.line(q, { color: C.plum, width: 1 + on, close: true }));
    low.forEach((q, i) => view.line([q, top[i]], { color: C.plum, width: 1 + on }));
  }
  const name = (stage, p, words, colour, alpha = 1, dy = 34) => stage.text(p, words, { color: colour, dy, align: "center", weight: 600, alpha });
  const sides = (stage, a, b, u, v, color, alpha) => { stage.text(a, u, { color, alpha, weight: 600, align: "right", dy: 30 }); stage.text(b, v, { color, alpha, weight: 600, align: "left", dy: 30 }); };
  const drone = (stage, state, clock, scale = 1.5) => stage.drawModel(Array.isArray(state) ? pose(state) : state, scale, 0, { amount: 0 }, spinAt(clock) * 3);
  const LEVEL = [[1, 0, 0], [0, 1, 0], [0, 0, 1]], level = (p) => ({ p, R: LEVEL });
  const beads = ({ view }, pts, r, colour) => pts.forEach((q) => view.dot(q, r, colour, PAPER));
  const mix = (a, b, t) => a.map((v, i) => lerp(v, b[i], t));
  // Position within a list of paths (solver iterations or successive plans).
  const morph = (list, at) => { const i = clamp(Math.floor(at), 0, list.length - 2), t = clamp(at - i); return list[i].map((q, n) => mix(world(q), world(list[i + 1][n]), t)); };
  const during = (p, a, b, e = 0.03) => ramp(p, a, a + e) * (1 - ramp(p, b - e / 2, b + e / 2));
  const scene = (id, draw) => { const section = document.getElementById(id); if (section) createStage(section, (stage, p, clock) => draw(stage, p, clock, section)); };
  const cm = (v, n = 1) => `${v.toFixed(n)} cm`, gap = (a, b) => Math.hypot(...a.map((v, i) => v - b[i])) * 10;
  // The course seen from a little behind the start, so "through" and "over" both read clearly.
  const course = (stage, p, clock, { from = 214, to = 200, elev = 20, near = 0, at = null, low = 0 } = {}) => {
    const phone = stage.isPhone(), room = phone ? 0 : low, centre = [3, 2.9, 2.6 - 2 * room]; // low: leave space for a panel underneath
    stage.camera({ azim: lerp(lerp(from, to, p), 194.4, near), elev: lerp(elev, 13, near), dist: lerp(phone ? 11.5 : 14 + 3 * room, phone ? 1.7 : 1.35, near), target: at ? mix(centre, at, near) : centre, clock: clock * (1 - near) });
  };

  // ---- The job ----
  scene("opening", (stage, p, clock) => {
    const { linked } = stage, aim = linked("target", during(p, 0.36, 0.62)), wall = linked("wall", during(p, 0.42, 0.64));
    course(stage, p, clock, { from: 228, to: 206, elev: 24 });
    room(stage, 1 + 0.7 * wall); goal(stage, target, aim);
    const bob = still ? 0 : Math.sin(clock / 900) * 0.05;
    drone(stage, level([begin[0], begin[1], begin[2] + bob]), clock);
    name(stage, target, "target", C.plum); name(stage, begin, "start", C.soft);
  });

  // ---- The whole optimisation problem, then one line at a time ----
  const fixedX = D.thick.fly.x, plan = D.thick.X.filter((_, i) => i % 3 === 0).map(world), LINES = { goal: [0.24, 0.33], gentle: [0.34, 0.43], physics: [0.46, 0.53], motors: [0.535, 0.6], room: [0.605, 0.665], wall: [0.67, 0.76] };
  scene("program", (stage, p, clock, section) => {
    const { view, linked } = stage, phone = stage.isPhone(), whole = 1 - ramp(p, 0.19, 0.24), solved = ramp(p, 0.77, 0.8);
    const on = Object.fromEntries(Object.entries(LINES).map(([id, [a, b]]) => [id, linked(id, during(p, a, b, 0.025))]));
    const up = phone ? 0 : 2;
    stage.camera({ azim: lerp(222, 198, p), elev: 22, dist: phone ? 11.5 : 17, target: [3, 2.9, 2.6 - up], clock });
    stage.ctx.globalAlpha = 1 - whole;
    room(stage, 1 + 0.8 * on.wall, on.room); goal(stage, target, on.goal);
    // Before the obstacle line is in play the plan is the straight one; then it has to go over.
    const bend = ramp(p, 0.67, 0.72), pts = plan.map((q, i) => mix(mix(begin, target, i / (plan.length - 1)), q, bend));
    if (on.goal > 0.02) pts.slice(0, -1).forEach((q) => { const far = Math.hypot(...q.map((v, i) => v - target[i])); view.line(Array.from({ length: 17 }, (_, i) => { const m = mix(q, target, i / 16); m[2] += far * 0.34 * Math.sin(Math.PI * i / 16); return m; }), { color: rgba(C.plum, 0.7 * on.goal), width: 1.3 }); });
    view.line(solved > 0.5 ? D.thick.fly.fine.map(world) : pts, { color: rgba(C.teal, 0.45 + 0.5 * Math.max(on.physics, solved)), width: 1.6 + on.physics, dash: on.physics > 0.5 || solved > 0.5 ? null : [4, 4] });
    if (on.physics > 0.05) pts.slice(1).forEach((q, i) => view.arrow(pts[i], mix(pts[i], q, 0.8), rgba(C.teal, on.physics), 2.4));
    const fly = solved && !still ? Math.min(34, (clock / 1000 * 9) % 48) : 0, body = solved > 0.5 ? pose(between(fixedX, fly)) : level(begin);
    drone(stage, body, clock, 1.5);
    const push = Math.max(on.gentle, on.motors);
    if (push > 0.02) [[1, 1], [-1, 1], [-1, -1], [1, -1]].forEach(([x, y], i) => {
      const foot = [body.p[0] + x * 0.32, body.p[1] + y * 0.32, body.p[2] + 0.1], wave = still ? 0 : Math.sin(clock / 500 + i * 1.6), high = on.motors > on.gentle ? 0.65 + 0.55 * wave : 0.55 + 0.12 * wave;
      const colour = on.motors > on.gentle ? C.amber : C.teal;
      view.arrow(foot, [foot[0], foot[1], foot[2] + high], rgba(colour, push), 2.6);
      if (on.motors > 0.1) view.line([foot, [foot[0], foot[1], foot[2] + 1.2]], { color: rgba(C.amber, 0.4 * on.motors), width: 6 });
      if (on.gentle > 0.1) view.line([[foot[0] - 0.12, foot[1], foot[2] + 0.55], [foot[0] + 0.12, foot[1], foot[2] + 0.55]], { color: rgba(C.ink, on.gentle), width: 1.4 });
    });
    name(stage, target, "target", C.plum, 1 - whole);
    stage.ctx.globalAlpha = 1;
    const panel = section.querySelector(".program"), any = Math.max(...Object.values(on));
    panel.style.setProperty("--whole", whole.toFixed(3)); panel.classList.toggle("is-zoomed", whole < 0.5);
    panel.querySelectorAll("[data-line]").forEach((node) => {
      const id = node.dataset.line;
      node.style.setProperty("--on", on[id].toFixed(2)); node.style.setProperty("--zoom", (1 - whole).toFixed(2)); node.style.setProperty("--show", (1 - 0.68 * any * (1 - on[id])).toFixed(2));
    });
  });

  // ---- The room from the side, and the landscape of distance to the target ----
  const T = [0.05, 0.25], A0 = [0.55, 0.25], THICK = D.course.wall.b, dist = (y, h) => Math.hypot(y - T[0], h - T[1]), blocked = (y, h) => Math.abs(y - 0.3) < THICK - 1e-6 && h < 0.45;
  const score = (y, h) => dist(y, h) + (blocked(y, h) ? 0.3 : 0);
  const trail = [A0, [0.3 + THICK + 0.012, 0.25]], knots = [[0.352, 0.25], [0.354, 0.36], [0.35, 0.455], [0.3, 0.5], [0.245, 0.465], [0.15, 0.345], T];
  const along = (list, t) => { const s = clamp(t) * (list.length - 1), i = Math.min(list.length - 2, Math.floor(s)); return mix(list[i], list[i + 1], s - i); };
  const over = knots.flatMap((b, i) => { const a = knots[i - 1] || b, c = knots[i + 1], d = knots[i + 2] || c; return !c ? [b] : Array.from({ length: 12 }, (_, n) => { const t = n / 12; return b.map((v, k) => 0.5 * (2 * v + (c[k] - a[k]) * t + (2 * a[k] - 5 * v + 4 * c[k] - d[k]) * t * t + (3 * v - a[k] - 3 * c[k] + d[k]) * t ** 3)); }); });
  const surface = (() => { // a still picture, drawn once per size
    let cache = null; const az = 0.5, tilt = 0.62;
    const place = (y, h, s) => { const a = (y - 0.3) * 5, b = (h - 0.3) * 5; return [-(a * Math.cos(az) - b * Math.sin(az)), -(a * Math.sin(az) + b * Math.cos(az)) * tilt - s * 2.6]; };
    return (w, h) => {
      const dpr = Math.min(devicePixelRatio || 1, 2), id = `${Math.round(w)}x${Math.round(h)}x${dpr}`; if (cache?.id === id) return cache;
      const k = Math.min(w / 4.5, h / 4.3), to = (y, z, s = score(y, z)) => { const q = place(y, z, s); return [w / 2 + q[0] * k, h * 0.7 + q[1] * k]; };
      const image = document.createElement("canvas"); image.width = w * dpr; image.height = h * dpr; const c = image.getContext("2d"); c.scale(dpr, dpr);
      const ys = [], N = 40; for (let i = 0; i <= N; i++) { const y = 0.6 * i / N; if (Math.abs(y - 0.3) > THICK + 0.004) ys.push(y); } [-1, 1].forEach((s) => ys.push(0.3 + s * THICK, 0.3 + s * (THICK - 0.0005))); ys.push(0.3); ys.sort((a, b) => a - b);
      const hs = []; for (let i = 0; i <= N; i++) { const z = 0.6 * i / N; if (Math.abs(z - 0.45) > 0.002) hs.push(z); } hs.push(0.449, 0.4505); hs.sort((a, b) => a - b);
      const quads = [];
      for (let i = 0; i < ys.length - 1; i++) for (let j = 0; j < hs.length - 1; j++) {
        const q = [[ys[i], hs[j]], [ys[i + 1], hs[j]], [ys[i + 1], hs[j + 1]], [ys[i], hs[j + 1]]], my = (ys[i] + ys[i + 1]) / 2, mh = (hs[j] + hs[j + 1]) / 2;
        const ridge = q.some((v) => blocked(...v)) && Math.abs(my - 0.3) <= THICK && mh < 0.4505, s = q.map((v) => score(...v));
        quads.push({ depth: my * Math.sin(az) + mh * Math.cos(az), pts: q.map((v, n) => to(...v, s[n])), mean: s.reduce((a, b) => a + b) / 4, ridge, face: Math.max(...s) - Math.min(...s) > 0.15 });
      }
      const low = [166, 187, 182], high = [236, 230, 218];
      quads.sort((a, b) => b.depth - a.depth).forEach((q) => {
        const tone = q.ridge ? (q.face ? [186, 146, 124] : [208, 173, 153]) : mix(low, high, clamp(q.mean / 0.55));
        c.beginPath(); q.pts.forEach((v, i) => i ? c.lineTo(...v) : c.moveTo(...v)); c.closePath(); c.fillStyle = c.strokeStyle = `rgb(${tone.map(Math.round)})`; c.lineWidth = 0.7; c.fill(); c.stroke();
      });
      c.strokeStyle = "rgba(44,49,54,.16)"; c.lineWidth = 0.8; // rings of equal distance, broken around the wall
      for (let r = 0.1; r < 0.6; r += 0.1) { c.beginPath(); let pen = false; for (let i = 0; i <= 160; i++) { const a = i / 160 * TAU, y = T[0] + r * Math.cos(a), z = T[1] + r * Math.sin(a), ok = y >= 0 && y <= 0.6 && z >= 0 && z <= 0.6 && !(Math.abs(y - 0.3) < 0.085 && z < 0.5); if (!ok) { pen = false; continue; } const s = to(y, z); pen ? c.lineTo(...s) : c.moveTo(...s); pen = true; } c.stroke(); }
      return (cache = { id, image, to });
    };
  })();
  scene("trap", (stage, p, clock, section) => {
    const { view, ctx, linked } = stage, phone = stage.isPhone(), open = ramp(p, 0.19, 0.27), W = view.w || 1, H = view.h || 1;
    stage.camera({ azim: 200, elev: 20, dist: 14, target: [3, 2.9, 2.6], clock: 0 }); // clears the canvas; this scene is drawn flat
    const spot = linked("spot", during(p, 0.02, 0.19)), tgt = linked("target", during(p, 0.24, 0.33)), ridge = linked("ridge", during(p, 0.33, 0.44)), ball = linked("ball", during(p, 0.47, 0.68)), way = linked("over", ramp(p, 0.72, 0.76));
    const w = view.w, h = view.h, left = phone ? 0 : w * 0.42, wide = w - left, big = Math.min(wide * 0.62, h * 0.62), small = Math.min(wide * 0.5, h * (phone ? 0.36 : 0.35)), size = lerp(big, small, open);
    const bx = left + (wide - size) / 2, by = lerp((h - big) / 2, phone ? 44 : h * 0.075, open), side = (y, z) => ({ x: bx + (0.6 - y) / 0.6 * size, y: by + (0.6 - z) / 0.6 * size });
    const path = (pts, colour, width, dash = []) => { ctx.strokeStyle = colour; ctx.lineWidth = width; ctx.setLineDash(dash); ctx.beginPath(); pts.forEach((q, i) => i ? ctx.lineTo(q.x, q.y) : ctx.moveTo(q.x, q.y)); ctx.stroke(); ctx.setLineDash([]); };
    const mark = (q, r, colour) => { ctx.beginPath(); ctx.arc(q.x, q.y, r, 0, TAU); ctx.fillStyle = colour; ctx.fill(); ctx.strokeStyle = PAPER; ctx.lineWidth = 1.5; ctx.stroke(); };
    const tag = (q, words, colour, dy = -13, alpha = 1) => { if (alpha < 0.03) return; const was = ctx.globalAlpha; ctx.globalAlpha = was * alpha; ctx.font = `600 12px ${S.SANS}`; ctx.textAlign = "center"; ctx.strokeStyle = "rgba(250,249,246,.92)"; ctx.lineWidth = 4; ctx.strokeText(words, q.x, q.y + dy); ctx.fillStyle = colour; ctx.fillText(words, q.x, q.y + dy); ctx.globalAlpha = was; };
    const rolling = clamp((p - 0.49) / 0.1), climb = ramp(p, 0.74, 0.92), idle = still ? 0 : clock / 1000, out = p > 0.69, rolls = p > 0.46;
    const here = p < 0.21 ? [0.44 + 0.08 * Math.sin(idle * 0.7), 0.3 + 0.17 * Math.sin(idle * 1.1 + 1)] : !rolls ? A0 : !out ? along(trail, rolling) : along(over, climb);
    // The room from the side.
    ctx.fillStyle = "rgba(77,98,124,.045)"; ctx.fillRect(bx, by, size, size); ctx.strokeStyle = C.faint; ctx.lineWidth = 1; ctx.strokeRect(bx, by, size, size);
    const a = side(0.3 + THICK, 0.45), b = side(0.3 - THICK, 0); ctx.fillStyle = rgba(C.alert, 0.55 + 0.45 * ridge); ctx.fillRect(a.x, a.y, b.x - a.x, b.y - a.y);
    if (p < 0.22) path([side(...here), side(...T)], rgba(C.plum, 0.8), 1.5, [4, 4]);
    if (rolls) path([side(...A0), side(...(!out ? here : trail[1]))], rgba(C.teal, 0.8), 2);
    if (out) path(Array.from({ length: 41 }, (_, i) => side(...along(over, climb * i / 40))), C.blue, 2.2 + way);
    mark(side(...T), 5 + 2 * tgt, C.plum); tag(side(...T), "target", C.plum, -12); mark(side(...here), 6 + 2 * spot, C.teal);
    if (p < 0.22) tag(side(...here), `${(dist(...here) * 100).toFixed(0)} cm to go`, C.teal, -14);
    // The same room as a landscape.
    faded(ctx, open, () => {
      const box = phone ? { x: 6, y: h * 0.47, w: w - 12, h: h * 0.53 } : { x: left, y: h * 0.42, w: wide, h: h * 0.57 }, pic = surface(box.w, box.h), to = (y, z, s) => { const q = pic.to(y, z, s); return { x: box.x + q[0], y: box.y + q[1] }; };
      ctx.drawImage(pic.image, box.x, box.y, box.w, box.h);
      const on = (pts) => pts.map((q) => to(q[0], q[1]));
      if (rolls) path(on(Array.from({ length: 21 }, (_, i) => along(trail, (!out ? rolling : 1) * i / 20))), C.teal, 2.2);
      if (out) path(on(Array.from({ length: 81 }, (_, i) => along(over, climb * i / 80))), C.blue, 2.2 + way);
      mark(to(...T), 5 + 2 * tgt, C.plum); tag(to(...T), "target", C.plum, 20);
      tag(to(0.3, 0.44), "wall", C.alert, -12, Math.max(ridge, 0.6));
      const q = to(...here); mark(q, 8 + 2 * ball, C.teal);
      if (rolling > 0.98 && !out) tag(q, "stuck", C.alert, 26); if (!rolls) tag(q, "start", C.teal, 24);
    });
    say(live(section, "trap"), `${(dist(...here) * 100).toFixed(0)} cm from the target`);
    say(live(section, "over"), `${(dist(...here) * 100).toFixed(0)} cm from the target. At the wall it was ${(dist(...trail[1]) * 100).toFixed(0)}, at the top ${(dist(0.3, 0.5) * 100).toFixed(0)}.`);
  });

  // ---- Explore, smooth, fly ----
  const drawn = (tree) => ({ nodes: tree.nodes.map(world), path: tree.path.map(world), parents: tree.parents });
  const tree = drawn(D.tree), thin = drawn(D.thin), exact = drawn(D.exact), tested = D.thin.seg.map(world);
  const grown = ({ view }, t, share, alpha) => { const n = Math.floor(clamp(share) * t.nodes.length); for (let i = 1; i < n; i++) if (t.parents[i] >= 0) view.line([t.nodes[t.parents[i]], t.nodes[i]], { color: rgba(C.blue, alpha), width: 0.9 }); };
  function flying(stage, run, step, clock, { colour, ahead = 1 } = {}) {
    const { view } = stage, path = run.fly.fine.slice(0, Math.floor(step * 10) + 1).map(world), next = run.fly.plans[Math.min(run.fly.plans.length - 1, Math.round(step))].map(world);
    if (path.length > 1) view.line(path, { color: colour, width: 2.6 });
    if (ahead > 0.02) { view.line(next, { color: rgba(C.amber, ahead), width: 2.6 }); next.forEach((q) => view.dot(q, 3 * ahead, C.amber, PAPER)); }
    drone(stage, between(run.fly.x, step), clock); return next;
  }
  scene("search", (stage, p, clock, section) => {
    const { view, linked } = stage;
    course(stage, p, clock, { from: 218, to: 196 });
    const look = linked("tree", during(p, 0.03, 0.24)), route = linked("route", during(p, 0.28, 0.44)), plan = linked("plan", during(p, 0.5, 0.64)), ahead = linked("ahead", during(p, 0.69, 0.9));
    room(stage, 1); goal(stage, target);
    grown(stage, tree, (p - 0.03) / 0.2, (0.24 + 0.2 * look) * (1 - 0.6 * ramp(p, 0.25, 0.3)) * (1 - ramp(p, 0.46, 0.52)));
    const found = ramp(p, 0.25, 0.29), made = ramp(p, 0.47, 0.5), gone = ramp(p, 0.66, 0.7);
    if (found > 0.02 && gone < 0.98) view.line(tree.path, { color: rgba(C.blue, found * (1 - 0.6 * made) * (1 - gone)), width: 2.6 + route });
    if (made > 0.02) view.line(morph(D.thick.log, clamp((p - 0.49) / 0.09) * (D.thick.log.length - 1)), { color: rgba(C.teal, made * lerp(0.95, 0.35, gone)), width: lerp(2.2 + plan, 1.4, gone) });
    const step = key([[0.7, 0], [0.97, 40]])(p), show = gone * (1 - ramp(p, 0.93, 0.96)), next = flying(stage, D.thick, step, clock, { colour: C.ink, ahead: show * (0.75 + 0.25 * ahead) });
    if (show > 0.02 && step < 18) name(stage, next.at(-1), "one second ahead", AMBER, show, -14);
    name(stage, target, "target", C.plum); say(live(section, "fly"), step >= 35 ? "At the target, holding still." : `${(step / 10).toFixed(1)} s in`);
  });

  // ---- A wall thinner than the gap between two checks ----
  const slip = tested.findIndex((q, i) => i < tested.length - 1 && (q[1] - wallY) * (tested[i + 1][1] - wallY) < 0);
  scene("thin", (stage, p, clock, section) => {
    const { view, linked } = stage, phone = stage.isPhone(), close = key([[0.15, 0], [0.22, 1], [0.35, 1], [0.41, 0]])(p), halt = key([[0.39, 0], [0.45, 1], [0.56, 1], [0.61, 0]])(p), second = p > 0.6, mid = mix(tested[slip], tested[slip + 1], 0.5);
    if (halt > 0) stage.camera({ azim: lerp(205, 203, halt), elev: lerp(20, 16, halt), dist: lerp(phone ? 11.5 : 14, phone ? 8 : 7, halt), target: mix([3, 2.9, 2.6], [2.7, 3, 2.7], halt), clock });
    else course(stage, p, clock, { from: p < 0.5 ? 214 : 212, to: 196, near: close, at: mid });
    const wall = linked("wall", during(p, 0.04, 0.16)), sample = linked("sample", during(p, 0.22, 0.38)), stop = linked("stop", during(p, 0.47, 0.58)), whole = linked("exact", during(p, 0.62, 0.78));
    room(stage, 1 + 0.6 * Math.max(wall, stop), 0, { b: lerp(wallB, thinB, ramp(p, 0, 0.1)), patch: mid, near: close }); goal(stage, target);
    const line = ramp(p, 0.15, 0.18) * (1 - ramp(p, 0.59, 0.62));
    if (line > 0.02) view.line(close > 0.1 ? tested : thin.path, { color: rgba(C.blue, line * (halt > 0.5 ? 0.35 : 0.9)), width: 2.4 });
    if (close > 0.1) { tested.forEach((q) => view.dot(q, (3.6 + 0.8 * sample) * close, C.amber, PAPER)); sides(stage, tested[slip], tested[slip + 1], "safe", "safe", AMBER, close); name(stage, [mid[0], wallY, mid[2] + 0.26], "wall", C.alert, close, -12); }
    if (!second) {
      const step = key([[0.4, 0], [0.52, 30], [0.58, 45]])(p);
      if (close < 0.5) flying(stage, D.real, step, clock, { colour: C.ink, ahead: halt });
      name(stage, world(D.real.fly.x.at(-1)), "stuck here", C.alert, ramp(p, 0.5, 0.53) * (1 - ramp(p, 0.58, 0.6)), 46);
      say(live(section, "real"), `${cm(gap(world(between(D.real.fly.x, step)), target), 0)} from the target`);
    } else {
      grown(stage, exact, (p - 0.61) / 0.1, 0.32 * (1 - 0.8 * ramp(p, 0.78, 0.82)));
      const found = ramp(p, 0.7, 0.74); if (found > 0.02) view.line(exact.path, { color: rgba(C.blue, found * (1 - 0.7 * ramp(p, 0.8, 0.84))), width: 2.6 + whole });
      const step = key([[0.82, 0], [0.97, 40]])(p); flying(stage, D.fixed, step, clock, { colour: C.ink, ahead: ramp(p, 0.81, 0.83) * (1 - ramp(p, 0.93, 0.96)) });
      say(live(section, "fixed"), step >= 33 ? "At the target in 3.3 s, without touching the wall." : `${(step / 10).toFixed(1)} s in`);
    }
    if (close < 0.5) name(stage, target, "target", C.plum);
  });

  // ---- A heavier quadrotor, and the number that learns it ----
  const H = D.hover, at = (list, t) => { const i = clamp(Math.floor(t), 0, list.length - 2); return lerp(list[i], list[i + 1], clamp(t - i)); };
  scene("surprise", (stage, p, clock, section) => {
    const { view, ctx, linked } = stage, phone = stage.isPhone(), learning = p > 0.585;
    // Scroll drives time: 0–6 s without the estimate, then 0–8 s with it, starting from the sag.
    const tOff = key([[0.17, 0], [0.3, 60], [1, 60]])(p), tOn = key([[0.585, 0], [0.79, 34], [0.96, 80]])(p);
    const sag = at(H.off, tOff) * 100, low = learning ? lerp(sag, at(H.learnt, tOn) * 100, 1) : sag, d = learning ? at(H.ld, tOn) : 0, z = 3.2, real = [3, 3, z - low * 0.14], zoom = during(p, 0.38, 0.57, 0.04);
    stage.camera({ azim: 205, elev: 9, dist: lerp(phone ? 7 : 6.6, phone ? 5.6 : 5.2, zoom), target: [3, 3, phone ? 2.6 : 2.05], clock });
    const hR = linked("real", Math.max(during(p, 0.02, 0.16), zoom)), ghost = linked("ghost", Math.max(during(p, 0.04, 0.16), zoom)), lowOn = linked("low", during(p, 0.2, 0.37)), gapOn = linked("gap", zoom), dOn = linked("d", during(p, 0.6, 0.8)), aim = linked("target", ramp(p, 0.84, 0.87));
    view.line([[3, 1.6, z], [3, 4.4, z]], { color: C.plum, width: 1.4 + aim, dash: [5, 4] }); stage.text([3, 1.6, z], "target height", { color: C.plum, weight: 600, dy: -8, align: "center", alpha: ramp(p, 0.17, 0.2) });
    // What the model expects next: back up to the line (stage 3), or a step above where it really goes (stage 4).
    const hopeful = during(p, 0.29, 0.37), loop = still ? 1 : (clock / 1600) % 1.25, rise = Math.min(1, loop);
    const expect = p < 0.17 ? [3, 1.75, z] : zoom > 0.02 ? [3, 3, real[2] + 0.5 * zoom] : [3, 3, lerp(real[2], z, rise)], ghostOn = p < 0.17 ? ramp(p, 0, 0.02) * (1 - ramp(p, 0.15, 0.17)) : Math.max(hopeful * (loop > 1 ? 0.35 : 1), zoom);
    if (ghostOn > 0.02) { faded(ctx, 0.32 * ghostOn, () => drone(stage, level(expect), clock, 1.5)); stage.text([expect[0], expect[1] - (p < 0.17 ? 0 : 0.5), expect[2]], p < 0.17 ? "the model" : "model says", { color: C.teal, weight: 600, dy: p < 0.17 ? 46 : -14, align: "center", alpha: ghostOn }); }
    if (p < 0.17) stage.text([3, 3, z], "the real one: +10%", { color: C.ink, weight: 600, dy: 46, align: "center", alpha: ghostOn });
    drone(stage, level(real), clock, 1.5);
    if (lowOn > 0.02) { const a = [3, 4, z], b = [3, 4, real[2]]; view.arrow(a, b, rgba(C.alert, lowOn), 2.4); stage.text(b, `${cm(low)} low`, { color: C.alert, weight: 600, dy: 18, align: "center", alpha: lowOn }); }
    if (gapOn > 0.02) { const a = [3, 3.75, expect[2]], b = [3, 3.75, real[2]]; view.arrow(a, b, rgba(C.alert, gapOn), 3); stage.text(mix(a, b, 0.5), "gap", { color: C.alert, weight: 600, dx: -8, dy: 4, align: "right", alpha: gapOn }); stage.text([3, 2.5, real[2]], "really here", { color: C.ink, weight: 600, dy: 30, align: "center", alpha: gapOn }); }
    if (learning && p < 0.83) { const push = d / 0.981; view.arrow([3, 3, real[2] - 0.15], [3, 3, real[2] - 0.15 - 0.95 * push], rgba(C.alert, 0.9), 3 + dOn); stage.text([3, 3, real[2] - 0.15 - 0.95 * push], "pull", { color: C.alert, weight: 600, dy: 16, align: "center", alpha: push }); }
    // Beneath: height below target over time, and d itself.
    const gx = phone ? 66 : view.w * 0.47, gw = view.w - gx - (phone ? 20 : view.w * 0.07), gh = view.h * (phone ? 0.2 : 0.17), gy = view.h * (phone ? 0.74 : 0.72), show = ramp(p, 0.17, 0.21);
    faded(ctx, show, () => {
      const total = 140, X = (t) => gx + gw * t / total, Y = (v) => gy + gh * v / 11; ctx.font = `400 11px ${S.SANS}`; ctx.textAlign = "right"; ctx.lineWidth = 1;
      const rule = (y, colour, words, dash = []) => { ctx.strokeStyle = colour; ctx.setLineDash(dash); ctx.beginPath(); ctx.moveTo(gx, y); ctx.lineTo(gx + gw, y); ctx.stroke(); ctx.setLineDash([]); ctx.fillStyle = C.soft; ctx.fillText(words, gx - 7, y + 4); };
      rule(Y(0), C.plum, "target", [5, 4]); rule(Y(10), C.grid, "10 cm low");
      const trace = (list, from, upto, colour) => { ctx.strokeStyle = colour; ctx.lineWidth = 2.2; ctx.beginPath(); for (let t = 0; t <= upto; t += 0.5) { const q = [X(from + t), Y(at(list, t) * 100)]; t ? ctx.lineTo(...q) : ctx.moveTo(...q); } ctx.stroke(); };
      trace(H.off, 0, tOff, C.ink); if (learning) trace(H.learnt, 60, tOn, C.teal);
      if (p > 0.575) { ctx.strokeStyle = C.faint; ctx.lineWidth = 1; ctx.setLineDash([2, 3]); ctx.beginPath(); ctx.moveTo(X(60), Y(-0.6)); ctx.lineTo(X(60), Y(10)); ctx.stroke(); ctx.setLineDash([]); ctx.textAlign = "left"; ctx.fillStyle = C.soft; ctx.fillText("starts learning", X(60) + 6, Y(0) - 8); }
      if (learning) { const dy = Y(12.6), bar = gw * 80 / total; ctx.fillStyle = C.grid; ctx.fillRect(X(60), dy, bar, 7); ctx.fillStyle = C.alert; ctx.fillRect(X(60), dy, bar * clamp(d / 0.981), 7); ctx.textAlign = "right"; ctx.fillText("pull it has learnt", X(60) - 7, dy + 8); }
      const head = learning ? [X(60 + tOn), Y(low)] : [X(tOff), Y(low)]; ctx.beginPath(); ctx.arc(...head, 5, 0, TAU); ctx.fillStyle = learning ? C.teal : C.ink; ctx.fill(); ctx.strokeStyle = PAPER; ctx.lineWidth = 1.5; ctx.stroke();
    });
    say(live(section, "low"), `${(tOff / 10).toFixed(1)} s: ${cm(low)} below the target`); say(live(section, "d"), `${Math.round(d / 9.81 * 100)}% extra weight found, ${cm(low)} below the target`);
  });

  // Mark the section being read.
  const links = [...document.querySelectorAll(".rail a")];
  const watch = new IntersectionObserver((seen) => seen.forEach((e) => { if (e.isIntersecting) links.forEach((a) => a.hash === `#${e.target.id}` ? a.setAttribute("aria-current", "true") : a.removeAttribute("aria-current")); }), { rootMargin: "-50% 0px -50% 0px" });
  links.forEach((a) => { const s = document.querySelector(a.hash); if (s) watch.observe(s); });
})();
