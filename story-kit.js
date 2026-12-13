// Shared machinery for the scroll-driven scenes: keyframes, captions, camera and quadrotor model.
// A scene is <section class="scroll-scene"> with a pinned .scroll-stage inside it.
(() => {
  "use strict";
  const S = window.Scene3D;
  if (!S) return;
  const C = S.colours;
  const still = matchMedia("(prefers-reduced-motion: reduce)").matches;
  const clamp = (v, lo = 0, hi = 1) => Math.max(lo, Math.min(hi, v));
  const smooth = (v) => v * v * (3 - 2 * v);
  const lerp = (a, b, k) => a + (b - a) * k;
  const add = (a, b, k = 1) => a.map((v, i) => v + b[i] * k);

  // Value of a keyframed quantity at scroll position p.
  const key = (frames) => (p) => {
    const n = frames.findIndex((f) => f[0] > p);
    if (n === 0) return frames[0][1];
    if (n < 0) return frames[frames.length - 1][1];
    const [p0, v0] = frames[n - 1], [p1, v1] = frames[n];
    return lerp(v0, v1, smooth((p - p0) / (p1 - p0)));
  };

  // Scroll position through a pinned section, lightly smoothed, plus its captions.
  // With reduced motion the scene steps between the middles of its captions.
  function onScroll(section, draw, isVisible) {
    const captions = [...section.querySelectorAll("[data-from]")].map((node) => ({ node, from: Number(node.dataset.from), to: Number(node.dataset.to) }));
    const wanted = () => {
      const p = clamp(-section.getBoundingClientRect().top / Math.max(1, section.offsetHeight - window.innerHeight));
      if (!still) return p;
      const { from, to } = captions.find((c) => p <= c.to) || captions[captions.length - 1];
      return from <= 0 ? 0 : to >= 1 ? 1 : (from + to) / 2;
    };
    let position = wanted(), before = performance.now();
    function tick(clock) {
      const dt = Math.min(60, clock - before); before = clock;
      if (isVisible()) {
        const step = (wanted() - position) * (still ? 1 : 1 - Math.exp(-dt / 110));
        position += step;
        captions.forEach(({ node, from, to }) => {
          const edge = 0.025, p = position;
          const a = Math.min(from <= 0 ? 1 : clamp((p - from) / edge), to >= 1 ? 1 : clamp((to - p) / edge));
          node.style.opacity = a; node.style.transform = `translateY(${(1 - a) * (p < from + edge ? 14 : -14)}px)`;
          node.classList.toggle("is-current", a > 0.5);
        });
        draw(position, clock, step);
      }
      requestAnimationFrame(tick);
    }
    requestAnimationFrame(tick);
  }

  // ---- Illustrative quadrotor built from convex solids, in body axes (metres). ----
  const solid = (faces, colour, centre) => ({ colour, faces: faces.map((f) => {
    const u = add(f[1], f[0], -1), v = add(f[2], f[0], -1);
    let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    const size = Math.hypot(...n) || 1, mid = f.reduce((a, q) => add(a, q, 1 / f.length), [0, 0, 0]);
    n = n.map((x) => x / size);
    if (n.reduce((t, x, i) => t + x * (mid[i] - centre[i]), 0) < 0) { n = n.map((x) => -x); f = [...f].reverse(); }
    return { points: f, normal: n, mid };
  }) });
  const extrude = (ring, shift, colour) => {
    const far = ring.map((q) => add(q, shift));
    const centre = [...ring, ...far].reduce((a, q) => add(a, q, 0.5 / ring.length), [0, 0, 0]);
    return solid([ring, far, ...ring.map((q, i) => { const j = (i + 1) % ring.length; return [q, ring[j], far[j], far[i]]; })], colour, centre);
  };
  const box = ([x, y, z], [l, w, h], colour, yaw = 0) => {
    const c = Math.cos(yaw), s = Math.sin(yaw);
    return extrude([[-l, -w], [l, -w], [l, w], [-l, w]].map(([a, b]) => [x + (a * c - b * s) / 2, y + (a * s + b * c) / 2, z - h / 2]), [0, 0, h], colour);
  };
  const disc = ([x, y, z], r, h, colour, n = 16, turn = 0) =>
    extrude(Array.from({ length: n }, (_, i) => [x + r * Math.cos(turn + i / n * 2 * Math.PI), y + r * Math.sin(turn + i / n * 2 * Math.PI), z]), [0, 0, h], colour);
  const barrel = ([x, y, z], r, l, colour, n = 14) =>
    extrude(Array.from({ length: n }, (_, i) => [x, y + r * Math.cos(i / n * 2 * Math.PI), z + r * Math.sin(i / n * 2 * Math.PI)]), [l, 0, 0], colour);

  const PAPER = "#ECE6D9", SHADE = "#CFC8B8", METAL = "#8B9092", DARK = "#4B5258";
  const REACH = 0.21, corners = [[1, 1], [-1, 1], [-1, -1], [1, -1]].map(([x, y]) => [x * REACH, y * REACH, 0]);
  const arm = (c) => box([c[0] * 0.58, c[1] * 0.58, 0], [0.25, 0.026, 0.016], PAPER, Math.atan2(c[1], c[0]));
  // Parts are painted bottom to top; `away` is the exploded offset, `name` sits at `at`.
  const parts = [
    { id: "battery", away: [0, 0, -0.26], at: [0, -0.05, -0.04], name: "battery", side: 1, solids: [box([0, 0, -0.035], [0.15, 0.07, 0.036], DARK), box([0.04, 0, -0.035], [0.02, 0.074, 0.04], SHADE)] },
    { id: "frame", away: [0, 0, 0], at: [-REACH, -REACH, 0], name: "frame", side: -1, solids: [...corners.map(arm), disc([0, 0, -0.01], 0.095, 0.014, PAPER, 8, Math.PI / 8)] },
    { id: "motors", away: [0, 0, 0.08], spread: 0.35, solids: corners.map((c) => ({ ...disc([c[0], c[1], 0.01], 0.021, 0.034, METAL, 12), corner: c })) },
    { id: "camera", away: [0.24, 0, 0.02], at: [0.12, 0, 0.04], name: "camera", side: 1, solids: [box([0.105, 0, 0.018], [0.03, 0.05, 0.042], C.teal), barrel([0.12, 0, 0.018], 0.015, 0.022, DARK)] },
    { id: "imu", away: [0, 0, 0.17], at: [0, -0.025, 0.02], name: "IMU", side: 1, solids: [box([0, 0, 0.018], [0.052, 0.052, 0.016], C.plum), box([0, 0, 0.028], [0.022, 0.022, 0.005], "#E2D9DE")] },
    { id: "computer", away: [0, 0, 0.33], at: [0, -0.05, 0.05], name: "computer: runs the estimator", side: 1, solids: [box([0, 0, 0.042], [0.115, 0.085, 0.007], "#C3CCC3"), box([0.01, 0, 0.05], [0.034, 0.034, 0.008], DARK), box([-0.036, 0.018, 0.048], [0.018, 0.026, 0.006], METAL)] },
    { id: "cover", away: [0, 0, 0.5], at: [-0.06, 0.06, 0.07], name: "top plate", side: -1, solids: [disc([0, 0, 0.064], 0.085, 0.008, PAPER, 8, Math.PI / 8)] },
    { id: "props", away: [0, 0, 0.17], spread: 0.35, at: [REACH * 1.35, -REACH * 1.35 - 0.07, 0.05], name: "rotors", side: 1, solids: [] }
  ];
  const channels = (hex) => [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16));
  const PAGE = channels("#FAF9F6"), LIGHT = [-0.35, -0.5, 0.79];
  const tone = (hex, light, fade) => `rgb(${channels(hex).map((v, i) => Math.round(lerp(lerp(v * light, 255, light > 1 ? 0.12 : 0), PAGE[i], fade))).join(",")})`;
  const turn = (R, b) => R.map((row) => row[0] * b[0] + row[1] * b[1] + row[2] * b[2]);


  function createStage(section, draw) {
    const canvas = section.querySelector("canvas");
    // Scroll sets the camera; dragging adds an offset that scrolling undoes.
    const user = { azim: 0, elev: 0 };
    const rig = {
      presets: {}, initial: null, listeners: new Set(), views: [1], tour: false, followMix: 0,
      azim: 0, elev: 0, dist: 1, target: [0, 0, 0], pan: [0, 0, 0],
      orbit: (dx, dy) => { user.azim -= dx * 0.0075; user.elev = clamp(user.elev + dy * 0.0065, -0.5, 1); },
      zoom() {}, shift() {}, select() {}, setTour() {}
    };
    // The scene never captures the wheel: here the wheel is the story control.
    canvas.addEventListener("wheel", (e) => e.stopImmediatePropagation());
    const view = S.createView(canvas, rig), ctx = view.ctx;

    // Angles in degrees. The subject sits right of the caption; on phones the canvas is above it.
    function camera({ azim, elev, dist, target, clock = 0 }) {
      const phone = canvas.clientWidth <= 780;
      rig.azim = azim * Math.PI / 180 + user.azim + (still ? 0 : Math.sin(clock / 5200) * 0.045);
      rig.elev = clamp(elev * Math.PI / 180 + user.elev, 0.08, 1.55);
      rig.dist = dist; rig.target = target;
      const focal = Math.min(canvas.clientWidth * 0.64, canvas.clientHeight) * 1.15, move = phone ? 0 : -canvas.clientWidth * 0.14;
      rig.pan = [-Math.sin(rig.azim), Math.cos(rig.azim), 0].map((v) => v * move * rig.dist / focal);
      view.begin();
    }

    function drawModel(pose, scale, explode, focus, spin) {
      const at = (b) => S.bodyToWorld(pose, b.map((v) => v * scale));
      const eyeward = [Math.cos(rig.elev) * Math.cos(rig.azim), Math.cos(rig.elev) * Math.sin(rig.azim), Math.sin(rig.elev)];
      const eye = add(rig.target.map((v, i) => v + rig.pan[i]), eyeward, rig.dist);
      const px = view.scaleAt(pose.p) * scale;
      const fadeOf = (id) => focus.amount * (focus.id === id ? 0 : 0.72);

      if (explode > 0.02) {
        view.line([at([0, 0, -0.26 * explode - 0.03]), at([0, 0, 0.5 * explode + 0.06])], { color: S.rgba(C.ink, 0.3 * explode), dash: [2, 4] });
        view.line([at([0.06, 0, 0.018]), at([0.1 + 0.24 * explode, 0, 0.018 + 0.02 * explode])], { color: S.rgba(C.ink, 0.35 * explode), dash: [2, 4] });
        corners.forEach((c) => view.line([at(c), at([c[0] * (1 + 0.35 * explode), c[1] * (1 + 0.35 * explode), 0.17 * explode + 0.05])], { color: S.rgba(C.ink, 0.3 * explode), dash: [2, 4] }));
      }
      parts.forEach((part) => {
        const lift = part.away.map((v) => v * explode), fade = fadeOf(part.id);
        part.solids
          .map((s) => ({ s, far: Math.hypot(...add(at(add(add(s.faces[0].mid, lift), s.corner || [0, 0, 0], (part.spread || 0) * explode)), eye, -1)) }))
          .sort((a, b) => b.far - a.far)
          .forEach(({ s }) => s.faces.forEach((f) => {
            const off = s.corner ? add(lift, s.corner, part.spread * explode) : lift;
            const n = turn(pose.R, f.normal), mid = at(add(f.mid, off));
            if (n.reduce((t, v, i) => t + v * (eye[i] - mid[i]), 0) <= 0) return;
            const q = f.points.map((b) => view.project(at(add(b, off))));
            if (!q.every(Boolean)) return;
            const light = 0.84 + 0.22 * n.reduce((t, v, i) => t + v * LIGHT[i], 0);
            ctx.beginPath(); q.forEach((a, i) => i ? ctx.lineTo(a.x, a.y) : ctx.moveTo(a.x, a.y)); ctx.closePath();
            ctx.fillStyle = tone(s.colour, light, fade); ctx.fill();
            ctx.strokeStyle = tone(C.ink, 1, 0.12 + fade * 0.85); ctx.lineWidth = clamp(px / 420, 0.5, 1.1); ctx.stroke();
          }));
        if (part.id === "props") corners.forEach((c, i) => {
          const centre = add(add([c[0], c[1], 0.05], lift), c, part.spread * explode), r = 0.118;
          const ring = Array.from({ length: 36 }, (_, n) => at(add(centre, [r * Math.cos(n / 18 * Math.PI), r * Math.sin(n / 18 * Math.PI), 0])));
          const strength = 1 - fade;
          view.fill(ring, S.rgba(C.soft, 0.07 * strength));
          view.line(ring, { color: S.rgba(C.ink, 0.55 * strength), width: 1, close: true });
          const a = spin * (i % 2 ? 1 : -1) + i * 0.8, u = [Math.cos(a), Math.sin(a)], w = [-u[1] * 0.011, u[0] * 0.011];
          [1, -1].forEach((side) => {
            const blade = [[0.01, 0.4], [0.05, 1.1], [r, 0.5], [r, -0.5], [0.05, -0.9], [0.01, -0.4]]
              .map(([d, k]) => at(add(centre, [side * d * u[0] + k * w[0], side * d * u[1] + k * w[1], 0])));
            view.fill(blade, S.rgba(C.ink, 0.6 * strength));
          });
          view.dot(at(centre), clamp(px * 0.009, 1, 5), S.rgba(C.ink, 0.8 * strength));
        });
      });
      return { at, offset: (id) => parts.find((p) => p.id === id).away.map((v) => v * explode) };
    }

    function text(p, words, { color = C.ink, alpha = 1, dx = 0, dy = 0, align = "left", leader = false, weight = 400 } = {}) {
      const s = view.project(p); if (!s || alpha < 0.03) return;
      ctx.save(); ctx.globalAlpha = alpha; ctx.font = `${weight} 12px ${S.SANS}`; ctx.textAlign = align;
      const width = ctx.measureText(words).width, gap = align === "left" ? 6 : align === "right" ? -6 : 0;
      let x = s.x + dx; const y = s.y + dy;
      const left = align === "left" ? x + gap : align === "right" ? x + gap - width : x - width / 2;
      x += clamp(left, 6, Math.max(6, view.w - width - 6)) - left;
      if (leader) {
        ctx.strokeStyle = color; ctx.lineWidth = 0.9; ctx.beginPath(); ctx.moveTo(s.x, s.y); ctx.lineTo(x, y - 4); ctx.stroke();
        ctx.fillStyle = color; ctx.beginPath(); ctx.arc(s.x, s.y, 2, 0, 7); ctx.fill();
      }
      ctx.strokeStyle = "rgba(250,249,246,.92)"; ctx.lineWidth = 4; ctx.strokeText(words, x + gap, y);
      ctx.fillStyle = color; ctx.fillText(words, x + gap, y); ctx.restore();
    }

    // Caption words tied to the picture: <b data-link="imu">. The scene says how strongly each is
    // in play; pointing at the word brings it up at any time. The same number drives both sides.
    const words = {};
    section.querySelectorAll("[data-link]").forEach((node) => {
      const word = (words[node.dataset.link] ||= { nodes: [], over: false, hover: 0 });
      word.nodes.push(node);
      node.addEventListener("pointerenter", () => { word.over = true; }); node.addEventListener("pointerleave", () => { word.over = false; });
    });
    const linked = (id, scripted = 0) => {
      const word = words[id]; if (!word) return scripted;
      word.hover += ((word.over ? 1 : 0) - word.hover) * (still ? 1 : 0.14);
      const on = Math.max(clamp(scripted), word.hover < 0.01 ? 0 : word.hover), shown = on.toFixed(2);
      if (shown !== word.shown) { word.shown = shown; word.nodes.forEach((n) => n.style.setProperty("--on", shown)); }
      return on;
    };

    const stage = { view, ctx, rig, camera, drawModel, text, linked, isPhone: () => canvas.clientWidth <= 780 };
    onScroll(section, (p, clock, step) => {
      if (canvas.clientWidth < 50) return; // hidden or not laid out yet
      const settle = Math.exp(-Math.abs(step) * 40); user.azim *= settle; user.elev *= settle;
      draw(stage, p, clock);
    }, () => view.visible);
    return stage;
  }

  // Run a drawing step at partial opacity.
  const faded = (ctx, alpha, fn) => { if (alpha < 0.02) return; ctx.save(); ctx.globalAlpha = alpha; fn(); ctx.restore(); };
  const spinAt = (clock) => still ? 0.6 : clock / 1000 * 5;
  window.StoryKit = { key, clamp, lerp, add, turn, parts, still, onScroll, createStage, faded, spinAt };
})();
