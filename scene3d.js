// Small dependency-free 3D sketch engine: an orbit/pan/zoom camera over a 2D canvas.
// World frame: x forward, y left, z up (metres). Exposes window.Scene3D.
(() => {
  "use strict";

  const SANS = '-apple-system, BlinkMacSystemFont, "Inter", "Helvetica Neue", sans-serif';
  const MONO = '"SF Mono", ui-monospace, Menlo, Consolas, monospace';
  const C = {
    ink: "#2C3136", soft: "#5F656A", faint: "#9A9E9F", grid: "#E8E5DD", post: "#CFCDC6",
    teal: "#4A6D6C", alert: "#9C6148", plum: "#75596C", blue: "#4D627C", amber: "#B08D57"
  };
  const rgba = (hex, a) => `rgba(${[1, 3, 5].map(i => parseInt(hex.slice(i, i + 2), 16)).join(", ")}, ${a})`;
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const DEG = Math.PI / 180;

  // ---- Monocular camera used by both studies (640×480 pinhole, z_C forward). ----
  // Intrinsics match OPTIMIZATION_DATA.image. The body-to-camera transform was recovered
  // from the recorded feature tracks, landmark map and true poses (median residual 0.2 px).
  const CAM = {
    w: 640, h: 480, fx: 278.667, fy: 278.490, cx: 319.752, cy: 241.969,
    R: [[-0.0281, -0.9996, -0.0001], [0.0146, -0.0003, -0.9999], [0.9995, -0.0281, 0.0146]],
    t: [0.021, -0.002, 0.016]
  };
  // Body-frame point that projects to pixel (u, v) at camera depth d.
  function pixelToBody(u, v, d) {
    const c = [(u - CAM.cx) / CAM.fx * d - CAM.t[0], (v - CAM.cy) / CAM.fy * d - CAM.t[1], d - CAM.t[2]];
    return [0, 1, 2].map(j => CAM.R[0][j] * c[0] + CAM.R[1][j] * c[1] + CAM.R[2][j] * c[2]);
  }
  const bodyToWorld = (pose, b) => pose.R.map((row, i) => pose.p[i] + row[0] * b[0] + row[1] * b[1] + row[2] * b[2]);
  function quatToRot(q) {
    const n = Math.hypot(...q) || 1, [x, y, z, w] = q.map(v => v / n);
    return [
      [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]
    ];
  }

  // ---- Orbit rig: may be shared by several views so paired scenes turn together. ----
  // preset: {azim, elev (degrees), dist, target: [x,y,z]} or {…, follow: true}
  // Until someone takes control, the rig slowly tours its presets.
  function createRig(presets, initial, { tour = true } = {}) {
    const rig = { presets, initial, listeners: new Set(), views: [], tour: false };
    const HOLD = 8000, GLIDE = 4000;
    const names = Object.keys(presets);
    let glide = null, held = 0, previous = null;
    rig.changed = () => rig.listeners.forEach(fn => fn());

    // followMix blends the look-at point between a fixed target (0) and the vehicle (1).
    const goal = name => {
      const p = presets[name];
      return { azim: p.azim * DEG, elev: p.elev * DEG, dist: p.dist, followMix: p.follow ? 1 : 0, target: p.target || rig.target || [0, 0, 0], pan: [0, 0, 0] };
    };
    const glideTo = (name, duration) => {
      const to = goal(name), from = {};
      if (rig.followMix === 1) rig.target = [...to.target];
      Object.keys(to).forEach(k => { from[k] = Array.isArray(rig[k]) ? [...rig[k]] : rig[k]; });
      to.azim = from.azim + Math.atan2(Math.sin(to.azim - from.azim), Math.cos(to.azim - from.azim));
      glide = { from, to, duration, t: 0 }; rig.preset = name; held = 0; rig.changed();
    };
    const step = now => {
      const dt = previous === null ? 0 : Math.min(50, now - previous); previous = now;
      if (glide) {
        glide.t = Math.min(1, glide.t + dt / glide.duration);
        const e = glide.t * glide.t * glide.t * (glide.t * (glide.t * 6 - 15) + 10), { from, to } = glide;
        ["azim", "elev", "followMix"].forEach(k => { rig[k] = from[k] + (to[k] - from[k]) * e; });
        rig.dist = from.dist * (to.dist / from.dist) ** e;
        ["target", "pan"].forEach(k => { rig[k] = from[k].map((v, i) => v + (to[k][i] - v) * e); });
        if (glide.t === 1) glide = null;
        rig.changed();
      } else if (rig.tour && rig.views.some(v => v.visible) && !rig.views.some(v => v.pointer)) {
        held += dt;
        if (held > HOLD) glideTo(names[(names.indexOf(rig.preset) + 1) % names.length], GLIDE);
      }
      requestAnimationFrame(step);
    };
    // Any manual camera control ends the tour; the Auto button restarts it.
    const takeOver = () => { glide = null; rig.tour = false; };
    rig.select = name => { rig.tour = false; glideTo(name, 900); };
    rig.setTour = on => { rig.tour = on; held = on ? HOLD : 0; rig.changed(); };
    rig.orbit = (dx, dy) => {
      takeOver();
      rig.azim -= dx * 0.0075;
      rig.elev = clamp(rig.elev + dy * 0.0065, -15 * DEG, 89.9 * DEG);
      if (rig.followMix < 1) rig.preset = null;
      rig.changed();
    };
    rig.zoom = f => { takeOver(); rig.dist = clamp(rig.dist * f, 1.5, 90); rig.changed(); };
    rig.shift = move => { takeOver(); rig.pan = rig.pan.map((v, i) => v + move[i]); rig.preset = null; rig.changed(); };
    Object.assign(rig, goal(initial), { preset: initial, tour: tour && !matchMedia("(prefers-reduced-motion: reduce)").matches });
    requestAnimationFrame(step);
    return rig;
  }

  function createView(canvas, rig) {
    const ctx = canvas.getContext("2d");
    const view = { canvas, ctx, rig, w: 1, h: 1, pointer: null, dirty: true, visible: true, followAt: null, onHover: null, onPick: null };
    let basis, eye, focal, cx, cy;
    const NEAR = 0.15;

    view.begin = follow => {
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const box = canvas.getBoundingClientRect();
      const W = Math.max(1, Math.round(box.width * dpr)), H = Math.max(1, Math.round(box.height * dpr));
      if (canvas.width !== W || canvas.height !== H) { canvas.width = W; canvas.height = H; }
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      view.w = box.width; view.h = box.height;
      ctx.clearRect(0, 0, view.w, view.h);
      ctx.lineJoin = ctx.lineCap = "round";
      ctx.textBaseline = "alphabetic";

      if (follow) {
        const f = view.followAt, jump = !f || Math.hypot(...f.map((v, i) => v - follow[i])) > 1.5;
        view.followAt = jump ? [...follow] : f.map((v, i) => v + (follow[i] - v) * 0.12);
      }
      const base = view.followAt ? rig.target.map((v, i) => v + (view.followAt[i] - v) * rig.followMix) : rig.target;
      const tgt = base.map((v, i) => v + rig.pan[i]);
      const ca = Math.cos(rig.azim), sa = Math.sin(rig.azim), ce = Math.cos(rig.elev), se = Math.sin(rig.elev);
      eye = [tgt[0] + rig.dist * ce * ca, tgt[1] + rig.dist * ce * sa, tgt[2] + rig.dist * se];
      basis = { r: [-sa, ca, 0], u: [-se * ca, -se * sa, ce], f: [-ce * ca, -ce * sa, -se] };
      focal = Math.min(view.w * 0.64, view.h) * 1.15;
      cx = view.w / 2; cy = view.h * 0.53;
      return ctx;
    };

    const toCam = p => {
      const d = [p[0] - eye[0], p[1] - eye[1], p[2] - eye[2]];
      const dot = a => d[0] * a[0] + d[1] * a[1] + d[2] * a[2];
      return [dot(basis.r), dot(basis.u), dot(basis.f)];
    };
    const toScreen = c => ({ x: cx + c[0] / c[2] * focal, y: cy - c[1] / c[2] * focal, depth: c[2] });
    view.project = p => { const c = toCam(p); return c[2] > NEAR ? toScreen(c) : null; };
    view.scaleAt = p => focal / Math.max(NEAR, toCam(p)[2]);

    // Polyline with near-plane clipping so lines passing behind the viewer stay correct.
    view.line = (points, { color = C.ink, width = 1, dash = null, close = false } = {}) => {
      ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash || []);
      ctx.beginPath();
      const cams = points.map(toCam);
      if (close) cams.push(cams[0]);
      let pen = false;
      for (let i = 1; i < cams.length; i++) {
        let a = cams[i - 1], b = cams[i];
        if (a[2] <= NEAR && b[2] <= NEAR) { pen = false; continue; }
        const cut = (p, q) => { const s = (NEAR - p[2]) / (q[2] - p[2]); return p.map((v, k) => v + (q[k] - v) * s); };
        if (a[2] <= NEAR) { a = cut(a, b); pen = false; }
        const clipped = b[2] <= NEAR;
        if (clipped) b = cut(a, b);
        const A = toScreen(a), B = toScreen(b);
        if (!pen) ctx.moveTo(A.x, A.y);
        ctx.lineTo(B.x, B.y);
        pen = !clipped;
      }
      ctx.stroke(); ctx.setLineDash([]);
    };
    view.fill = (points, color) => {
      const s = points.map(view.project);
      if (!s.every(Boolean)) return;
      ctx.fillStyle = color; ctx.beginPath();
      s.forEach((q, i) => i ? ctx.lineTo(q.x, q.y) : ctx.moveTo(q.x, q.y));
      ctx.closePath(); ctx.fill();
    };
    view.dot = (p, r, color, stroke) => {
      const s = view.project(p); if (!s) return null;
      ctx.fillStyle = color; ctx.beginPath(); ctx.arc(s.x, s.y, r, 0, Math.PI * 2); ctx.fill();
      if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 1.2; ctx.stroke(); }
      return s;
    };
    view.cloud = (points, color, size = 1.7) => {
      ctx.fillStyle = color;
      for (const p of points) {
        const s = view.project(p);
        if (s && s.x > -4 && s.y > -4 && s.x < view.w + 4 && s.y < view.h + 4) ctx.fillRect(s.x - size / 2, s.y - size / 2, size, size);
      }
    };
    view.label = (p, text, { color = C.faint, dx = 0, dy = 0, size = 11, align = "center", halo = false } = {}) => {
      const s = view.project(p); if (!s) return;
      ctx.font = `${size}px ${MONO}`; ctx.textAlign = align;
      let x = s.x + dx;
      if (halo) {
        // Keep named marks readable near the edges, unless the mark itself is out of view.
        const width = ctx.measureText(text).width, left = align === "left" ? x : align === "right" ? x - width : x - width / 2;
        if (s.x > 0 && s.x < view.w) x += clamp(left, 5, Math.max(5, view.w - width - 5)) - left;
        ctx.strokeStyle = "rgba(255,255,255,.9)"; ctx.lineWidth = 3; ctx.strokeText(text, x, s.y + dy);
      }
      ctx.fillStyle = color; ctx.fillText(text, x, s.y + dy);
    };
    view.arrow = (from, to, color, width = 1.8) => {
      const a = view.project(from), b = view.project(to); if (!a || !b) return;
      const length = Math.hypot(b.x - a.x, b.y - a.y); if (length < 5) return;
      const u = [(b.x - a.x) / length, (b.y - a.y) / length];
      view.line([from, to], { color, width });
      ctx.fillStyle = color; ctx.beginPath(); ctx.moveTo(b.x + u[0] * 4, b.y + u[1] * 4);
      ctx.lineTo(b.x - u[0] * 4 - u[1] * 3.5, b.y - u[1] * 4 + u[0] * 3.5);
      ctx.lineTo(b.x - u[0] * 4 + u[1] * 3.5, b.y - u[1] * 4 - u[0] * 3.5); ctx.fill();
    };
    view.pill = (p, text, color) => {
      const s = view.project(p); if (!s) return;
      ctx.font = `600 10.5px ${MONO}`; ctx.textAlign = "center"; ctx.textBaseline = "middle";
      const half = ctx.measureText(text).width / 2 + 7;
      const x = clamp(s.x, half + 4, view.w - half - 4), y = clamp(s.y - 20, 44, view.h - 14);
      ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x - half, y - 9, half * 2, 18, 3); ctx.fill();
      ctx.fillStyle = "#FFFFFF"; ctx.fillText(text, x, y + 0.5); ctx.textBaseline = "alphabetic";
    };
    view.grid = ({ x: [x0, x1, dx], y: [y0, y1, dy], z = 0 }) => {
      for (let x = x0; x <= x1 + 1e-6; x += dx) view.line([[x, y0, z], [x, y1, z]], { color: C.grid, width: 0.9 });
      for (let y = y0; y <= y1 + 1e-6; y += dy) view.line([[x0, y, z], [x1, y, z]], { color: C.grid, width: 0.9 });
    };
    // Ellipsoid with semi-axes s (metres) along the columns of row-major basis B.
    view.ellipsoid = (p, s, B, color) => {
      const axis = k => [B[k] * s[k], B[k + 3] * s[k], B[k + 6] * s[k]];
      [[0, 1], [1, 2], [0, 2]].forEach(([i, j]) => {
        const a = axis(i), b = axis(j), ring = [];
        for (let n = 0; n < 40; n++) {
          const c = Math.cos(n / 20 * Math.PI), q = Math.sin(n / 20 * Math.PI);
          ring.push([0, 1, 2].map(m => p[m] + a[m] * c + b[m] * q));
        }
        view.fill(ring, rgba(color, 0.1));
        view.line(ring, { color: rgba(color, 0.6), width: 1, close: true });
      });
    };
    view.frustum = (pose, depth, color = C.teal) => {
      const apex = bodyToWorld(pose, pixelToBody(CAM.cx, CAM.cy, 0));
      const c = [[0, 0], [CAM.w, 0], [CAM.w, CAM.h], [0, CAM.h]].map(([u, v]) => bodyToWorld(pose, pixelToBody(u, v, depth)));
      c.forEach((q, i) => {
        view.fill([apex, q, c[(i + 1) % 4]], rgba(color, 0.05));
        view.line([apex, q], { color: rgba(color, 0.5), width: 1 });
      });
      view.fill(c, rgba(color, 0.05));
      view.line(c, { color, width: 1.3, close: true });
      return apex;
    };
    view.quadrotor = (pose, size = 0.42, color = C.ink, width = 2.2) => {
      const a = size * Math.SQRT1_2;
      const tips = [[a, a, 0], [-a, -a, 0], [a, -a, 0], [-a, a, 0]].map(b => bodyToWorld(pose, b));
      view.line([tips[0], tips[1]], { color, width }); view.line([tips[2], tips[3]], { color, width });
      tips.forEach(t => {
        const ring = [];
        for (let n = 0; n < 14; n++) {
          const q = n / 7 * Math.PI, o = size * 0.36;
          ring.push(t.map((v, i) => v + pose.R[i][0] * Math.cos(q) * o + pose.R[i][1] * Math.sin(q) * o));
        }
        view.line(ring, { color, width: width * 0.5, close: true });
      });
    };
    // Sightline with its crossing point on the drawn image plane.
    view.sightline = (from, to, pierce, label, color = C.amber) => {
      view.line([from, to], { color: rgba(color, 0.22), width: 7 });
      view.line([from, to], { color, width: 2 });
      if (pierce) view.dot(pierce, 3.6, color, "#FFFFFF");
      const s = view.dot(to, 5, color, "#FFFFFF");
      if (s) { ctx.strokeStyle = rgba(color, 0.45); ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(s.x, s.y, 9, 0, Math.PI * 2); ctx.stroke(); }
      if (label) view.pill(to, label, "#86683A");
    };
    view.gizmo = () => {
      const x = 32, y = view.h - 32, L = 17;
      ctx.fillStyle = "rgba(255,255,255,.85)"; ctx.strokeStyle = "#E2E0D8"; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.arc(x, y, 24, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      [["x", "#DC2626"], ["y", "#059669"], ["z", "#2563EB"]]
        .map(([name, color], i) => ({ name, color, X: basis.r[i], Y: basis.u[i], Z: basis.f[i] }))
        .sort((a, b) => b.Z - a.Z)
        .forEach(a => {
          ctx.strokeStyle = ctx.fillStyle = a.color; ctx.lineWidth = 1.8;
          ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + a.X * L * 0.8, y - a.Y * L * 0.8); ctx.stroke();
          ctx.font = `700 9px ${MONO}`; ctx.textAlign = "center"; ctx.textBaseline = "middle";
          ctx.fillText(a.name, x + a.X * (L + 1.5), y - a.Y * (L + 1.5));
        });
      ctx.textBaseline = "alphabetic";
    };
    view.hud = title => {
      ctx.textAlign = "left"; ctx.fillStyle = C.ink; ctx.font = `600 12px ${SANS}`; ctx.fillText(title, 12, 20);
    };

    // ---- Interaction. Plain wheel keeps scrolling the page until the scene is clicked. ----
    const pointers = new Map();
    let moved = 0, pinch = 0, armed = false;
    const local = e => { const b = canvas.getBoundingClientRect(); return { x: e.clientX - b.left, y: e.clientY - b.top }; };
    const pan = (dx, dy) => {
      const k = rig.dist / (focal || 1);
      rig.shift([0, 1, 2].map(i => -basis.r[i] * dx * k + basis.u[i] * dy * k));
    };
    canvas.addEventListener("contextmenu", e => e.preventDefault());
    canvas.addEventListener("pointerdown", e => {
      canvas.setPointerCapture(e.pointerId); pointers.set(e.pointerId, local(e)); moved = 0; armed = true;
      pinch = 0; canvas.classList.add("is-dragging");
    });
    canvas.addEventListener("pointermove", e => {
      const now = local(e), before = pointers.get(e.pointerId);
      view.pointer = now;
      if (!before) { view.onHover?.(now); view.dirty = true; return; }
      const dx = now.x - before.x, dy = now.y - before.y;
      pointers.set(e.pointerId, now);
      moved += Math.abs(dx) + Math.abs(dy);
      if (pointers.size === 2) {
        const [a, b] = [...pointers.values()], d = Math.hypot(a.x - b.x, a.y - b.y);
        if (pinch) rig.zoom(pinch / d);
        pinch = d;
      } else if (moved > 3) (e.shiftKey || e.buttons === 2) ? pan(dx, dy) : rig.orbit(dx, dy);
    });
    const release = e => {
      if (e.type === "pointerup" && pointers.has(e.pointerId) && moved <= 3) view.onPick?.(local(e));
      pointers.delete(e.pointerId); pinch = 0; view.dirty = true;
      if (!pointers.size) canvas.classList.remove("is-dragging");
    };
    canvas.addEventListener("pointerup", release);
    canvas.addEventListener("pointercancel", release);
    canvas.addEventListener("pointerleave", () => { if (!pointers.size) { armed = false; view.pointer = null; view.onHover?.(null); view.dirty = true; } });
    canvas.addEventListener("wheel", e => {
      if (!armed && !e.ctrlKey) return;
      e.preventDefault(); rig.zoom(Math.exp(clamp(e.deltaY, -60, 60) * (e.ctrlKey ? 0.01 : 0.0035)));
    }, { passive: false });
    canvas.addEventListener("dblclick", () => rig.select(rig.initial));
    canvas.tabIndex = 0;
    canvas.addEventListener("keydown", e => {
      const names = Object.keys(rig.presets), n = Number(e.key);
      const act = {
        ArrowLeft: () => rig.orbit(12, 0), ArrowRight: () => rig.orbit(-12, 0),
        ArrowUp: () => rig.orbit(0, 12), ArrowDown: () => rig.orbit(0, -12),
        "+": () => rig.zoom(0.87), "=": () => rig.zoom(0.87), "-": () => rig.zoom(1.15), r: () => rig.select(rig.initial)
      }[e.key] || (n >= 1 && n <= names.length ? () => rig.select(names[n - 1]) : null);
      if (act && !e.metaKey && !e.ctrlKey) { e.preventDefault(); act(); }
    });

    // Toolbar of camera presets over the canvas.
    const bar = document.createElement("div");
    bar.className = "scene-hud"; bar.setAttribute("role", "toolbar"); bar.setAttribute("aria-label", "3D camera");
    const button = (text, title, fn) => {
      const b = document.createElement("button");
      b.type = "button"; b.textContent = text; b.title = title; b.setAttribute("aria-label", title);
      b.addEventListener("click", fn); bar.append(b); return b;
    };
    const auto = button("Auto", "Slowly cycle through the views", () => rig.setTour(!rig.tour));
    const presetButtons = Object.keys(rig.presets).map(name => [name, button(name, `${name} view`, () => rig.select(name))]);
    bar.append(Object.assign(document.createElement("span"), { className: "scene-hud-sep" }));
    button("−", "Zoom out", () => rig.zoom(1.2)).className = "scene-zoom"; button("+", "Zoom in", () => rig.zoom(1 / 1.2)).className = "scene-zoom";
    canvas.parentElement.classList.add("scene-viewport");
    canvas.classList.add("scene-canvas");
    canvas.after(bar);
    if (!rig.views.length) {
      const hint = document.createElement("span");
      hint.className = "scene-hint"; hint.textContent = "drag to orbit · click, then scroll to zoom";
      bar.after(hint);
    }
    rig.views.push(view);
    const sync = () => {
      view.dirty = true;
      auto.setAttribute("aria-pressed", String(rig.tour));
      presetButtons.forEach(([name, b]) => b.setAttribute("aria-pressed", String(rig.preset === name)));
    };
    rig.listeners.add(sync); sync();

    new ResizeObserver(() => { view.dirty = true; }).observe(canvas);
    new IntersectionObserver(([e]) => { view.visible = e.isIntersecting; view.dirty = true; }, { rootMargin: "80px" }).observe(canvas);
    return view;
  }

  window.Scene3D = { createRig, createView, quatToRot, bodyToWorld, pixelToBody, rgba, colours: C, CAM, MONO, SANS };
})();
