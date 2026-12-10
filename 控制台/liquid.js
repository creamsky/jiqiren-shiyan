'use strict';

/* Optical presets and spring parameters adapted from creamsky/liquid-glass-motion.
 * MIT License
 *
 * Copyright (c) 2026 liquid-glass-motion contributors
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

(() => {
  const reduced = matchMedia('(prefers-reduced-motion: reduce)');
  const opaque = matchMedia('(prefers-reduced-transparency: reduce), (forced-colors: active)');
  const themeButton = document.getElementById('themeToggle');

  function setTheme(theme) {
    document.documentElement.dataset.theme = theme;
    if (themeButton) {
      themeButton.title = theme === 'dark' ? '切换到浅色' : '切换到深色';
      themeButton.setAttribute('aria-label', themeButton.title);
    }
    document.dispatchEvent(new Event('themechange'));
    try { localStorage.setItem('robot-theme', theme); } catch {}
  }
  let theme = 'dark';
  try { if (localStorage.getItem('robot-theme') === 'light') theme = 'light'; } catch {}
  setTheme(theme);
  let themeTransition;
  themeButton?.addEventListener('click', () => {
    const change = () => setTheme(document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark');
    if (reduced.matches || !document.startViewTransition) return change();
    themeTransition?.skipTransition();
    themeTransition = document.startViewTransition(change);
    themeTransition.ready.catch(() => {});
  });
  window.addEventListener('storage', event => {
    if (event.key === 'robot-theme') setTheme(event.newValue === 'light' ? 'light' : 'dark');
  });

  // appleSnappy from creamsky/liquid-glass-motion. Wall-clock time determines travel
  // on both 60 Hz and high-refresh displays; a new target keeps the current velocity.
  function spring(axis, target, dt, stiffness = 260, damping = 24) {
    const steps = Math.max(1, Math.ceil(dt * 120));
    const h = dt / steps;
    for (let i = 0; i < steps; i++) {
      axis.velocity += ((target - axis.value) * stiffness - axis.velocity * damping) * h;
      axis.value += axis.velocity * h;
    }
    if (Math.abs(target - axis.value) < .025 && Math.abs(axis.velocity) < .2) {
      axis.value = target;
      axis.velocity = 0;
    }
    return axis.value;
  }

  function selectionLenses() {
    const states = new Map();
    const dirty = new Set();
    const moving = new Set();
    let frame = 0, last = 0;
    const wake = () => {
      if (!frame && !document.hidden) frame = requestAnimationFrame(paint);
    };
    const invalidate = group => {
      dirty.add(group);
      wake();
    };
    const sizes = new ResizeObserver(entries => entries.forEach(entry => invalidate(entry.target)));

    function register(node) {
      if (node.nodeType !== Node.ELEMENT_NODE) return;
      const groups = node.matches('.segmented') ? [node] : node.querySelectorAll('.segmented');
      for (const group of groups) {
        if (states.has(group)) continue;
        states.set(group, null);
        sizes.observe(group);
        invalidate(group);
      }
    }
    function measure(group) {
      const active = group.querySelector(':scope > :is(button,a).active');
      if (!active?.offsetWidth) {
        group.classList.remove('has-lens');
        states.set(group, null);
        moving.delete(group);
        return;
      }
      const x = active.offsetLeft, width = active.offsetWidth;
      let state = states.get(group);
      if (!state) {
        state = { x: { value: x, velocity: 0 }, width: { value: width, velocity: 0 } };
        states.set(group, state);
      }
      state.targetX = x;
      state.targetWidth = width;
      state.y = active.offsetTop;
      group.style.setProperty('--lens-h', active.offsetHeight + 'px');
      group.classList.add('has-lens');
      moving.add(group);
    }
    function paint(now) {
      frame = 0;
      const dt = Math.min((now - (last || now - 16)) / 1000, .05);
      last = now;
      dirty.forEach(measure);
      dirty.clear();
      for (const group of moving) {
        const s = states.get(group);
        if (reduced.matches) {
          s.x = { value: s.targetX, velocity: 0 };
          s.width = { value: s.targetWidth, velocity: 0 };
        }
        const x = spring(s.x, s.targetX, dt);
        const width = spring(s.width, s.targetWidth, dt, 290);
        const stretch = Math.min(.08, Math.abs(s.x.velocity) / 6500);
        group.style.setProperty('--lens-w', width.toFixed(2) + 'px');
        group.style.setProperty('--lens-transform',
          'translate3d(' + x.toFixed(2) + 'px,' + s.y + 'px,0) scale(' + (1 + stretch) + ',' + (1 - stretch / 2) + ')');
        if (x === s.targetX && width === s.targetWidth && !s.x.velocity && !s.width.velocity) moving.delete(group);
      }
      if (moving.size) wake();
      else last = 0;
    }
    register(document.body);
    new MutationObserver(records => {
      for (const record of records) {
        const parent = record.target.parentElement;
        if (record.type === 'attributes') {
          if (states.has(parent) && record.oldValue !== record.target.getAttribute(record.attributeName)) invalidate(parent);
          continue;
        }
        if (states.has(record.target)) invalidate(record.target);
        record.addedNodes.forEach(register);
      }
      for (const group of states.keys()) {
        if (group.isConnected) continue;
        sizes.unobserve(group);
        states.delete(group);
        moving.delete(group);
        dirty.delete(group);
      }
    }).observe(document.body, { subtree: true, childList: true, attributes: true, attributeOldValue: true, attributeFilter: ['class', 'hidden'] });
    const remeasure = () => states.forEach((_, group) => invalidate(group));
    document.fonts?.ready.then(remeasure);
    reduced.addEventListener('change', remeasure);
    document.addEventListener('visibilitychange', () => { if (!document.hidden) remeasure(); });
  }

  const panelAnimations = new WeakMap();
  function openPanel(panel) {
    panelAnimations.get(panel)?.cancel();
    if (reduced.matches) return;
    // Sample the spring once; the compositor applies the transform without a JS frame loop.
    const axis = { value: 0, velocity: 0 }, frames = [];
    for (let i = 0; i <= 72; i++) {
      frames.push({ transform: 'scale(' + (.94 + .06 * axis.value) + ')', opacity: Math.min(1, .35 + .65 * axis.value) });
      spring(axis, 1, 1 / 120, 240, 23);
    }
    frames.push({ transform: 'scale(1)', opacity: 1 });
    panelAnimations.set(panel, panel.animate(frames, { duration: 600 }));
  }
  function anchor(panel, button) {
    const bar = (button.closest('.scene-tools') || button).getBoundingClientRect();
    const trigger = button.getBoundingClientRect();
    const width = Math.min(panel.classList.contains('library') ? 500 : 320, innerWidth - 32);
    panel.style.width = width + 'px';
    const left = Math.max(16, Math.min(innerWidth - width - 16, bar.right - width));
    const top = Math.max(16, Math.min(bar.bottom + 10, innerHeight - panel.offsetHeight - 16));
    panel.dataset.anchored = 'true';
    Object.assign(panel.style, { position: 'fixed', margin: '0', right: 'auto', left: left + 'px', top: top + 'px',
      transformOrigin: (trigger.left + trigger.width / 2 - left) + 'px ' + (trigger.top + trigger.height / 2 - top) + 'px' });
    openPanel(panel);
  }
  function close(dialog) {
    if (!dialog.open || dialog.dataset.closing) return;
    if (reduced.matches) return dialog.close();
    panelAnimations.get(dialog)?.cancel();
    dialog.dataset.closing = 'true';
    const animation = dialog.animate([{ opacity: 1, transform: 'scale(1)' }, { opacity: 0, transform: 'scale(.96)' }],
      { duration: 135, easing: 'ease-out' });
    animation.finished.catch(() => {}).finally(() => { dialog.close(); delete dialog.dataset.closing; });
  }
  window.GlassMotion = { anchor, close };
  for (const dialog of document.querySelectorAll('dialog')) {
    dialog.addEventListener('cancel', event => { event.preventDefault(); close(dialog); });
    dialog.addEventListener('toggle', () => { if (dialog.open && !dialog.dataset.anchored) openPanel(dialog); });
  }
  if (document.querySelector('.segmented')) selectionLenses();

  // Bake rounded optical surfaces on resize. The compositor displaces the actual
  // backdrop as the map moves. No robot framebuffer is copied or read per frame.
  const vertexSource = `#version 300 es
    const vec2 p[3] = vec2[3](vec2(-1,-1), vec2(3,-1), vec2(-1,3));
    void main() { gl_Position = vec4(p[gl_VertexID], 0, 1); }`;
  const fragmentSource = `#version 300 es
    precision highp float;
    uniform vec2 size, bitmap;
    uniform float radius, light, maxShift;
    uniform bool displacement;
    out vec4 result;

    // Snell displacement across the bevel, in CSS pixels.
    vec2 bend(vec3 normal, float index, float thickness) {
      vec3 ray = refract(vec3(0,0,-1), normal, 1.0 / index);
      return ray.xy * thickness / max(-ray.z, .35);
    }
    float ribbon(vec2 p) {
      float s = dot(p, vec2(.82,.57));
      return .25 + .75 * pow(.5 + .5 * cos(s * .085), 4.0);
    }
    void main() {
      vec2 uv = gl_FragCoord.xy / bitmap;
      vec2 p = (vec2(uv.x, 1.0 - uv.y) - .5) * size;
      vec2 q = abs(p) - size * .5 + radius;
      float sdf = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - radius;
      float extent = min(size.x, size.y);
      float bevel = min(mix(42.0, 38.0, light), min(extent * .35, radius * .84));
      result = displacement ? vec4(.5,.5,.5,1) : vec4(0);
      if (sdf > 1.0 || sdf < -bevel) return;

      vec2 g = max(q, 0.0);
      g = (dot(g,g) > .0001 ? normalize(g) : (q.x > q.y ? vec2(1,0) : vec2(0,1))) * sign(p);
      float depth = clamp(-sdf / bevel, 0.0, 1.0);
      vec3 normal = normalize(vec3(g * 1.78 * pow(1.0-depth, 1.65), 1.0));
      float index = mix(1.50, 1.49, light);
      float thickness = mix(112.0, 104.0, light) * clamp(extent / 148.0, .22, 1.0);
      if (displacement) {
        vec2 shift = bend(normal, index, thickness);
        shift *= min(1.0, maxShift / max(length(shift), .001));
        result = vec4(.5 + shift / (2.0 * maxShift), .5, 1.0);
        return;
      }

      // Five wavelength samples of the light ribbon, restricted to the curved lip.
      float spread = mix(.030, .024, light) * (1.0 - depth);
      float r0 = ribbon(p + bend(normal, index - spread, thickness));
      float r1 = ribbon(p + bend(normal, index - spread * .48, thickness));
      float r2 = ribbon(p + bend(normal, index, thickness));
      float r3 = ribbon(p + bend(normal, index + spread * .48, thickness));
      float r4 = ribbon(p + bend(normal, index + spread, thickness));
      vec3 spectrum = vec3(.56*r0+.34*r1+.10*r2, .22*r1+.56*r2+.22*r3, .10*r2+.34*r3+.56*r4);
      float facing = dot(g, normalize(vec2(-.48,-.78)));
      float lip = exp(-pow((sdf + 1.15) / 1.05, 2.0));
      float caustic = exp(-pow((depth - .23) / .14, 2.0));
      float fresnel = pow(1.0 - normal.z, 2.0);
      float energy = lip * (.16 + .54 * max(facing,0.0)) + caustic * .11 + fresnel * .15;
      vec3 tint = mix(vec3(.55,.75,1.0), vec3(.87,1.0,.96), .5+.5*facing);
      result = vec4(tint * (.62 + .38*spectrum), energy * (1.0 - smoothstep(-.5, .8, sdf)));
    }`;

  function createProgram(gl) {
    const program = gl.createProgram();
    for (const [type, source] of [[gl.VERTEX_SHADER, vertexSource], [gl.FRAGMENT_SHADER, fragmentSource]]) {
      const shader = gl.createShader(type);
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      gl.attachShader(program, shader);
      gl.deleteShader(shader);
    }
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
      gl.deleteProgram(program);
      return null;
    }
    gl.useProgram(program);
    const names = ['size', 'bitmap', 'radius', 'light', 'maxShift', 'displacement'];
    return Object.fromEntries(names.map(name => [name, gl.getUniformLocation(program, name)]));
  }

  function glassOptics() {
    const panels = [...document.querySelectorAll('.scene-tools,.view-dock,.scene-telemetry,.inspector,.scene-settings,dialog,.native-bar,#nativeRecovery')];
    const canvas = document.createElement('canvas');
    const ns = 'http://www.w3.org/2000/svg';
    const svg = document.createElementNS(ns, 'svg');
    svg.setAttribute('class', 'liquid-filters');
    svg.setAttribute('aria-hidden', 'true');
    const defs = document.createElementNS(ns, 'defs');
    svg.append(defs);
    document.body.append(svg);
    const filters = new Map(), sizes = new WeakMap(), pending = new Set();
    let gl, uniforms, scheduled = false, unavailable = false;
    function reset() {
      for (const panel of panels) {
        panel.style.removeProperty('--refraction');
        panel.style.removeProperty('--optical-rim');
        sizes.delete(panel);
      }
    }
    function displacementFilter(panel, url, amount) {
      let filter = filters.get(panel);
      if (!filter) {
        filter = document.createElementNS(ns, 'filter');
        filter.id = 'crystal-bevel-' + filters.size;
        for (const [key,value] of Object.entries({ x: '0%', y: '0%', width: '100%', height: '100%', 'color-interpolation-filters': 'sRGB' })) filter.setAttribute(key, value);
        const map = document.createElementNS(ns, 'feImage');
        for (const [key,value] of Object.entries({ width: '100%', height: '100%', preserveAspectRatio: 'none', result: 'normal' })) map.setAttribute(key, value);
        const shift = document.createElementNS(ns, 'feDisplacementMap');
        for (const [key,value] of Object.entries({ in: 'SourceGraphic', in2: 'normal', xChannelSelector: 'R', yChannelSelector: 'G' })) shift.setAttribute(key, value);
        filter.append(map, shift);
        defs.append(filter);
        filters.set(panel, filter);
      }
      filter.firstElementChild.setAttribute('href', url);
      filter.lastElementChild.setAttribute('scale', String(amount * 2));
      panel.style.setProperty('--refraction', 'url(#' + filter.id + ')');
    }
    function bake(panel) {
      const w = panel.offsetWidth, h = panel.offsetHeight;
      if (!w || !h) return;
      const light = document.documentElement.dataset.theme === 'light';
      const radius = Math.min(parseFloat(getComputedStyle(panel).borderTopLeftRadius), w/2, h/2);
      const pixelRatio = Math.min(devicePixelRatio || 1, 1.5, 768 / Math.max(w,h), Math.sqrt(90000 / (w*h)));
      const bw = Math.max(1, Math.round(w * pixelRatio)), bh = Math.max(1, Math.round(h * pixelRatio));
      const key = [w,h,bw,bh,radius,light].join('/');
      if (sizes.get(panel) === key) return;
      canvas.width = bw;
      canvas.height = bh;
      gl.viewport(0, 0, bw, bh);
      const amount = Math.min(18, Math.min(w,h) * .22);
      gl.uniform2f(uniforms.size, w, h);
      gl.uniform2f(uniforms.bitmap, bw, bh);
      gl.uniform1f(uniforms.radius, radius);
      gl.uniform1f(uniforms.light, Number(light));
      gl.uniform1f(uniforms.maxShift, amount);
      gl.uniform1i(uniforms.displacement, 0);
      gl.drawArrays(gl.TRIANGLES, 0, 3);
      panel.style.setProperty('--optical-rim', 'url("' + canvas.toDataURL() + '")');
      // Restrict live backdrop displacement to the compact, floating instruments.
      if (panel.matches('.scene-tools,.view-dock,.scene-telemetry') && CSS.supports('backdrop-filter', 'url(#lens)')) {
        gl.uniform1i(uniforms.displacement, 1);
        gl.drawArrays(gl.TRIANGLES, 0, 3);
        displacementFilter(panel, canvas.toDataURL(), amount);
      }
      sizes.set(panel, key);
    }
    function schedule() {
      if (scheduled || unavailable || opaque.matches || document.hidden || !pending.size) return;
      scheduled = true;
      const run = () => {
        scheduled = false;
        if (opaque.matches || document.hidden || unavailable) return;
        const panel = pending.values().next().value;
        pending.delete(panel);
        try {
          gl ||= canvas.getContext('webgl2', { alpha: true, antialias: false, depth: false, stencil: false, premultipliedAlpha: false, powerPreference: 'low-power' });
          if (gl) uniforms ||= createProgram(gl);
          if (!uniforms) { unavailable = true; return; }
          bake(panel);
        } catch {
          unavailable = true;
          reset();
        }
        schedule();
      };
      if (window.requestIdleCallback) requestIdleCallback(run, { timeout: 300 });
      else setTimeout(run, 16);
    }
    function refresh() {
      if (opaque.matches) { reset(); return; }
      panels.forEach(panel => pending.add(panel));
      schedule();
    }
    canvas.addEventListener('webglcontextlost', event => {
      event.preventDefault();
      unavailable = true;
      uniforms = null;
      reset();
    });
    canvas.addEventListener('webglcontextrestored', () => { unavailable = false; refresh(); });
    const observer = new ResizeObserver(entries => {
      entries.forEach(entry => pending.add(entry.target));
      schedule();
    });
    panels.forEach(panel => observer.observe(panel));
    document.addEventListener('themechange', refresh);
    document.addEventListener('visibilitychange', schedule);
    opaque.addEventListener('change', refresh);
    refresh();
  }
  glassOptics();

  for (const panel of document.querySelectorAll('.scene-tools,.view-dock')) {
    let frame = 0, x, y;
    panel.addEventListener('pointermove', event => {
      if (reduced.matches || opaque.matches || event.pointerType === 'touch') return;
      x = event.clientX;
      y = event.clientY;
      if (frame) return;
      frame = requestAnimationFrame(() => {
        frame = 0;
        const bounds = panel.getBoundingClientRect();
        panel.style.setProperty('--light-x', (x - bounds.left) + 'px');
        panel.style.setProperty('--light-y', (y - bounds.top) + 'px');
      });
    }, { passive: true });
    panel.addEventListener('pointerleave', () => {
      cancelAnimationFrame(frame);
      frame = 0;
      panel.style.removeProperty('--light-x');
      panel.style.removeProperty('--light-y');
    });
  }
})();
