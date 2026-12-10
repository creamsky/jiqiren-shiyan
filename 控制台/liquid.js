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
  function spring(axis, target, dt, stiffness = 260, damping = 24, precision = .025) {
    const steps = Math.max(1, Math.ceil(dt * 120));
    const h = dt / steps;
    for (let i = 0; i < steps; i++) {
      axis.velocity += ((target - axis.value) * stiffness - axis.velocity * damping) * h;
      axis.value += axis.velocity * h;
    }
    if (Math.abs(target - axis.value) < precision && Math.abs(axis.velocity) < precision * 8) {
      axis.value = target;
      axis.velocity = 0;
    }
    return axis.value;
  }

  function selectionLenses(ink) {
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
        ink.release(group);
        group.classList.remove('has-lens');
        states.set(group, null);
        moving.delete(group);
        return;
      }
      const x = active.offsetLeft, width = active.offsetWidth;
      let state = states.get(group);
      if (!state) {
        state = { x: { value: x, velocity: 0 }, width: { value: width, velocity: 0 },
          tail: { value: x + width / 2, velocity: 0 } };
        states.set(group, state);
      } else if (state.targetX !== x || state.targetWidth !== width) {
        ink.attach(group);
      }
      state.targetX = x;
      state.targetWidth = width;
      state.y = active.offsetTop;
      state.height = active.offsetHeight;
      state.radius = parseFloat(getComputedStyle(active).borderTopLeftRadius);
      group.style.setProperty('--lens-h', state.height + 'px');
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
          s.tail = { value: s.targetX + s.targetWidth / 2, velocity: 0 };
        }
        const x = spring(s.x, s.targetX, dt, 330, 24);
        const width = spring(s.width, s.targetWidth, dt, 305, 24);
        const center = x + width / 2;
        const tail = spring(s.tail, center, dt, 185, 22);
        const stretch = Math.min(.16, Math.abs(s.x.velocity) / 2600);
        const mix = Math.min(1, Math.abs(center - tail) / 6 + stretch);
        group.style.setProperty('--lens-w', width.toFixed(2) + 'px');
        group.style.setProperty('--lens-transform',
          'translate3d(' + x.toFixed(2) + 'px,' + s.y + 'px,0) scale(' + (1 + stretch) + ',' + (1 - stretch / 2) + ')');
        ink.draw(group, center, s.y + s.height / 2, width * (1 + stretch),
          s.height * (1 - stretch / 2), s.radius, center - tail, mix);
        if (x === s.targetX && width === s.targetWidth && tail === center && !s.x.velocity && !s.width.velocity && !s.tail.velocity) {
          moving.delete(group);
          ink.release(group);
        }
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
        ink.release(group);
      }
    }).observe(document.body, { subtree: true, childList: true, attributes: true, attributeOldValue: true, attributeFilter: ['class', 'hidden'] });
    const remeasure = () => states.forEach((_, group) => invalidate(group));
    document.fonts?.ready.then(remeasure);
    reduced.addEventListener('change', remeasure);
    document.addEventListener('visibilitychange', () => { if (!document.hidden) remeasure(); });
  }

  // A retarget updates the same position and velocity, including midway through dismissal.
  const motions = new Map();
  let motionFrame = 0, motionTime = 0;
  function stepMotions(now) {
    motionFrame = 0;
    const dt = Math.min((now - (motionTime || now - 16)) / 1000, .05);
    motionTime = now;
    for (const [element, m] of motions) {
      const value = spring(m, m.target, dt, m.stiffness, m.damping, .001);
      if ((value === m.target && !m.velocity) || (m.dismiss && value <= 0)) {
        motions.delete(element);
        m.paint(m.target);
        m.finish?.();
      } else {
        m.paint(value);
      }
    }
    if (motions.size) motionFrame = requestAnimationFrame(stepMotions);
    else motionTime = 0;
  }
  function animateValue(element, initial, target, options) {
    const m = motions.get(element) || { value: initial, velocity: 0 };
    if (reduced.matches || document.hidden) {
      motions.delete(element);
      options.paint(target);
      options.finish?.();
      return;
    }
    if (options.impulse) m.velocity += options.impulse;
    Object.assign(m, { target, dismiss: false, finish: undefined }, options);
    motions.set(element, m);
    m.paint(m.value);
    if (!motionFrame) motionFrame = requestAnimationFrame(stepMotions);
  }
  function finishMotions() {
    if (!document.hidden && !reduced.matches) return;
    for (const m of motions.values()) { m.paint(m.target); m.finish?.(); }
    motions.clear();
    cancelAnimationFrame(motionFrame);
    motionFrame = motionTime = 0;
  }
  document.addEventListener('visibilitychange', finishMotions);
  reduced.addEventListener('change', finishMotions);

  const origins = new WeakMap();
  function rememberOrigin(panel, trigger) {
    const box = panel.getBoundingClientRect();
    const x = trigger ? trigger.left + trigger.width / 2 - box.left : box.width / 2;
    const y = trigger ? trigger.top + trigger.height / 2 - box.top : box.height * .38;
    const ox = Math.min(Math.max(12, x), box.width - 12);
    const oy = Math.min(Math.max(12, y), box.height - 12);
    panel.style.transformOrigin = ox + 'px ' + oy + 'px';
    // Project the launch point into the shelf and keep the rebound inside its gutter.
    origins.set(panel, {
      x: Math.max(-.37 * ox, Math.min(.37 * (box.width - ox), x - ox)),
      y: Math.max(-.48 * oy, Math.min(.48 * (box.height - oy), y - oy)),
      rebound: 6 / Math.max(1, .37 * box.width, .48 * box.height)
    });
  }
  function animatePanel(panel, opening, trigger) {
    if (opening && !motions.has(panel)) rememberOrigin(panel, trigger);
    const origin = origins.get(panel) || { x: 0, y: 0, rebound: .08 };
    animateValue(panel, opening ? 0 : 1, opening ? 1 : 0, {
      stiffness: opening ? 300 : 490, damping: opening ? 20 : 30, dismiss: !opening,
      paint(progress) {
        const gap = progress > 1 ? (1 - progress) / (1 + (progress - 1) / origin.rebound) : 1 - progress;
        panel.style.transform = 'translate3d(' + origin.x * gap + 'px,' + origin.y * gap + 'px,0) scale('
          + (1 - .37 * gap) + ',' + (1 - .48 * gap) + ')';
        panel.style.opacity = String(Math.max(0, Math.min(1, .05 + progress * 1.35)));
        panel.style.setProperty('--opening-glint', String(Math.max(0, Math.min(1, gap * 1.4))));
      },
      finish() {
        if (!opening) {
          if (panel.tagName === 'DIALOG') panel.close();
          else panel.hidden = true;
          undock(panel);
        }
        clearPanel(panel);
      }
    });
  }
  function clearPanel(panel) {
    motions.delete(panel);
    panel.style.removeProperty('transform');
    panel.style.removeProperty('opacity');
    panel.style.removeProperty('--opening-glint');
  }
  // A real layout slot reserves the space under a popup, including native top-layer dialogs.
  const slot = document.createElement('div');
  slot.className = 'panel-slot';
  slot.setAttribute('aria-hidden', 'true');
  const rail = document.querySelector('.inspector');
  const scene = document.querySelector('.scene');
  const header = rail?.querySelector('.connection-panel');
  const footer = rail?.querySelector('.stop-panel');
  const toolbar = scene?.querySelector('.scene-top');
  const compact = matchMedia('(max-width: 800px)');
  let docked, triggerButton, lastViewport, layoutFrame = 0;
  const layoutSizes = new ResizeObserver(scheduleLayout);

  function undock(panel) {
    if (docked !== panel) return;
    layoutSizes.disconnect();
    cancelAnimationFrame(layoutFrame);
    layoutFrame = 0;
    slot.remove();
    scene?.style.removeProperty('--sheet-space');
    scene?.style.removeProperty('--sheet-top');
    panel.removeAttribute('data-anchored');
    for (const prop of ['width','max-height','left','top','transform-origin']) panel.style.removeProperty(prop);
    docked = triggerButton = lastViewport = null;
  }
  function followSlot() {
    if (!docked) return;
    const box = slot.getBoundingClientRect();
    docked.style.left = box.left + 'px';
    docked.style.top = box.top + 'px';
  }
  function layoutPanel(reveal = false) {
    if (!docked) return;
    const viewport = window.visualViewport;
    const vTop = viewport?.offsetTop || 0;
    const vHeight = viewport?.height || innerHeight;
    const mobile = compact.matches;
    const viewportSize = [innerWidth, Math.round(vHeight), mobile].join('/');
    const resized = lastViewport && lastViewport !== viewportSize;
    lastViewport = viewportSize;
    const belowToolbar = mobile && scene.contains(triggerButton);
    const after = !mobile ? header : belowToolbar ? toolbar : (triggerButton.closest('.room-actions') || triggerButton);
    if (after.nextElementSibling !== slot) after.after(slot);
    const foot = footer.getBoundingClientRect();
    let available;
    if (!mobile) {
      available = Math.min(foot.top, vTop + vHeight) - Math.max(header.getBoundingClientRect().bottom, vTop) - 22;
    } else {
      const footerVisible = foot.height && foot.top < vTop + vHeight && foot.bottom > vTop;
      const limit = footerVisible ? foot.top : vTop + vHeight;
      available = limit - vTop - 24;
      if (belowToolbar) {
        const top = toolbar.getBoundingClientRect().bottom - scene.getBoundingClientRect().top + 9;
        scene.style.setProperty('--sheet-top', top + 'px');
        available -= Math.max(0, toolbar.getBoundingClientRect().bottom - vTop);
      }
    }
    const bounds = slot.getBoundingClientRect();
    docked.style.width = bounds.width + 'px';
    docked.style.maxHeight = Math.max(80, Math.min(620, available)) + 'px';
    const height = docked.offsetHeight;
    slot.style.height = height + 'px';
    if (belowToolbar) scene.style.setProperty('--sheet-space', (height + 16) + 'px');
    else scene.style.removeProperty('--sheet-space');
    if (mobile && (resized || (reveal && !belowToolbar))) {
      const safeBottom = Math.min(vTop + vHeight, foot.top > vTop ? foot.top : Infinity) - 10;
      const toTop = bounds.top - vTop - 12;
      const overflow = Math.max(0, bounds.top + height - safeBottom);
      const shift = Math.min(toTop, overflow);
      if (shift) window.scrollBy({top: shift, behavior: 'instant'});
    }
    followSlot();
  }
  function scheduleLayout() {
    if (!docked || layoutFrame) return;
    layoutFrame = requestAnimationFrame(() => { layoutFrame = 0; layoutPanel(); });
  }
  function open(panel, button) {
    if (!rail || !header || !footer || !button) { animatePanel(panel, true); return; }
    const origin = button.getBoundingClientRect();
    if (docked !== panel) {
      // A modal takes the current shelf immediately, including during a modeless dismissal.
      if (docked) {
        const old = docked;
        clearPanel(old);
        if (old.tagName === 'DIALOG') old.close();
        else { old.hidden = true; document.getElementById('settingsToggle')?.setAttribute('aria-expanded','false'); }
        undock(old);
      }
      docked = panel;
      triggerButton = button;
      panel.dataset.anchored = 'true';
      layoutPanel(true);
      for (const item of [panel, header, footer, toolbar, rail]) if (item) layoutSizes.observe(item);
    }
    animatePanel(panel, true, origin);
  }
  const close = panel => { if (panel.open || (panel.tagName !== 'DIALOG' && !panel.hidden)) animatePanel(panel, false); };
  window.GlassMotion = { anchor: open, open, close };
  window.addEventListener('resize', scheduleLayout);
  window.visualViewport?.addEventListener('resize', scheduleLayout);
  window.visualViewport?.addEventListener('scroll', scheduleLayout);
  document.addEventListener('scroll', event => { if (docked && !docked.contains(event.target)) followSlot(); }, true);
  for (const dialog of document.querySelectorAll('dialog')) {
    dialog.addEventListener('cancel', event => { event.preventDefault(); close(dialog); });
    dialog.addEventListener('close', () => { if (!dialog.open) { clearPanel(dialog); undock(dialog); } });
    dialog.addEventListener('toggle', () => {
      if (dialog.open && docked !== dialog) open(dialog, document.getElementById('identityBadge'));
    });
  }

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
      vec3 tint = mix(vec3(.64,.72,.98), vec3(.94,.96,1.0), .5+.5*facing);
      result = vec4(tint * (.62 + .38*spectrum), energy * (1.0 - smoothstep(-.5, .8, sdf)));
    }`;

  // liquidMercury: a moving lens and its smaller, slower droplet share one SDF.
  // Their joined surface has one normal and one refracted highlight, even on reversal.
  const movingFragment = `#version 300 es
    precision highp float;
    uniform vec2 size, bitmap, focus;
    uniform vec4 rect;
    uniform float radius, lag, light;
    out vec4 result;

    float surface(vec2 p) {
      vec2 q = abs(p) - rect.zw * .5 + radius;
      float lens = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - radius;
      float speed = smoothstep(0.0, rect.w * .58, abs(lag));
      float dropR = rect.w * mix(.16, .28, speed);
      float behind = (rect.z * .5 - dropR) * speed + min(abs(lag) * .65, rect.w * .65);
      float drop = length(p + vec2(sign(lag) * behind, 0)) - dropR;
      float k = min(rect.w * .46, 19.0);
      float h = clamp(.5 + .5 * (drop - lens) / k, 0.0, 1.0);
      return mix(drop, lens, h) - k * h * (1.0 - h);
    }
    float ribbon(vec2 p) {
      return .25 + .75 * pow(.5 + .5 * cos(dot(p, vec2(.073, .047))), 5.0);
    }
    void main() {
      vec2 uv = gl_FragCoord.xy / bitmap;
      vec2 pixel = vec2(uv.x, 1.0 - uv.y) * size;
      vec2 p = pixel - rect.xy;
      float d = surface(p);
      float aa = max(fwidth(d), .5);
      vec2 gradient = vec2(dFdx(d), -dFdy(d));
      vec2 n = gradient / max(length(gradient), .0001);
      float bevel = min(12.0, rect.w * .29);
      float depth = clamp(-d / bevel, 0.0, 1.0);
      vec3 normal = normalize(vec3(n * pow(1.0 - depth, 1.55) * 2.35, 1.0));
      vec3 ray = refract(vec3(0,0,-1), normal, 1.0 / 1.50);
      vec2 bend = ray.xy / max(-ray.z, .35) * min(rect.w * .83, 32.0);
      vec2 studio = pixel - focus;
      float a = ribbon(studio + bend * .94), b = ribbon(studio + bend * .97);
      float c = ribbon(studio + bend), e = ribbon(studio + bend * 1.03), f = ribbon(studio + bend * 1.06);
      vec3 spectrum = vec3(.65*a+.25*b+.10*c, .22*b+.56*c+.22*e, .10*c+.25*e+.65*f);
      float facing = dot(n, normalize(vec2(-.45,-.85)));
      float lip = exp(-pow((d + 1.05) / 1.0, 2.0));
      float caustic = exp(-pow((depth - .28) / .19, 2.0));
      float gloss = lip * (.30 + .57 * max(0.0, facing)) + caustic * (.14 + .23 * c);
      vec3 body = mix(vec3(.51,.64,.86), vec3(.43,.53,.72), light);
      vec3 pearl = mix(vec3(.72,.79,1.0), vec3(1.0,.98,.98), (1.0 + facing) * .5);
      vec3 tint = mix(body, pearl * (.72+.28*spectrum), clamp(gloss + .24, 0.0, 1.0));
      float alpha = (.17 + gloss) * (1.0 - smoothstep(-aa, aa, d));
      result = vec4(tint, clamp(alpha, 0.0, 1.0));
    }`;

  function createProgram(gl, fragment = fragmentSource, names = ['size', 'bitmap', 'radius', 'light', 'maxShift', 'displacement']) {
    const program = gl.createProgram();
    for (const [type, source] of [[gl.VERTEX_SHADER, vertexSource], [gl.FRAGMENT_SHADER, fragment]]) {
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
    return Object.fromEntries(names.map(name => [name, gl.getUniformLocation(program, name)]));
  }

  // One small onscreen WebGL surface follows the interacting control. At rest the
  // DOM keeps the selection, text, focus and hit targets with no rendering loop.
  function movingGlass() {
    const canvas = document.createElement('canvas');
    canvas.className = 'liquid-surface';
    canvas.setAttribute('aria-hidden', 'true');
    let gl, uniforms, host, w, h, unavailable = false;
    function release(element) {
      if (!element || host !== element) return;
      host.classList.remove('liquid-host');
      host.style.removeProperty('--lens-mix');
      canvas.remove();
      host = null;
    }
    function attach(element) {
      if (reduced.matches || opaque.matches || unavailable) return;
      const width = element.clientWidth, height = element.clientHeight;
      if (!width || !height) return;
      try {
        gl ||= canvas.getContext('webgl2', { alpha: true, premultipliedAlpha: false, depth: false, stencil: false, antialias: false, powerPreference: 'low-power' });
        if (gl) uniforms ||= createProgram(gl, movingFragment, ['size','bitmap','rect','radius','lag','light','focus']);
      } catch { unavailable = true; return; }
      if (!uniforms) { unavailable = true; return; }
      if (host !== element) {
        release(host);
        host = element;
        host.classList.add('liquid-host');
        host.append(canvas);
      }
      w = width; h = height;
      const ratio = Math.min(devicePixelRatio || 1, 2, 900 / w, 200 / h);
      const bw = Math.max(1, Math.round(w * ratio)), bh = Math.max(1, Math.round(h * ratio));
      if (canvas.width !== bw) canvas.width = bw;
      if (canvas.height !== bh) canvas.height = bh;
      gl.viewport(0, 0, bw, bh);
      gl.uniform2f(uniforms.size, w, h);
      gl.uniform2f(uniforms.bitmap, bw, bh);
    }
    function draw(element, x, y, width, height, radius, lag, mix, fx = x, fy = y) {
      if (host !== element || !uniforms || !canvas.isConnected) return;
      gl.uniform4f(uniforms.rect, x, y, width, height);
      gl.uniform1f(uniforms.radius, Math.min(radius, width / 2, height / 2));
      gl.uniform1f(uniforms.lag, lag);
      gl.uniform1f(uniforms.light, Number(document.documentElement.dataset.theme === 'light'));
      gl.uniform2f(uniforms.focus, fx, fy);
      gl.drawArrays(gl.TRIANGLES, 0, 3);
      element.style.setProperty('--lens-mix', Math.max(0, Math.min(1, mix)).toFixed(3));
    }
    canvas.addEventListener('webglcontextlost', event => {
      event.preventDefault();
      unavailable = true; uniforms = null; release(host);
    });
    canvas.addEventListener('webglcontextrestored', () => { unavailable = false; });
    for (const query of [reduced, opaque]) query.addEventListener('change', () => { if (query.matches) release(host); });
    document.addEventListener('visibilitychange', () => { if (document.hidden) release(host); });
    return { attach, draw, release };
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
        if (opaque.matches) { reset(); return; }
        if (document.hidden || unavailable) return;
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
  const ink = movingGlass();
  if (document.querySelector('.segmented')) selectionLenses(ink);

  // Keep range values native. Only the glass trailing the thumb lags behind the finger.
  const previousKnob = new WeakMap();
  const knobs = '.field input[type=range], .toggle-row input[role=switch]';
  const fraction = input => input.type === 'range'
    ? (input.valueAsNumber - Number(input.min)) / (Number(input.max) - Number(input.min))
    : Number(input.checked);
  const rememberKnob = event => {
    if (event.target.matches?.(knobs)) previousKnob.set(event.target, fraction(event.target));
  };
  document.addEventListener('pointerdown', rememberKnob, true);
  document.addEventListener('keydown', rememberKnob, true);
  document.addEventListener('input', event => {
    const input = event.target;
    if (!input.matches(knobs)) return;
    const target = fraction(input), range = input.type === 'range';
    const start = previousKnob.get(input) ?? (range ? target : 1 - target);
    previousKnob.set(input, target);
    if (reduced.matches || !Number.isFinite(target) || start === target) return;
    const host = input.closest('.field,.toggle-row');
    const box = input.getBoundingClientRect(), base = host.getBoundingClientRect();
    const diameter = range ? 16 : 13, inset = range ? 0 : 3;
    const travel = Math.max(0, box.width - diameter - 2 * inset);
    const left = box.left - base.left - host.clientLeft + inset + diameter / 2;
    const y = box.top - base.top - host.clientTop + box.height / 2;
    ink.attach(host);
    animateValue(input, start, target, { stiffness: 350, damping: 22,
      paint(value) {
        const lag = (target - value) * travel;
        const stretch = Math.min(.21, Math.abs(lag) * .018);
        if (!range) input.style.setProperty('--switch-x', (value * travel) + 'px');
        input.style.setProperty('--knob-stretch', String(1 + stretch));
        const x = left + (range ? target : value) * travel;
        ink.draw(host, x, y, diameter * (1 + stretch), diameter, diameter / 2, lag, Math.abs(lag) / 5);
      },
      finish() {
        input.style.removeProperty('--switch-x');
        input.style.removeProperty('--knob-stretch');
        ink.release(host);
      }
    });
  });

  // Pressure is visual only. Native click, focus and key timing stay with the control.
  const held = new Map();
  function press(button, event) {
    const box = button.getBoundingClientRect();
    const w = button.clientWidth, h = button.clientHeight;
    const x = event.detail === 0 && event.type === 'click' ? w / 2 : event.clientX - box.left;
    const y = event.detail === 0 && event.type === 'click' ? h / 2 : event.clientY - box.top;
    const radius = parseFloat(getComputedStyle(button).borderTopLeftRadius) || 8;
    const hasOwnSurface = !button.closest('.segmented');
    if (hasOwnSurface) ink.attach(button);
    const paint = value => {
      button.style.scale = String(1 - .044 * value);
      if (hasOwnSurface) ink.draw(button, w / 2, h / 2, w - 2, h - 2, radius, 0, value * 1.6, x, y);
    };
    animateValue(button, 0, 1, { stiffness: 510, damping: 31, paint });
    return () => {
      // A quick touch can land and lift within one frame. Give it a visible recoil.
      const impulse = (motions.get(button)?.value ?? 1) < .2 ? 15 : 0;
      animateValue(button, 1, 0, { stiffness: 420, damping: 21, paint, impulse,
        finish() { button.style.removeProperty('scale'); if (hasOwnSurface) ink.release(button); } });
    };
  }
  const pressable = 'button:enabled, a[href], summary';
  document.addEventListener('pointerdown', event => {
    const button = event.target.closest(pressable);
    if (!button || reduced.matches || event.button !== 0 || !event.isPrimary) return;
    held.get(event.pointerId)?.();
    held.set(event.pointerId, press(button, event));
  }, true);
  function lift(event) {
    held.get(event.pointerId)?.();
    held.delete(event.pointerId);
  }
  window.addEventListener('pointerup', lift, true);
  window.addEventListener('pointercancel', lift, true);
  window.addEventListener('blur', () => { held.forEach(release => release()); held.clear(); });
  document.addEventListener('click', event => {
    const button = event.target.closest(pressable);
    if (button && event.detail === 0 && !reduced.matches) press(button, event)();
  }, true);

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
