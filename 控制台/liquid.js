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
      const value = spring(m, m.target, dt, m.stiffness, m.damping, m.precision);
      if (value === m.target && !m.velocity) {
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
    Object.assign(m, { target, precision: .001, finish: undefined }, options);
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

  // The native panel is laid out once at its resting size. Its real border box
  // follows the spring, while the content and optical layers cancel that scale.
  const clamp01 = v => Math.max(0, Math.min(1, v));
  const mix = (a, b, t) => a + (b - a) * t;
  const ease = v => { const t = clamp01(v); return t * t * (3 - 2 * t); };

  // Inline disclosures grow below their own summary. Keep the text at its
  // natural size and let the following controls move with the opening edge.
  for (const details of document.querySelectorAll('details')) {
    const summary = details.querySelector(':scope > summary');
    if (!summary) continue;
    const clip = document.createElement('div');
    const content = document.createElement('div');
    clip.className = 'disclosure-clip';
    content.className = 'disclosure-content';
    while (summary.nextSibling) content.append(summary.nextSibling);
    clip.append(content);
    details.append(clip);
    summary.addEventListener('click', event => {
      if (event.defaultPrevented || reduced.matches) return;
      event.preventDefault();
      const initial = Number(details.open);
      const opening = !(motions.get(details)?.target ?? initial);
      details.open = true;
      clip.inert = !opening;
      clip.dataset.revealing = '';
      const height = content.getBoundingClientRect().height;
      animateValue(details, initial, Number(opening), {
        stiffness: 230, damping: 22,
        paint(progress) {
          const t = clamp01(progress);
          clip.style.height = (height * t + 3 * Math.tanh(Math.max(0, progress - 1) * height / 3)) + 'px';
          clip.style.setProperty('--disclosure-rim', Math.sin(Math.PI * t) * .65);
        },
        finish() {
          details.open = opening;
          clip.inert = false;
          delete clip.dataset.revealing;
          clip.style.removeProperty('height');
          clip.style.removeProperty('--disclosure-rim');
        }
      });
    });
  }

  const slot = document.createElement('div');
  slot.className = 'panel-slot';
  slot.setAttribute('aria-hidden', 'true');
  const rail = document.querySelector('.inspector');
  const scene = document.querySelector('.scene');
  const header = rail?.querySelector('.connection-panel');
  const footer = rail?.querySelector('.stop-panel');
  const scroller = rail?.querySelector('.inspector-scroll');
  const toolbar = scene?.querySelector('.scene-top');
  const compact = matchMedia('(max-width: 800px)');
  const stage = document.createElement('div');
  stage.className = 'morph-stage';
  stage.inert = true;
  stage.setAttribute('aria-hidden', 'true');
  const shell = document.createElement('div');
  shell.className = 'morph-material';
  stage.append(shell);
  const bodies = new WeakMap();
  for (const panel of document.querySelectorAll('.scene-settings,dialog')) {
    const body = document.createElement('div');
    body.className = 'panel-body';
    body.append(...panel.childNodes);
    panel.append(body);
    panel.dataset.morphable = '';
    bodies.set(panel, body);
  }
  let docked, triggerButton, lastViewport, resting, launch, flight, pendingShow, layoutFrame = 0;
  const layoutSizes = new ResizeObserver(scheduleLayout);

  function bounds(element) {
    const { x, y, width: w, height: h } = element.getBoundingClientRect();
    const css = getComputedStyle(element);
    const radius = css.borderTopLeftRadius;
    const r = Math.min(w / 2, h / 2, parseFloat(radius) * (radius.endsWith('%') ? Math.min(w, h) / 100 : 1));
    return { x, y, w, h, r: r || 0 };
  }
  function copyFace(button) {
    const face = button.cloneNode(true);
    face.querySelectorAll('canvas').forEach(e => e.remove());
    for (const node of [face, ...face.querySelectorAll('*')]) {
      node.removeAttribute('id');
      node.removeAttribute('name');
      node.removeAttribute('autofocus');
    }
    face.classList.remove('liquid-host');
    face.classList.add('morph-face');
    face.removeAttribute('style');
    face.removeAttribute('data-morph-source');
    face.tabIndex = -1;
    const style = getComputedStyle(button);
    for (const prop of ['display','align-items','justify-content','gap','padding','font','color',
      'background','border','border-radius','box-shadow','white-space','text-align']) {
      face.style.setProperty(prop, style.getPropertyValue(prop));
    }
    face.style.width = button.offsetWidth + 'px';
    face.style.height = button.offsetHeight + 'px';
    return face;
  }
  function reserve(portion) {
    const t = clamp01(portion);
    const belowToolbar = slot.parentElement === scene;
    slot.style.height = (resting.h * t) + 'px';
    slot.style.marginBlock = (belowToolbar ? 0 : 7 * t) + 'px';
    if (belowToolbar) scene.style.setProperty('--sheet-space', ((resting.h + 16) * t) + 'px');
    else scene?.style.removeProperty('--sheet-space');
  }
  function followSlot() {
    if (!docked || flight) return;
    const {left, top} = slot.getBoundingClientRect();
    docked.style.left = left + 'px';
    docked.style.top = top + 'px';
    resting = bounds(docked);
  }
  function layoutPanel(reveal = false) {
    if (!docked) return;
    const viewport = window.visualViewport;
    const vTop = viewport?.offsetTop || 0, vHeight = viewport?.height || innerHeight;
    const mobile = compact.matches;
    const key = [innerWidth, Math.round(vHeight), mobile].join('/');
    const resized = lastViewport && lastViewport !== key;
    if (flight) {
      if (!resized) return;
      finishPanel(flight.opening);
      if (!docked) return;
    }
    lastViewport = key;
    const belowToolbar = mobile && scene.contains(triggerButton);
    const after = !mobile ? header : belowToolbar ? toolbar : (triggerButton.closest('.room-actions') || triggerButton);
    if (after.nextElementSibling !== slot) after.after(slot);
    const foot = footer.getBoundingClientRect();
    const footerVisible = foot.height && foot.top < vTop + vHeight && foot.bottom > vTop;
    let available = !mobile
      ? Math.min(foot.top, vTop + vHeight) - Math.max(header.getBoundingClientRect().bottom, vTop) - 22
      : (footerVisible ? foot.top : vTop + vHeight) - vTop - 24;
    if (belowToolbar) {
      const top = toolbar.getBoundingClientRect().bottom;
      scene.style.setProperty('--sheet-top', (top - scene.getBoundingClientRect().top + 9) + 'px');
      available -= Math.max(0, top - vTop);
    }
    docked.style.width = slot.getBoundingClientRect().width + 'px';
    const limit = Math.max(80, Math.min(620, available));
    docked.style.maxHeight = limit + 'px';
    docked.style.setProperty('--panel-limit', (limit - 2) + 'px');
    resting = bounds(docked);
    reserve(1);
    if (mobile && (resized || (reveal && !belowToolbar))) {
      const box = slot.getBoundingClientRect();
      const safeBottom = Math.min(vTop + vHeight, foot.top > vTop ? foot.top : Infinity) - 10;
      const shift = Math.min(box.top - vTop - 12, Math.max(0, box.bottom - safeBottom));
      if (shift) window.scrollBy({top: shift, behavior: 'instant'});
    }
    followSlot();
  }
  function scheduleLayout() {
    if (!docked || layoutFrame) return;
    layoutFrame = requestAnimationFrame(() => { layoutFrame = 0; layoutPanel(); });
  }
  function stopFlight() {
    if (!docked) return;
    motions.delete(docked);
    docked.removeAttribute('data-morphing');
    docked.style.removeProperty('transform');
    const body = bodies.get(docked);
    for (const prop of ['transform','clip-path','opacity']) body.style.removeProperty(prop);
    triggerButton.removeAttribute('data-morph-source');
    triggerButton.style.removeProperty('--source-alpha');
    stage.remove();
    shell.replaceChildren();
    flight = null;
  }
  function undock(panel) {
    if (docked !== panel) return;
    stopFlight();
    layoutSizes.disconnect();
    cancelAnimationFrame(layoutFrame);
    layoutFrame = 0;
    slot.remove();
    scene?.style.removeProperty('--sheet-space');
    scene?.style.removeProperty('--sheet-top');
    panel.removeAttribute('data-anchored');
    for (const prop of ['width','max-height','left','top','--panel-limit']) panel.style.removeProperty(prop);
    docked = triggerButton = lastViewport = resting = launch = null;
  }
  function finishPanel(opening) {
    const panel = docked;
    if (!panel) return;
    if (flight) {
      reserve(opening ? 1 : 0);
      if (flight.scrollFrom !== flight.scrollTo) window.scrollTo({top: opening ? flight.scrollTo : flight.scrollFrom, behavior:'instant'});
      if (!opening && rail.contains(triggerButton)) scroller.scrollTop = launch.railY;
    }
    stopFlight();
    if (opening) { layoutPanel(); return; }
    undock(panel);
    if (panel.tagName === 'DIALOG') panel.close();
    else panel.hidden = true;
    if (pendingShow) {
      const next = pendingShow;
      queueMicrotask(() => {
        if (pendingShow !== next) return;
        pendingShow = null;
        next();
      });
    }
  }

  function startFlight(opening, source, originalScroll) {
    if (reduced.matches || document.hidden || !source.w || !source.h) { finishPanel(opening); return; }
    if (!flight) {
      const to = resting;
      const face = copyFace(triggerButton);
      const material = getComputedStyle(docked);
      shell.style.setProperty('--rest-fill', material.backgroundColor);
      shell.style.setProperty('--rest-image', material.backgroundImage);
      shell.style.setProperty('--rest-shadow', material.boxShadow);
      shell.replaceChildren(face);
      const detach = source.x + source.w < to.x || source.x > to.x + to.w ||
        source.y + source.h < to.y || source.y > to.y + to.h;
      flight = { from: source, to, face, detach, scrollFrom: originalScroll, scrollTo: scrollY,
        faceW: triggerButton.offsetWidth || source.w, faceH: triggerButton.offsetHeight || source.h };
      docked.dataset.morphing = '';
      triggerButton.dataset.morphSource = '';
      docked.prepend(stage);
      panelOptics.prepare(source, to);
    }
    flight.opening = opening;
    animateValue(docked, opening ? 0 : 1, opening ? 1 : 0, {
      stiffness: flight.detach ? (opening ? 138 : 205) : (opening ? 228 : 315),
      damping: flight.detach ? (opening ? 16 : 21) : (opening ? 17.8 : 25), precision: .002,
      paint: paintFlight, finish: () => finishPanel(opening)
    });
  }
  function paintFlight(progress) {
    if (!flight) return;
    const {from: a, to: b, face, detach} = flight;
    const t = clamp01(progress), swell = t * (1 - t);
    // For a detached toolbar button, peel down and clear the connection header
    // before spreading sideways into the inspector. A card expands on the spot.
    const aroundHeader = detach && a.y + a.h <= b.y && a.x + a.w <= b.x;
    const across = aroundHeader ? ease((t - .28) / .72) : t;
    const down = aroundHeader ? ease(t / .52) : t;
    const rebound = Math.max(0, progress - 1);
    const rubber = distance => 8 * Math.tanh(rebound * distance / 8);
    const landing = .046 * Math.tanh(Math.max(0,-progress) / .035);
    const x = mix(a.x, b.x, across) + rubber(b.x - a.x) + a.w * landing / 2;
    const y = mix(a.y, b.y, down) + rubber(b.y - a.y) + a.h * landing / 2;
    const right = mix(a.x + a.w, b.x + b.w, aroundHeader ? across : t + .31 * swell) + rubber(b.x + b.w - a.x - a.w) - a.w * landing / 2;
    const bottom = mix(a.y + a.h, b.y + b.h, t - .23 * swell) + rubber(b.y + b.h - a.y - a.h) - a.h * landing / 2;
    const w = Math.max(2, right - x), h = Math.max(2, bottom - y);
    const r = Math.min(w / 2, h / 2, mix(a.r, b.r, t) + 6 * Math.sin(t * Math.PI));
    const sx = w / b.w, sy = h / b.h;
    const inverse = 'scale(' + 1 / sx + ',' + 1 / sy + ')';
    docked.style.transform = 'translate3d(' + (x-b.x) + 'px,' + (y-b.y) + 'px,0) scale(' + sx + ',' + sy + ')';
    stage.style.transform = inverse;
    shell.style.width = w + 'px';
    shell.style.height = h + 'px';
    shell.style.borderRadius = r + 'px';
    shell.style.setProperty('--material-alpha', ease(t / .34));
    face.style.opacity = 1 - ease((t - .07) / .39);
    face.style.transform = 'translate3d(' + ((w-a.w*(1-landing))*.28) + 'px,' + ((h-a.h*(1-landing))*.20) + 'px,0) scale(' + a.w*(1-landing)/flight.faceW + ',' + a.h*(1-landing)/flight.faceH + ')';
    triggerButton.style.setProperty('--source-alpha', ease((t - (detach ? .16 : .62)) / .28));
    const body = bodies.get(docked);
    body.style.transform = inverse;
    body.style.clipPath = 'inset(0px ' + Math.max(0,b.w-w) + 'px ' + Math.max(0,b.h-h) + 'px 0px round ' + r + 'px)';
    body.style.opacity = ease((t - .21) / .54);
    reserve(ease(t));
    if (flight.scrollFrom !== flight.scrollTo) window.scrollTo({top: mix(flight.scrollFrom,flight.scrollTo,ease(t)),behavior:'instant'});
    panelOptics.draw(a, {x,y,w,h,r}, t, detach, motions.get(docked)?.velocity || 0);
  }
  function open(panel, button, source, pageY = scrollY) {
    if (!button || !rail || !header || !footer) return;
    pendingShow = null;
    source ||= bounds(button);
    if (docked === panel && flight) { startFlight(true, flight.from, flight.scrollFrom); return; }
    if (docked === panel) return;
    if (docked) {
      const old = docked;
      if (old.tagName !== 'DIALOG') document.getElementById('settingsToggle')?.setAttribute('aria-expanded','false');
      finishPanel(false);
    }
    docked = panel;
    triggerButton = button;
    launch = { pageY, railY: scroller.scrollTop, viewportWidth: innerWidth };
    panel.dataset.anchored = 'true';
    layoutPanel(true);
    for (const item of [panel, header, footer, toolbar, rail]) if (item) layoutSizes.observe(item);
    startFlight(true, source, pageY);
  }
  function close(panel) {
    if (panel !== docked) {
      if (panel.open) panel.close();
      else if (panel.tagName !== 'DIALOG') panel.hidden = true;
      return;
    }
    if (flight) { if (flight.opening) startFlight(false, flight.from, flight.scrollFrom); return; }
    if (reduced.matches || document.hidden) { finishPanel(false); return; }
    // Measure the *current* return control in the collapsed layout. Selection,
    // keyboard, scrolling and rotation may all have changed it since opening.
    const pageY = scrollY, railY = scroller.scrollTop;
    reserve(0);
    if (rail.contains(triggerButton)) scroller.scrollTop = launch.railY;
    if (compact.matches && launch.viewportWidth === innerWidth) window.scrollTo({top:launch.pageY,behavior:'instant'});
    let source = bounds(triggerButton);
    if (compact.matches && (source.y < 0 || source.y + source.h > innerHeight)) {
      window.scrollBy({top:source.y - innerHeight * .23,behavior:'instant'});
      source = bounds(triggerButton);
    }
    const landingY = scrollY;
    reserve(1);
    scroller.scrollTop = railY;
    window.scrollTo({top:pageY,behavior:'instant'});
    startFlight(false, source, landingY);
  }
  function show(panel, button, afterShow) {
    // There is one shelf. When a second control is tapped, let the previous
    // surface land first, then measure the new trigger in the settled layout.
    if (docked && docked !== panel) {
      pendingShow = () => {
        if (button.isConnected && !button.disabled && button.getClientRects().length) show(panel, button, afterShow);
      };
      if (docked.tagName !== 'DIALOG') triggerButton.setAttribute('aria-expanded','false');
      close(docked);
      return;
    }
    const source = bounds(button), pageY = scrollY;
    panel.showModal();
    open(panel, button, source, pageY);
    afterShow?.();
  }
  window.GlassMotion = { anchor: open, open, show, close };
  document.addEventListener('keydown', event => { if (event.key === 'Escape') pendingShow = null; });
  window.addEventListener('resize', scheduleLayout);
  window.visualViewport?.addEventListener('resize', scheduleLayout);
  window.visualViewport?.addEventListener('scroll', scheduleLayout);
  document.addEventListener('scroll', event => { if (docked && !docked.contains(event.target)) followSlot(); }, true);
  for (const dialog of document.querySelectorAll('dialog')) {
    dialog.addEventListener('cancel', event => { event.preventDefault(); close(dialog); });
    dialog.addEventListener('close', () => { if (!dialog.open) undock(dialog); });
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

  // A second surface in the same optical family as the selection lens. The
  // emitter, pinching filament and moving rim share one signed distance field.
  const panelFragment = `#version 300 es
    precision highp float;
    uniform vec4 area, box, emitter, contacts;
    uniform vec2 radii;
    uniform float radius, sourceRadius, grip, phase, light, speed, connected, residue;
    out vec4 color;
    float rounded(vec2 p, vec4 b, float r) {
      vec2 q=abs(p-b.xy)-b.zw*.5+r;
      return length(max(q,0.0))+min(max(q.x,q.y),0.0)-r;
    }
    float joinGlass(float a,float b,float k) {
      float h=clamp(.5+.5*(b-a)/k,0.0,1.0);
      return mix(b,a,h)-k*h*(1.0-h);
    }
    float ribbon(float p) { return pow(.5+.5*cos(p),8.0); }
    void main() {
      vec2 p=area.xy+vec2(gl_FragCoord.x/radii.x, 1.0-gl_FragCoord.y/radii.y)*area.zw;
      float glass=rounded(p,box,radius), d=glass;
      vec2 line=contacts.zw-contacts.xy;
      float along=clamp(dot(p-contacts.xy,line)/max(dot(line,line),.001),0.0,1.0);
      vec2 direction=line/max(length(line),.001);
      // Two menisci remain on the lips just after the waist pinches apart.
      float bead=length(p-contacts.xy-direction*grip*.47*residue)-grip*.73*residue;
      float tail=length(p-contacts.zw+direction*grip*.63*residue)-grip*.82*residue;
      if(residue>.001) {
        float source=rounded(p,emitter,sourceRadius);
        float collar=max(source,length(p-contacts.xy)-grip*1.8);
        d=joinGlass(d,joinGlass(collar,bead,max(.15,grip*residue)),max(.15,grip*.6*residue));
        d=joinGlass(d,tail,max(.15,grip*residue));
      }
      if(connected>.0) {
        float waist=mix(.055,.74,connected);
        float width=grip*mix(1.35,1.1,along)*(1.0-(1.0-waist)*sin(3.14159*along));
        float strand=length(p-contacts.xy-line*along)-width*min(1.0,connected*3.5);
        d=joinGlass(d,strand,max(1.0,grip*1.7*connected));
      }
      float aa=max(.65,fwidth(d));
      vec2 grad=vec2(dFdx(d),-dFdy(d));
      vec2 n=grad/max(.0001,length(grad));
      if(d>aa*1.5 || d < -18.0) {color=vec4(0);return;}
      float bevel=min(16.0,max(4.0,min(box.z,box.w)*.23));
      float depth=clamp(-d/bevel,0.0,1.0);
      vec3 normal=normalize(vec3(n*2.2*pow(1.0-depth,1.65),1));
      vec3 ray=refract(vec3(0,0,-1),normal,1.0/1.5);
      vec2 offset=ray.xy/max(.35,-ray.z)*30.0;
      float u=dot(p-contacts.xy,vec2(.037,-.051))-phase*5.2-speed*.19;
      float k=dot(offset,vec2(.09,.12));
      float c0=ribbon(u+k*.89),c1=ribbon(u+k*.95),c2=ribbon(u+k),c3=ribbon(u+k*1.06),c4=ribbon(u+k*1.13);
      vec3 spectrum=vec3(.72*c0+.28*c1,.18*c1+.64*c2+.18*c3,.27*c3+.73*c4);
      float facing=dot(n,normalize(vec2(-.58,-.8)));
      float lip=exp(-pow((d+1.05)/1.04,2.0));
      float moon=exp(-pow((depth-.24)/.17,2.0));
      float glint=lip*(.45+.62*max(0.0,facing)) + moon*(.19+.74*c2);
      float outer=smoothstep(-1.0,1.0,glass);
      float energy=(1.0-smoothstep(-aa,aa,d))*(glint+outer*.51);
      vec3 pearl=mix(vec3(.62,.72,1.0),vec3(1.0,.93,.84),.5+.5*facing);
      vec3 tint=mix(mix(vec3(.55,.67,.91),vec3(.44,.53,.72),light),pearl,.43+.49*lip);
      color=vec4(tint*(.77+.32*spectrum),clamp(energy,0.0,1.0));
    }`;

  function popupOptics() {
    const canvas=document.createElement('canvas');
    canvas.className='morph-optics';
    const ns='http://www.w3.org/2000/svg';
    const svg=document.createElementNS(ns,'svg');
    svg.setAttribute('class','morph-filament');
    const path=document.createElementNS(ns,'path');
    svg.append(path);
    stage.append(svg,canvas);
    let gl, uniforms, area, pin, available=true;
    function warm() {
      if (!available || uniforms || opaque.matches || reduced.matches) return;
      try {
        gl ||= canvas.getContext('webgl2',{alpha:true,antialias:false,depth:false,stencil:false,premultipliedAlpha:false,powerPreference:'low-power'});
        if (gl) uniforms=createProgram(gl,panelFragment,['area','box','emitter','contacts','radii','radius','sourceRadius','grip','phase','light','speed','connected','residue']);
      } catch { /* Keep the vector filament on platforms without a drawable surface. */ }
      available=!!uniforms;
    }
    canvas.addEventListener('webglcontextlost',e=>{e.preventDefault();uniforms=null;available=false;});
    canvas.addEventListener('webglcontextrestored',()=>{available=true;});
    // Projection onto a rounded rectangle, including its curved corners.
    function nearest(b,x,y) {
      const r=b.r, ax=Math.max(b.x+r,Math.min(b.x+b.w-r,x)), ay=Math.max(b.y+r,Math.min(b.y+b.h-r,y));
      const dx=x-ax,dy=y-ay, f=Math.min(1,r/Math.max(.0001,Math.hypot(dx,dy)));
      return [ax+dx*f,ay+dy*f];
    }
    function prepare(a,b) {
      warm();
      const x=Math.min(a.x,b.x)-22,y=Math.min(a.y,b.y)-22;
      const w=Math.max(a.x+a.w,b.x+b.w)-x+22,h=Math.max(a.y+a.h,b.y+b.h)-y+22;
      area={x,y,w,h};
      pin=nearest(a,b.x+b.w/2,b.y+b.h/2);
      if (uniforms) {
        const ratio=Math.min(devicePixelRatio||1,1.5,1050/Math.max(w,h),Math.sqrt(245000/(w*h)));
        const bw=Math.max(1,Math.round(w*ratio)),bh=Math.max(1,Math.round(h*ratio));
        if(canvas.width!==bw)canvas.width=bw;
        if(canvas.height!==bh)canvas.height=bh;
        gl.viewport(0,0,bw,bh);
        gl.uniform4f(uniforms.area,x,y,w,h);
        gl.uniform4f(uniforms.emitter,a.x+a.w/2,a.y+a.h/2,a.w,a.h);
        gl.uniform1f(uniforms.sourceRadius,a.r);
        gl.uniform2f(uniforms.radii,bw,bh);
      }
      for(const element of [svg,canvas]) {element.style.width=w+'px';element.style.height=h+'px';}
      svg.setAttribute('viewBox','0 0 '+w+' '+h);
    }
    function draw(a,b,t,detach,velocity) {
      const tip=nearest(b,...pin);
      const dx=tip[0]-pin[0],dy=tip[1]-pin[1], gap=Math.hypot(dx,dy);
      const grip=Math.max(5,Math.min(13,Math.min(a.w,a.h)*.29));
      const reach=Math.min(95,Math.max(56,grip*8.4));
      const attach=detach && gap>.35 ? ease(t/.12) : 0;
      const contact=attach*(1-ease((gap-reach*.37)/(reach*.63)));
      const residue=attach*(1-ease((gap-reach*.82)/(reach*.60)))*(1-ease((t-.82)/.18));
      const alpha=ease(t/.10)*Math.min(1,Math.abs(velocity)*.46+Math.sin(Math.PI*t));
      const plane=uniforms&&!opaque.matches?canvas:svg;
      canvas.style.display=plane===canvas?'block':'none';
      svg.style.display=plane===svg&&contact&&!opaque.matches?'block':'none';
      plane.style.transform='translate3d('+(area.x-b.x)+'px,'+(area.y-b.y)+'px,0)';
      plane.style.opacity=alpha;
      if(plane===canvas) {
        gl.uniform4f(uniforms.box,b.x+b.w/2,b.y+b.h/2,b.w,b.h);
        gl.uniform4f(uniforms.contacts,...pin,...tip);
        gl.uniform1f(uniforms.radius,b.r);
        gl.uniform1f(uniforms.grip,grip);
        gl.uniform1f(uniforms.phase,t);
        gl.uniform1f(uniforms.speed,Math.tanh(velocity*.16));
        gl.uniform1f(uniforms.light,Number(document.documentElement.dataset.theme==='light'));
        gl.uniform1f(uniforms.connected,contact);
        gl.uniform1f(uniforms.residue,residue);
        gl.drawArrays(gl.TRIANGLES,0,3);
      } else if(contact) {
        const nx=-dy/gap,ny=dx/gap,point=(along,r)=>(pin[0]-area.x+dx*along+nx*r)+','+(pin[1]-area.y+dy*along+ny*r);
        const end=grip*Math.min(1,contact*3.5),waist=end*contact;
        path.setAttribute('d','M'+point(0,end)+' Q'+point(.5,waist*.25)+' '+point(1,end*.78)
          +' L'+point(1,-end*.78)+' Q'+point(.5,-waist*.25)+' '+point(0,-end)+'Z');
      }
    }
    if(window.requestIdleCallback)requestIdleCallback(warm,{timeout:1800});
    return {prepare,draw};
  }
  const panelOptics=rail && popupOptics();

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
