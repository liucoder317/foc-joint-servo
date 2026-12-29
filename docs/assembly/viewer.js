'use strict';
const $ = id => document.getElementById(id);

function fallback(msg) {
  $('fallback').hidden = false;
  $('fallback').textContent = msg;
  if (typeof media !== 'undefined' && media.cover) {
    $('still').src = media.cover;
    $('still').hidden = false;
  }
  $('save').disabled = true;
}

start().catch(e => {
  console.error(e);
  fallback('无法加载三维模型：' + (e && e.message ? e.message : String(e)));
});

async function start() {
  const T = THREE;
  const V = (x, y, z) => new T.Vector3(x, y, z);
  const rad = Math.PI / 180;
  const clamp = T.MathUtils.clamp;

  const spec = await createReview(T, media);
  const { parts, views, options = [{ name: '', hidden: [] }], control } = spec;
  const byId = new Map(parts.map(p => [p.id, p]));

  document.title = (spec.title || '单关节伺服台架') + ' · 三维评审';
  $('product').textContent = spec.title || 'foc-joint-servo · 单关节伺服台架';
  $('version').textContent = spec.version || '';
  $('version').hidden = !spec.version;
  $('units').textContent = '单位 ' + (spec.unit || 'mm');
  if (/\/demos\/foc-joint-review\.html$/i.test(location.pathname)) $('backHome').hidden = false;

  const scene = new T.Scene();
  const camera = new T.OrthographicCamera();
  const center = V(0, 0, 0);
  const pan = V(0, 0, 0);

  const poses = [
    ['立体', null],
    ['正面', [0, 0]],
    ['左侧', [-90, 0]],
    ['右侧', [90, 0]],
    ['背面', [180, 0]]
  ];
  const modeMeta = [
    ['solid', '装配'],
    ['cutaway', '90° 剖切'],
    ['ghost', '透视'],
    ['explode', '分解']
  ];

  // Register parts & clone materials for highlight/ghost/isolate
  const pickMeshes = [];
  for (const p of parts) {
    p.home = p.object.position.clone();
    p.shapes = [];
    p.object.userData.partId = p.id;
    scene.add(p.object);
    p.object.traverse(m => {
      m.userData.partId = p.id;
      if (m.isMesh || m.isLine || m.isPoints) {
        const orig = m.material;
        const origArr = Array.isArray(orig) ? orig : [orig];
        const clonedArr = origArr.map(mat => {
          const c = mat.clone();
          c.userData._op = mat.opacity ?? 1;
          c.userData._tr = !!mat.transparent;
          c.userData._dw = mat.depthWrite !== false;
          c.userData._em = mat.emissive ? mat.emissive.getHex() : null;
          c.userData._ei = mat.emissiveIntensity ?? 0;
          return c;
        });
        const cloned = Array.isArray(orig) ? clonedArr : clonedArr[0];
        p.shapes.push({ m, orig, cloned, origArr, clonedArr });
        if (m.isMesh) pickMeshes.push(m);
      }
    });
  }

  // Renderer + Procedural Studio Panorama (matches 42EM64 lab lighting quality)
  const vp = $('viewport');
  let renderer;
  try {
    renderer = new T.WebGLRenderer({ canvas: $('canvas'), antialias: true, alpha: true, preserveDrawingBuffer: true });
  } catch (e) {
    fallback('当前浏览器未开启 WebGL 2，请开启硬件加速后重新打开。');
    return;
  }
  $('canvas').addEventListener('webglcontextlost', () => fallback('图形上下文已丢失，请刷新页面。'));
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
  renderer.toneMapping = T.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.06;

  // High-contrast procedural equirectangular studio reflection map
  {
    const map = document.createElement('canvas');
    map.width = 768; map.height = 384;
    const ctx = map.getContext('2d');
    const g = ctx.createLinearGradient(0, 0, 0, 384);
    for (const [pos, col] of [
      [0, '#eef4ff'], [0.2, '#b3c1cf'], [0.44, '#607083'],
      [0.5, '#182332'], [0.59, '#c4d3dc'], [0.95, '#61788e'], [1, '#40516b']
    ]) g.addColorStop(pos, col);
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, 768, 384);
    for (const [x, y, rw, rh, c] of [
      [0, 35, 115, 129, '#fff'], [130, 42, 30, 160, '#273948'], [181, 44, 92, 160, '#fff'],
      [320, 60, 34, 165, '#e8f1ff'], [422, 22, 92, 130, '#fff'], [531, 38, 70, 180, '#172538'],
      [621, 60, 26, 176, '#fff'], [692, 50, 70, 140, '#fff']
    ]) {
      ctx.fillStyle = c;
      ctx.fillRect(x, y, rw, rh);
    }
    const pano = new T.CanvasTexture(map);
    pano.colorSpace = T.SRGBColorSpace;
    pano.mapping = T.EquirectangularReflectionMapping;
    scene.environment = pano;
    scene.environmentIntensity = 1.08;
  }
  scene.add(new T.HemisphereLight(0xf6faff, 0x9fb0c4, 0.42));
  for (const [col, inten, x, y, z] of [
    [0xfff1d9, 2.05, -5, 8, 6],
    [0xd1eaff, 1.45, 7, 3, 4],
    [0xffffff, 1.55, -2, 4, -7]
  ]) {
    const dl = new T.DirectionalLight(col, inten);
    dl.position.set(x, y, z);
    scene.add(dl);
  }

  // State
  let view = views.find(v => '#' + v.id === location.hash) || views[0];
  let variant = 0;
  let mode = 'solid';
  let explodeRatio = 1;
  let explodeAnimating = false;
  let explodeTarget = 0;
  let marks = true;
  let asideTab = 'specs';
  let selectedId = null;
  let soloId = null;
  const hiddenSet = new Set();
  const ghostSet = new Set();
  let yaw = -31, pitch = 30, zoom = 1, poseIdx = 0;
  let w = 1, h = 1, baseHeight = 1, span = 1;
  let pending = false;

  // Helpers
  const mkBtn = (parent, label, onClick, title = '') => {
    const b = document.createElement('button');
    b.type = 'button';
    b.textContent = label;
    b.onclick = onClick;
    if (title) b.title = title;
    parent.append(b);
    return b;
  };
  const setActiveIn = (container, idx) => {
    Array.from(container.children).forEach((b, i) => {
      b.classList.toggle('on', i === idx);
      b.setAttribute('aria-pressed', String(i === idx));
    });
  };

  // Build static UI chrome
  const chapterBtns = views.map(v => mkBtn($('topChapters'), v.name, () => {
    stopSpin();
    if (location.hash === '#' + v.id) showView(v);
    else location.hash = v.id;
  }));
  poses.forEach(([name], i) => mkBtn($('pose'), name, () => orient(i)));
  modeMeta.forEach(([k, name]) => mkBtn($('mode'), name, () => {
    stopSpin();
    mode = k;
    if (k === 'explode' && explodeRatio < 0.05) {
      explodeRatio = 1;
      $('explodeSlider').value = '100';
      $('explodeOut').textContent = '100%';
    }
    arrange(true);
  }));
  options.forEach((o, i) => mkBtn($('options'), o.name, () => {
    stopSpin();
    variant = i;
    arrange(true);
  }));

  const labelBtn = mkBtn($('toggles'), '标注', () => {
    marks = !marks;
    labelBtn.classList.toggle('on', marks);
    fit();
    draw();
  });
  const refBtn = mkBtn($('toggles'), '参考图', () => {
    if (!media.cover) return;
    $('picture').src = media.cover;
    $('legend').textContent = '单关节台架静态参考图（独立于当前角度与拆解状态）。';
    $('reference').showModal();
  });
  refBtn.hidden = !media.cover;
  $('closeRef').onclick = () => $('reference').close();

  mkBtn($('zoom'), '−', () => magnify(1 / 1.2), '缩小');
  const scaleBtn = mkBtn($('zoom'), '100%', () => orient(0), '复位视角');
  scaleBtn.id = 'scale';
  mkBtn($('zoom'), '+', () => magnify(1.2), '放大');

  for (const [label, deg] of [['0°', 0], ['90°', 90], ['180°', 180]]) {
    mkBtn($('quickDeg'), label, () => {
      stopSpin();
      $('slider').value = String(deg);
      onAngleChange();
    });
  }

  // Camera math
  function cameraAxes() {
    const a = yaw * rad, b = pitch * rad, c = Math.cos(b);
    camera.position.copy(center).addScaledVector(V(Math.sin(a) * c, Math.sin(b), Math.cos(a) * c), span * 4);
    camera.lookAt(center);
    camera.updateMatrixWorld();
  }

  const baseVisibleParts = () => parts.filter(p => p._baseVisible);
  const visibleParts = () => parts.filter(p => p.object.visible);

  function fit() {
    const box = new T.Box3();
    scene.updateMatrixWorld(true);
    const list = visibleParts().length ? visibleParts() : baseVisibleParts();
    for (const p of list) box.expandByObject(p.object);
    if (box.isEmpty() || !Number.isFinite(box.min.x + box.max.x)) return;
    span = Math.max(box.getSize(V()).length(), 0.001);
    box.getCenter(center);
    cameraAxes();

    const bounds = new T.Box3();
    const m = new T.Matrix4();
    for (const p of list) {
      for (const { m: obj } of p.shapes) {
        if (!obj.visible) continue;
        if (!obj.geometry.boundingBox) obj.geometry.computeBoundingBox();
        m.multiplyMatrices(camera.matrixWorldInverse, obj.matrixWorld);
        bounds.union(obj.geometry.boundingBox.clone().applyMatrix4(m));
      }
    }
    if (!bounds.isEmpty()) {
      const size = bounds.getSize(V());
      center.copy(bounds.getCenter(V()).applyMatrix4(camera.matrixWorld));
      const padX = marks && w > 580 ? Math.min(165, w * 0.21) : w * 0.08;
      const topPad = 62, botPad = $('angleDock').hidden && $('explodeDock').hidden ? 62 : 112;
      const availH = Math.max(120, h - topPad - botPad);
      baseHeight = Math.max(
        size.y * h / availH * 1.06,
        size.x * h / Math.max(120, w - 2 * padX) * 1.04,
        span * 0.08
      );
    }
    pan.set(0, 0, 0);
    zoom = 1;
  }

  function applyPositionsAndMaterials() {
    const ex = mode === 'explode' ? explodeRatio : 0;
    const ang = Number($('slider').value || 0);
    for (const p of parts) {
      const o = p.object;
      o.position.copy(p.home);
      if (ex > 0 && p.spread) o.position.addScaledVector(V(...p.spread), ex);
      o.visible = (!view.parts || view.parts.includes(p.id)) && !(options[variant].hidden || []).includes(p.id);
    }
    if (control) control.set(ang);
    spec.onState?.({ view, mode, explodeRatio: ex, option: options[variant], amount: ang });

    for (const p of parts) {
      p._baseVisible = p.object.visible;
      const blocked = (soloId && p.id !== soloId) || hiddenSet.has(p.id);
      p.object.visible = p._baseVisible && !blocked;
      if (!p.object.visible) continue;

      const isSelected = selectedId === p.id;
      const isGhost = ghostSet.has(p.id) || (p.shell && mode === 'ghost');
      const isDim = selectedId && !isSelected && !soloId;

      for (const s of p.shapes) {
        if (!isSelected && !isGhost && !isDim) {
          s.m.material = s.orig;
          continue;
        }
        s.m.material = s.cloned;
        for (const mat of s.clonedArr) {
          mat.opacity = mat.userData._op;
          mat.transparent = mat.userData._tr;
          mat.depthWrite = mat.userData._dw;
          if (mat.emissive && mat.userData._em !== null) {
            mat.emissive.setHex(mat.userData._em);
            mat.emissiveIntensity = mat.userData._ei;
          }
          if (isGhost) {
            mat.transparent = true;
            mat.opacity = mat.userData._op * 0.18;
            mat.depthWrite = false;
          } else if (isDim) {
            mat.transparent = true;
            mat.opacity = mat.userData._op * 0.34;
            mat.depthWrite = false;
          }
          if (isSelected && mat.emissive) {
            mat.emissive.setHex(0x0f766e);
            mat.emissiveIntensity = 0.36;
          }
          mat.needsUpdate = true;
        }
      }
    }
  }

  function updateInspectorText() {
    const idx = views.indexOf(view);
    const ang = Number($('slider').value || 0);
    $('position').textContent = `章节 ${String(idx + 1).padStart(2, '0')} / ${String(views.length).padStart(2, '0')}`;
    $('pageInd').textContent = `${String(idx + 1).padStart(2, '0')} / ${String(views.length).padStart(2, '0')}`;
    $('prevChap').disabled = idx <= 0;
    $('nextChap').disabled = idx >= views.length - 1;

    $('headline').textContent = view.title || view.name;
    $('intro').textContent = view.description || '';
    const hl = typeof view.highlight === 'function' ? view.highlight(options[variant], ang) : '';
    $('engHighlight').textContent = hl;
    $('engHighlight').hidden = !hl;
    $('options').hidden = options.length < 2 || view.id !== 'assembly';

    const rows = typeof view.facts === 'function' ? view.facts(options[variant], ang) : view.facts;
    $('facts').replaceChildren();
    for (const [k, v] of rows || []) {
      const d = document.createElement('div');
      const dt = document.createElement('dt'); dt.textContent = k;
      const dd = document.createElement('dd'); dd.textContent = v;
      d.append(dt, dd);
      $('facts').append(d);
    }
    $('note').hidden = !view.note;
    $('pending').textContent = view.note || '';

    $('readout').textContent = `${ang}°`;
    $('elecOut').textContent = `θ_e ${(ang * 4) % 360}°`;
    const showAngle = !!(control && (!control.views || control.views.includes(view.id)));
    $('angleDock').hidden = !showAngle;
    $('explodeDock').hidden = mode !== 'explode';
  }

  function renderPartInventory() {
    const base = baseVisibleParts();
    $('partStatus').textContent = soloId
      ? `单独查看：${byId.get(soloId)?.name || ''}`
      : hiddenSet.size
      ? `已隐藏 ${hiddenSet.size} 组零件`
      : `当前视图共 ${base.length} 组零件`;

    const card = $('pickCard');
    if (selectedId && byId.get(selectedId)?._baseVisible) {
      const p = byId.get(selectedId);
      const isSolo = soloId === selectedId;
      const isGh = ghostSet.has(selectedId);
      const isHid = hiddenSet.has(selectedId);
      card.hidden = false;
      card.innerHTML =
        `<h3><span>${p.name}</span><button type="button" id="closePick" style="padding:1px 6px;font-size:11px">✕</button></h3>` +
        `<p>${p.detail || ''}</p>` +
        `<div class="pick-ops">` +
        `<button type="button" id="opSolo" class="${isSolo ? 'on' : ''}">单独查看</button>` +
        `<button type="button" id="opGhost" class="${isGh ? 'on' : ''}">半透明</button>` +
        `<button type="button" id="opHide" class="${isHid ? 'on' : ''}">${isHid ? '恢复显示' : '隐藏'}</button>` +
        `</div>`;
      $('closePick').onclick = () => { selectedId = null; arrange(false); };
      $('opSolo').onclick = () => { soloId = soloId === selectedId ? null : selectedId; arrange(false); };
      $('opGhost').onclick = () => { if (ghostSet.has(selectedId)) ghostSet.delete(selectedId); else ghostSet.add(selectedId); arrange(false); };
      $('opHide').onclick = () => {
        if (hiddenSet.has(selectedId)) hiddenSet.delete(selectedId); else hiddenSet.add(selectedId);
        if (soloId === selectedId) soloId = null;
        arrange(false);
      };
    } else {
      card.hidden = true;
    }

    const list = $('parts');
    list.replaceChildren();
    base.forEach((p, idx) => {
      const isOn = selectedId === p.id;
      const isMuted = hiddenSet.has(p.id) || (soloId && soloId !== p.id);
      const row = document.createElement('div');
      row.className = 'part-row' + (isOn ? ' on' : '') + (isMuted ? ' muted' : '');
      const mainBtn = document.createElement('button');
      mainBtn.type = 'button';
      mainBtn.className = 'part-main';
      mainBtn.innerHTML = `<span class="part-num">${String(idx + 1).padStart(2, '0')}</span>${p.name}`;
      mainBtn.onclick = () => { selectedId = selectedId === p.id ? null : p.id; arrange(false); };

      const visBtn = document.createElement('button');
      visBtn.type = 'button';
      visBtn.className = 'part-vis';
      visBtn.title = isMuted ? '显示零件' : '隐藏零件';
      visBtn.textContent = isMuted ? '○' : '●';
      visBtn.onclick = () => {
        soloId = null;
        if (hiddenSet.has(p.id)) hiddenSet.delete(p.id); else hiddenSet.add(p.id);
        arrange(false);
      };
      row.append(mainBtn, visBtn);
      list.append(row);
    });
  }

  function arrange(refit = false) {
    applyPositionsAndMaterials();
    if (selectedId && !byId.get(selectedId)?._baseVisible) selectedId = null;
    if (soloId && !byId.get(soloId)?._baseVisible) soloId = null;
    updateInspectorText();
    renderPartInventory();
    setActiveIn($('options'), variant);
    setActiveIn($('mode'), modeMeta.findIndex(([k]) => k === mode));
    setActiveIn($('topChapters'), views.indexOf(view));
    labelBtn.classList.toggle('on', marks);
    if (refit) fit();
    draw();
  }

  // 1D collision-relaxed leader labels (no overlap, no clipping)
  function renderLabels() {
    const svg = $('marks');
    svg.replaceChildren();
    svg.setAttribute('viewBox', `0 0 ${w} ${h}`);
    if (!marks && !selectedId) return;

    const narrow = w < 560;
    const pad = narrow ? 8 : 16;
    const font = narrow ? 10.5 : 12;
    const gap = narrow ? 26 : 32;
    const topLim = 62;
    const botLim = h - ($('angleDock').hidden && $('explodeDock').hidden ? 56 : 112);

    const drawEl = (tag, attr, str) => {
      const el = document.createElementNS('http://www.w3.org/2000/svg', tag);
      for (const [k, v] of Object.entries(attr)) el.setAttribute(k, v);
      if (str != null) el.textContent = str;
      svg.append(el);
      return el;
    };

    const cols = [[], []];
    const ids = selectedId ? [selectedId] : (view.labels || visibleParts().map(p => p.id));
    for (const id of ids) {
      const p = byId.get(id);
      if (!p || !p.object.visible) continue;
      const a = p.object.localToWorld(V(...(view.anchors?.[id] || p.anchor || [0, 0, 0]))).project(camera);
      if (Math.max(Math.abs(a.x), Math.abs(a.y), Math.abs(a.z)) > 1) continue;
      const side = Math.abs(a.x) < 0.08 ? Number(cols[1].length < cols[0].length) : Number(a.x > 0);
      const maxPerCol = Math.max(1, Math.floor((botLim - topLim) / gap));
      if (cols[side].length < Math.min(maxPerCol, narrow && !selectedId ? 3 : maxPerCol)) {
        cols[side].push({ id, x: (a.x + 1) * w / 2, y: (1 - a.y) * h / 2, name: p.name });
      }
    }

    cols.forEach((col, side) => {
      col.sort((a, b) => a.y - b.y);
      col.forEach((it, i) => { it.ry = Math.max(it.y, i ? col[i - 1].ry + gap : topLim + 12); });
      for (let i = col.length - 1; i >= 0; i--) {
        const it = col[i];
        it.ry = Math.min(it.ry, i < col.length - 1 ? col[i + 1].ry - gap : botLim - 12);
        const est = [...it.name].reduce((acc, ch) => acc + (ch.charCodeAt(0) > 255 ? font : font * 0.6), 0) + 20;
        const bw = Math.min(w * 0.34, Math.max(76, Math.round(est)));
        const left = side ? w - pad - bw : pad;
        const edgeX = side ? left : left + bw;
        const isSel = selectedId === it.id;
        const strokeCol = isSel ? '#0f766e' : '#64748b';
        drawEl('polyline', {
          points: `${edgeX},${it.ry} ${edgeX + (side ? -12 : 12)},${it.ry} ${it.x},${it.y}`,
          stroke: strokeCol, 'stroke-width': isSel ? 1.6 : 1.15, fill: 'none'
        });
        drawEl('circle', { cx: it.x, cy: it.y, r: 3.6, fill: '#0f766e', stroke: '#fff', 'stroke-width': 1.5 });
        drawEl('rect', {
          x: left, y: it.ry - 12, width: bw, height: 24, rx: 6,
          fill: isSel ? '#0f766e' : 'rgba(255,255,255,0.95)',
          stroke: isSel ? '#0f766e' : '#cbd5e1', 'stroke-width': 1
        });
        const txt = drawEl('text', {
          x: left + bw / 2, y: it.ry + font * 0.35, 'font-size': font, 'font-weight': 600,
          'font-family': 'Segoe UI, Microsoft YaHei UI, sans-serif', 'text-anchor': 'middle',
          fill: isSel ? '#fff' : '#1e293b'
        }, it.name);
        if (txt.getComputedTextLength() > bw - 10) {
          txt.setAttribute('textLength', bw - 10);
          txt.setAttribute('lengthAdjust', 'spacingAndGlyphs');
        }
      }
    });
  }

  function render() {
    pending = false;
    cameraAxes();
    const height = baseHeight / zoom;
    const width = height * w / Math.max(1, h);
    const dx = pan.x * height, dy = pan.y * height;
    camera.left = -width / 2 + dx;
    camera.right = width / 2 + dx;
    camera.top = height / 2 + dy;
    camera.bottom = -height / 2 + dy;
    camera.near = span * 0.01;
    camera.far = span * 10;
    camera.updateProjectionMatrix();
    renderer.render(scene, camera);
    renderLabels();
    scaleBtn.textContent = Math.round(zoom * 100) + '%';
    setActiveIn($('pose'), poseIdx);
  }

  function draw() {
    if (!pending) { pending = true; requestAnimationFrame(render); }
  }

  function orient(i) {
    poseIdx = i;
    [yaw, pitch] = poses[i][1] || view.pose || [-31, 30];
    fit();
    draw();
  }

  function magnify(f) {
    zoom = clamp(zoom * f, 0.35, 6);
    draw();
  }

  function setAsideTab(t) {
    asideTab = t;
    $('tabSpecs').classList.toggle('on', t === 'specs');
    $('tabParts').classList.toggle('on', t === 'parts');
    $('paneSpecs').hidden = t !== 'specs';
    $('paneParts').hidden = t !== 'parts';
  }
  $('tabSpecs').onclick = () => setAsideTab('specs');
  $('tabParts').onclick = () => setAsideTab('parts');

  $('restoreParts').onclick = () => {
    soloId = null; selectedId = null; hiddenSet.clear(); ghostSet.clear();
    arrange(false);
  };

  function showView(v) {
    stopSpin();
    explodeAnimating = false;
    view = v;
    selectedId = null;
    soloId = null;
    hiddenSet.clear();
    ghostSet.clear();
    mode = v.mode || 'solid';
    explodeRatio = mode === 'explode' ? 1 : 0;
    $('explodeSlider').value = String(Math.round(explodeRatio * 100));
    $('explodeOut').textContent = Math.round(explodeRatio * 100) + '%';
    marks = v.marks ?? true;
    poseIdx = 0;
    [yaw, pitch] = v.pose || [-31, 30];
    setAsideTab('specs');
    arrange(true);
    $('asideBody').scrollTop = 0;
  }

  // Angle spin animation + Continuous explode animation
  let spinFrame = 0, spinLast = 0;
  function onAngleChange() {
    applyPositionsAndMaterials();
    updateInspectorText();
    draw();
  }
  function spinTick(now) {
    if (!spinLast) spinLast = now;
    const dt = now - spinLast;
    if (dt >= 33) {
      $('slider').value = String((Number($('slider').value) + Math.max(1, Math.round(dt * 0.06))) % 360);
      onAngleChange();
      spinLast = now;
    }
    spinFrame = requestAnimationFrame(spinTick);
  }
  function stopSpin() {
    if (spinFrame) { cancelAnimationFrame(spinFrame); spinFrame = 0; }
    spinLast = 0;
    $('motion').setAttribute('aria-pressed', 'false');
    $('motion').textContent = '▶';
  }
  $('motion').onclick = () => {
    if (spinFrame) { stopSpin(); return; }
    $('motion').setAttribute('aria-pressed', 'true');
    $('motion').textContent = '❚❚';
    spinFrame = requestAnimationFrame(spinTick);
  };
  $('slider').oninput = () => { stopSpin(); onAngleChange(); };

  let exLast = 0;
  function explodeTick(now) {
    if (!explodeAnimating) return;
    if (!exLast) exLast = now;
    const dt = Math.min(0.05, (now - exLast) / 1000);
    exLast = now;
    const step = dt * 1.45;
    if (Math.abs(explodeTarget - explodeRatio) <= step) {
      explodeRatio = explodeTarget;
      explodeAnimating = false;
      $('explodeAnim').setAttribute('aria-pressed', 'false');
    } else {
      explodeRatio += Math.sign(explodeTarget - explodeRatio) * step;
    }
    $('explodeSlider').value = String(Math.round(explodeRatio * 100));
    $('explodeOut').textContent = Math.round(explodeRatio * 100) + '%';
    applyPositionsAndMaterials();
    draw();
    if (explodeAnimating) requestAnimationFrame(explodeTick);
  }
  $('explodeSlider').oninput = () => {
    explodeAnimating = false;
    $('explodeAnim').setAttribute('aria-pressed', 'false');
    explodeRatio = Number($('explodeSlider').value) / 100;
    $('explodeOut').textContent = Math.round(explodeRatio * 100) + '%';
    applyPositionsAndMaterials();
    draw();
  };
  $('explodeAnim').onclick = () => {
    explodeTarget = explodeRatio > 0.5 ? 0 : 1;
    explodeAnimating = true;
    exLast = 0;
    $('explodeAnim').setAttribute('aria-pressed', 'true');
    requestAnimationFrame(explodeTick);
  };

  $('prevChap').onclick = () => {
    const idx = views.indexOf(view);
    if (idx > 0) location.hash = views[idx - 1].id;
  };
  $('nextChap').onclick = () => {
    const idx = views.indexOf(view);
    if (idx >= 0 && idx < views.length - 1) location.hash = views[idx + 1].id;
  };

  // Pointer Orbit / Pan / Zoom / Raycast Pick
  const raycaster = new T.Raycaster();
  const ndc = new T.Vector2();
  function pickAt(clientX, clientY) {
    const rect = vp.getBoundingClientRect();
    ndc.x = ((clientX - rect.left) / Math.max(1, rect.width)) * 2 - 1;
    ndc.y = -((clientY - rect.top) / Math.max(1, rect.height)) * 2 + 1;
    raycaster.setFromCamera(ndc, camera);
    const active = pickMeshes.filter(m => m.visible && byId.get(m.userData.partId)?.object.visible);
    const hits = raycaster.intersectObjects(active, false);
    return hits.length ? hits[0].object.userData.partId : null;
  }

  const contacts = new Map();
  let downPos = null, dragged = false;
  vp.oncontextmenu = e => e.preventDefault();
  vp.onwheel = e => { e.preventDefault(); magnify(Math.exp(-clamp(e.deltaY, -200, 200) * 0.0018)); };
  vp.onpointerdown = e => {
    vp.setPointerCapture(e.pointerId);
    contacts.set(e.pointerId, e);
    if (contacts.size === 1) { downPos = { x: e.clientX, y: e.clientY, btn: e.button }; dragged = false; }
  };
  vp.onpointermove = e => {
    const prev = contacts.get(e.pointerId);
    if (!prev) {
      const pid = pickAt(e.clientX, e.clientY);
      vp.classList.toggle('hover-part', !!pid);
      if (pid) { $('hoverTip').hidden = false; $('hoverTip').textContent = byId.get(pid).name; }
      else $('hoverTip').hidden = true;
      return;
    }
    const dx = e.clientX - prev.clientX, dy = e.clientY - prev.clientY;
    contacts.set(e.pointerId, e);
    if (downPos && Math.hypot(e.clientX - downPos.x, e.clientY - downPos.y) > 4) dragged = true;
    if (contacts.size === 2) {
      const q = [...contacts.values()].find(c => c.pointerId !== e.pointerId);
      const dist = t => Math.max(1, Math.hypot(t.clientX - q.clientX, t.clientY - q.clientY));
      magnify(dist(e) / dist(prev));
      pan.x -= dx / (2 * h * zoom); pan.y += dy / (2 * h * zoom);
    } else if (e.buttons === 2 || e.shiftKey) {
      pan.x -= dx / (h * zoom); pan.y += dy / (h * zoom); draw();
    } else {
      yaw -= dx * 0.42; pitch = clamp(pitch + dy * 0.42, -89, 89); poseIdx = -1; draw();
    }
  };
  vp.onpointerleave = () => { $('hoverTip').hidden = true; vp.classList.remove('hover-part'); };
  vp.onpointerup = e => {
    const wasClick = !dragged && downPos && downPos.btn === 0 && contacts.size === 1;
    contacts.delete(e.pointerId);
    if (!wasClick) return;
    const pid = pickAt(e.clientX, e.clientY);
    selectedId = pid === selectedId ? null : pid;
    if (selectedId) setAsideTab('parts');
    arrange(false);
  };
  vp.onpointercancel = vp.onlostpointercapture = e => contacts.delete(e.pointerId);
  vp.onkeydown = e => {
    const arrows = { ArrowUp: [0, 15], ArrowDown: [0, -15], ArrowRight: [-15, 0], ArrowLeft: [15, 0] };
    if (Object.hasOwn(arrows, e.key)) { yaw += arrows[e.key][0]; pitch = clamp(pitch + arrows[e.key][1], -89, 89); poseIdx = -1; draw(); }
    else if (e.key === '0') orient(0);
    else if (e.key === 'Escape') { selectedId = null; arrange(false); }
    else if (['+', '=', '-'].includes(e.key)) magnify(e.key === '-' ? 1 / 1.15 : 1.15);
    else return;
    e.preventDefault();
  };

  // High-Res PNG Export
  $('save').onclick = async () => {
    const btn = $('save');
    btn.disabled = true;
    try {
      render();
      const out = document.createElement('canvas');
      const s = Math.min(3, Math.max(1.5, 1900 / Math.max(1, w)));
      const W = Math.max(640, w), dx = (W - w) / 2, pad = 24;
      out.width = Math.round(W * s); out.height = Math.round((h + 116) * s);
      const ctx = out.getContext('2d');
      ctx.scale(s, s);
      ctx.fillStyle = '#f6f8fb'; ctx.fillRect(0, 0, W, h + 116);
      ctx.drawImage($('canvas'), dx, 56, w, h);
      if ($('marks').childElementCount) {
        const svg = $('marks').cloneNode(true);
        svg.setAttribute('width', Math.round(w * s)); svg.setAttribute('height', Math.round(h * s));
        const img = new Image();
        img.src = 'data:image/svg+xml;charset=utf-8,' + encodeURIComponent(new XMLSerializer().serializeToString(svg));
        await img.decode();
        ctx.drawImage(img, dx, 56, w, h);
      }
      ctx.fillStyle = '#111827';
      ctx.font = '700 17px "Segoe UI","Microsoft YaHei UI",sans-serif';
      ctx.fillText(`${spec.title}   /   ${view.name}`, pad, 26, W - 2 * pad);
      ctx.fillStyle = '#475569';
      ctx.font = '500 12px "Segoe UI","Microsoft YaHei UI",sans-serif';
      const modeName = modeMeta.find(([k]) => k === mode)?.[1] || '';
      ctx.fillText([options[variant].name, modeName, `θ_m ${$('slider').value}°`, `${Math.round(zoom * 100)}%`].filter(Boolean).join('   ·   '), pad, 46, W - 2 * pad);
      ctx.fillStyle = '#64748b';
      ctx.fillText(view.note || '', pad, h + 92, W - 2 * pad);
      const blob = await new Promise(r => out.toBlob(r, 'image/png'));
      const a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = `foc-joint_${view.id}.png`;
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 60000);
    } finally {
      btn.disabled = false;
    }
  };

  function resize() {
    w = Math.max(1, vp.clientWidth);
    h = Math.max(1, vp.clientHeight);
    renderer.setSize(w, h, false);
    fit();
    draw();
  }

  document.addEventListener('visibilitychange', () => { if (document.hidden) stopSpin(); });
  w = Math.max(1, vp.clientWidth);
  h = Math.max(1, vp.clientHeight);
  renderer.setSize(w, h, false);
  showView(view);
  new ResizeObserver(resize).observe(vp);
  window.addEventListener('hashchange', () => {
    const v = views.find(x => '#' + x.id === location.hash);
    if (v && v !== view) showView(v);
  });
}
