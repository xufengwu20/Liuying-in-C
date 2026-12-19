(() => {
  'use strict';

  /* Exact mirror of RobinKey enum in core/live_app.h */
  const K = Object.fromEntries(
    ['NONE','ESC','LEFT','RIGHT','ENTER','G','U','SPACE','P','H','J','K','O',
     '1','2','3','4','5','6','7','BACKSPACE','X','I','L','B','A','F','M','T',
     'F1','F2','F3','F4','HOME','R','0'].map((k, i) => [k, i])
  );
  const TIERS = ['Auto', 'Ultra', 'High', 'Medium', 'Low'];
  const TIER_DPR = [2.0, 2.0, 2.0, 1.5, 1.0];
  const TOGGLE_KEYS = new Set(['H', 'J', 'K', 'O', 'L', 'A', 'M', 'T', 'SPACE']);

  const CAM_PRESETS = [['Full',0,'F1'], ['Waist',1,'F2'], ['Face',2,'F3'], ['Behind',3,'F4']];
  const CAM_ACTIONS = [['Reset','R','R'], ['Follow Head','T','T','btn-follow']];
  const MOODS = ['Calm', 'Warm', 'Cheerful', 'Serious', 'Urgent', 'Concerned', 'Surprised'];
  const GESTURE_ACTIONS = [['Release','U','U'], ['Idle','I','I'], ['Stop','X','X']];
  const SWITCHES = [
    ['Look Cam','L','L','btn-look',1], ['Auto Blink','A','A','btn-auto-blink',1],
    ['Blink Now','B','B'], ['Face Pose','F','F','btn-face'],
    ['Mouth Test','M','M','btn-mouth'], ['Pause','SPACE','Spc','btn-pause'],
    ['Skirt Hand','H','H','btn-sk-hand'], ['Skirt Arm','J','J','btn-sk-fore'],
    ['Eye Squash','K','K','btn-eye-sq'], ['Eye Glance','O','O','btn-eye-gl'],
  ];

  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), gestureSelect = $('gesture-select');
  const tierSelect = $('tier-select'), drawer = $('drawer'), drawerToggle = $('drawer-toggle');

  let Module = null, api = null, ready = false, texStat = '';

  const setProgress = (f, stage, bytes) => {
    const pct = Math.max(0, Math.min(100, Math.round(f * 100)));
    $('progress-fill').style.width = `${pct}%`;
    $('progress-pct').textContent = `${pct}%`;
    if (stage !== undefined) $('loading-stage').textContent = stage;
    if (bytes !== undefined) $('loading-bytes').textContent = bytes;
  };
  const showError = (msg) => {
    $('loading-error').textContent = msg;
    $('loading-error').classList.add('visible');
    $('loading-stage').textContent = 'Unable to start viewer';
  };
  const fmtMB = (b) => `${(b / 1048576).toFixed(1)} MB`;

  function buildControls() {
    const mkBtn = (label, { kbd, id, active, title, onClick, dataset } = {}) => {
      const b = document.createElement('button');
      b.className = active ? 'btn active' : 'btn';
      if (id) b.id = id;
      if (title) b.title = title;
      if (dataset) Object.assign(b.dataset, dataset);
      b.innerHTML = kbd ? `${label} <span class="kbd">${kbd}</span>` : label;
      if (onClick) b.addEventListener('click', onClick);
      return b;
    };
    CAM_PRESETS.forEach(([l, i, k]) => $('cam-presets').append(
      mkBtn(l, { title: `${l} (${k})`, onClick: () => { if (ready) { api.preset(i); refreshHud(); } } })
    ));
    MOODS.forEach((l, i) => $('mood-chips').append(
      mkBtn(`<span class="kbd">${i + 1}</span> ${l}`, { onClick: () => { if (ready) { api.mood(i); refreshHud(); } } })
    ));
    for (const [id, list] of [['cam-actions', CAM_ACTIONS], ['gesture-actions', GESTURE_ACTIONS], ['switch-grid', SWITCHES]])
      list.forEach(([label, key, kbd, bid, active]) => $(id).append(mkBtn(label, { kbd, id: bid, active, dataset: { key } })));
  }

  async function fetchBin(url, onBytes, retries = 3) {
    let lastErr;
    for (let attempt = 0; attempt < retries; attempt++) {
      let got = 0;
      try {
        const res = await fetch(url);
        if (!res.ok) throw new Error(`HTTP ${res.status} fetching ${url}`);
        if (!res.body?.getReader) {
          const buf = new Uint8Array(await res.arrayBuffer());
          onBytes(buf.byteLength);
          return buf;
        }
        const len = parseInt(res.headers.get('content-length') || '0', 10);
        const reader = res.body.getReader(), chunks = [];
        for (;;) {
          const { done, value } = await reader.read();
          if (done) break;
          chunks.push(value); got += value.byteLength; onBytes(value.byteLength);
        }
        const out = new Uint8Array(Math.max(len, got));
        let off = 0;
        for (let i = 0; i < chunks.length; i++) {
          out.set(chunks[i], off); off += chunks[i].byteLength; chunks[i] = null;
        }
        return off === out.byteLength ? out : out.subarray(0, off);
      } catch (err) {
        lastErr = err;
        if (got) onBytes(-got);
        if (attempt + 1 < retries) await new Promise((r) => setTimeout(r, 400 * (attempt + 1)));
      }
    }
    throw lastErr;
  }

  function downscaleImg(img, maxDim) {
    const w = img.naturalWidth || img.width, h = img.naturalHeight || img.height;
    const s = maxDim / Math.max(w, h);
    const c = document.createElement('canvas');
    c.width = Math.max(1, Math.round(w * s)); c.height = Math.max(1, Math.round(h * s));
    c.getContext('2d')?.drawImage(img, 0, 0, c.width, c.height);
    return c;
  }

  function loadImgFromBlob(blob) {
    return new Promise((resolve, reject) => {
      const url = URL.createObjectURL(blob), img = new Image();
      img.decoding = 'async';
      img.onload = () => { URL.revokeObjectURL(url); resolve(img); };
      img.onerror = () => { URL.revokeObjectURL(url); reject(new Error('Image decode failed')); };
      img.src = url;
    });
  }

  function syncCanvasSize() {
    const rect = canvas.getBoundingClientRect();
    const maxDpr = (api?.maxDpr?.() > 0.25 ? api.maxDpr() : TIER_DPR[api ? api.getTier() : 0]) || 2.0;
    const dpr = Math.min(window.devicePixelRatio || 1, maxDpr);
    const w = Math.max(1, Math.round(rect.width * dpr)), h = Math.max(1, Math.round(rect.height * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w; canvas.height = h;
      if (ready) api.resize(w, h);
    }
    return { w, h };
  }

  function refreshGpu() {
    if (!ready) return;
    $('tier-badge').textContent = TIERS[api.getTier()] || 'Auto';
    $('gpu-info').textContent = (api.gpuInfo() || 'WebGL2 Active') + texStat;
  }

  function refreshHud() {
    if (!ready) return;
    const fps = api.fps();
    $('fps-badge').textContent = fps > 0.5 ? `${Math.round(fps)} FPS` : '-- FPS';
    const st = api.status();
    if (!st) return;
    $('status-line').textContent = st;
    const low = st.toLowerCase();
    const sync = (id, cond) => $(id)?.classList.toggle('active', !!cond);
    sync('btn-look', low.includes('| look on'));
    sync('btn-auto-blink', low.includes('| blinks auto'));
    sync('btn-follow', low.includes('| follow on'));
    sync('btn-mouth', low.includes('| mouth test'));
    sync('btn-sk-hand', low.includes('skirt hand on'));
    sync('btn-sk-fore', low.includes('forearm on'));
    sync('btn-eye-sq', low.includes('eye squash on'));
    sync('btn-eye-gl', low.includes('glance on'));
    sync('btn-face', !low.includes('| face off'));
    sync('btn-pause', low.includes('paused'));
  }

  function stepGesture(dir) {
    const n = gestureSelect.options.length;
    if (n > 0) gestureSelect.selectedIndex = (gestureSelect.selectedIndex + dir + n) % n;
  }

  function bindControls() {
    const setDrawer = (open) => { drawer.classList.toggle('collapsed', !open); drawerToggle.setAttribute('aria-expanded', String(open)); };
    drawerToggle.addEventListener('click', () => setDrawer(drawer.classList.contains('collapsed')));
    if (window.innerWidth >= 1024) setDrawer(true);

    document.querySelectorAll('[data-key]').forEach((btn) => btn.addEventListener('click', () => {
      if (!ready) return;
      const k = btn.dataset.key, code = K[k];
      if (!code) return;
      api.key(code, 0);
      if (k === 'LEFT' || k === 'RIGHT') stepGesture(k === 'RIGHT' ? 1 : -1);
      if (TOGGLE_KEYS.has(k)) {
        btn.classList.toggle('active');
        if (k === 'J' && btn.classList.contains('active')) $('btn-sk-hand')?.classList.add('active');
      }
      refreshHud();
    }));

    gestureSelect.addEventListener('change', () => { if (ready) { api.selectGesture(+gestureSelect.value); refreshHud(); } });
    $('btn-play-2s').addEventListener('click', () => { if (ready) { api.playGesture(0); refreshHud(); } });
    $('btn-play-hold').addEventListener('click', () => { if (ready) { api.playGesture(1); refreshHud(); } });
    tierSelect.addEventListener('change', () => { if (ready) { api.setTier(+tierSelect.value); syncCanvasSize(); refreshGpu(); } });

    /* Mouse: Left orbit, Right/Middle pan, Wheel zoom */
    let drag = 0, lx = 0, ly = 0;
    canvas.addEventListener('contextmenu', (e) => e.preventDefault());
    canvas.addEventListener('mousedown', (e) => {
      if (!ready) return;
      drag = e.button === 0 ? 1 : (e.button === 1 || e.button === 2 ? 2 : 0);
      if (drag) { lx = e.clientX; ly = e.clientY; e.preventDefault(); }
    });
    window.addEventListener('mousemove', (e) => {
      if (!ready || !drag) return;
      const dx = e.clientX - lx, dy = e.clientY - ly; lx = e.clientX; ly = e.clientY;
      drag === 1 ? api.orbit(dx, dy) : api.pan(dx, dy, Math.max(1, canvas.clientHeight));
    });
    window.addEventListener('mouseup', () => { drag = 0; });
    canvas.addEventListener('wheel', (e) => {
      if (!ready) return;
      e.preventDefault();
      const d = -e.deltaY * (e.deltaMode === 1 ? 32 : e.deltaMode === 2 ? 300 : 1);
      api.zoom(Math.max(-4, Math.min(4, d / 120)));
    }, { passive: false });

    /* Touch: 1-finger orbit, 2-finger pinch zoom & drag pan */
    let tMode = 0, px = 0, py = 0, pDist = 0;
    const tMetrics = (t) => ({
      mx: (t[0].clientX + t[1].clientX) * 0.5, my: (t[0].clientY + t[1].clientY) * 0.5,
      dist: Math.hypot(t[1].clientX - t[0].clientX, t[1].clientY - t[0].clientY),
    });
    const resetTouch = (t, wasPinch) => {
      if (!t.length) tMode = 0;
      else if (t.length === 1) {
        if (wasPinch) { tMode = 3; return; }
        tMode = 1; px = t[0].clientX; py = t[0].clientY;
      } else { tMode = 2; ({ mx: px, my: py, dist: pDist } = tMetrics(t)); }
    };
    canvas.addEventListener('touchstart', (e) => { if (ready) { e.preventDefault(); resetTouch(e.targetTouches, false); } }, { passive: false });
    canvas.addEventListener('touchmove', (e) => {
      if (!ready) return;
      e.preventDefault();
      const t = e.targetTouches;
      if (t.length === 1 && tMode === 1) {
        const { clientX: x, clientY: y } = t[0];
        api.orbit(x - px, y - py); px = x; py = y;
      } else if (t.length >= 2) {
        const m = tMetrics(t);
        if (tMode === 2) {
          const dx = m.mx - px, dy = m.my - py, dd = m.dist - pDist;
          if (Math.abs(dx) > 0.1 || Math.abs(dy) > 0.1) api.pan(dx, dy, Math.max(1, canvas.clientHeight));
          if (Math.abs(dd) > 0.25) api.zoom(dd * 0.015);
        }
        tMode = 2; px = m.mx; py = m.my; pDist = m.dist;
      }
    }, { passive: false });
    canvas.addEventListener('touchend', (e) => resetTouch(e.targetTouches, tMode === 2 || tMode === 3), { passive: false });
    canvas.addEventListener('touchcancel', (e) => resetTouch(e.targetTouches, false), { passive: false });

    /* Keyboard */
    const CODE = {
      F1: K.F1, F2: K.F2, F3: K.F3, F4: K.F4, Home: K.HOME, Space: K.SPACE,
      ArrowLeft: K.LEFT, ArrowRight: K.RIGHT, Enter: K.ENTER, NumpadEnter: K.ENTER, Backspace: K.BACKSPACE,
    };
    for (const c of '01234567') CODE[`Digit${c}`] = CODE[`Numpad${c}`] = K[c];
    for (const c of 'RGTUXILBFAMPHJKO') CODE[`Key${c}`] = K[c];
    window.addEventListener('keydown', (e) => {
      if (!ready || e.ctrlKey || e.metaKey || e.altKey) return;
      const tag = document.activeElement?.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') {
        if (e.code === 'Escape') document.activeElement.blur();
        return;
      }
      const rk = CODE[e.code];
      if (!rk) return;
      e.preventDefault();
      api.key(rk, e.shiftKey ? 1 : 0);
      if (rk === K.LEFT || rk === K.RIGHT) stepGesture(rk === K.RIGHT ? 1 : -1);
      refreshHud();
    });
  }

  async function boot() {
    buildControls();
    const probe = document.createElement('canvas').getContext('webgl2');
    if (!probe)
      return showError('WebGL2 is not available. Enable hardware acceleration or use a modern browser.');
    probe.getExtension('WEBGL_lose_context')?.loseContext();
    if (typeof createRobinModule !== 'function')
      return showError('robin.js failed to load. Build WebAssembly with build_web.sh first.');
    const ver = window.__ROBIN_VER__ ? `?v=${encodeURIComponent(window.__ROBIN_VER__)}` : '';
    setProgress(0.02, 'Loading WebAssembly runtime & manifest...', '');

    let manifest;
    try {
      [Module, manifest] = await Promise.all([
        createRobinModule({
          canvas,
          locateFile: (p) => `${p}${ver}`,
          print: (t) => console.log('[Robin]', t),
          printErr: (t) => console.error('[Robin]', t),
        }),
        fetch(`assets/manifest.json${ver}`).then((r) => { if (!r.ok) throw new Error(`HTTP ${r.status}`); return r.json(); }),
      ]);
    } catch (err) { return showError(`Initialization failed: ${err.message}`); }

    const cw = (fn, ret, args = []) => Module.cwrap(`robin_web_${fn}`, ret, args);
    api = {
      init: cw('init','number',['number','number','number','number','number','number']),
      texCount: cw('tex_count','number'), texFile: cw('tex_file','string',['number']),
      texIsSrgb: cw('tex_is_srgb','number',['number']),
      uploadTexImg: cw('upload_tex_img','number',['number','number']),
      setContextLost: cw('set_context_lost',null,['number']),
      resize: cw('resize',null,['number','number']), setTier: cw('set_tier',null,['number']),
      getTier: cw('get_tier','number'), maxDpr: Module._robin_web_max_dpr ? cw('max_dpr','number') : null,
      gpuInfo: cw('gpu_info','string'), orbit: cw('orbit',null,['number','number']),
      pan: cw('pan',null,['number','number','number']), zoom: cw('zoom',null,['number']),
      key: cw('key',null,['number','number']), preset: cw('preset',null,['number']),
      mood: cw('mood',null,['number']), gestureCount: cw('gesture_count','number'),
      gestureName: cw('gesture_name','string',['number']), selectGesture: cw('select_gesture',null,['number']),
      playGesture: cw('play_gesture',null,['number']), status: cw('status','string'), fps: cw('fps','number'),
    };

    canvas.addEventListener('webglcontextlost', (e) => {
      e.preventDefault();
      api.setContextLost(1);
      $('loading').classList.remove('hidden');
      setProgress(1, 'Graphics context paused — restoring...', '');
    });
    canvas.addEventListener('webglcontextrestored', () => { location.reload(); });

    const packFile = manifest.pack?.file || 'robin.pack', sideFile = manifest.sidecar?.file || 'look.side';
    const texMap = manifest.textures || {};
    const texEntries = Object.entries(texMap);
    const totalBytes = (manifest.pack?.bytes || 0) + (manifest.sidecar?.bytes || 0) +
      texEntries.reduce((s, [, info]) => s + (info.webp_bytes || 0), 0) || 72 * 1048576;
    let loaded = 0, packBytes, sideBytes;
    const onBytes = (n) => {
      loaded += n;
      setProgress(0.05 + Math.min(1, loaded / totalBytes) * 0.78,
        'Downloading character pack...', `${fmtMB(loaded)} / ${fmtMB(totalBytes)}`);
    };
    try {
      [packBytes, sideBytes] = await Promise.all([
        fetchBin(`assets/${packFile}`, onBytes), fetchBin(`assets/${sideFile}`, onBytes),
      ]);
    } catch (err) { return showError(`Asset download failed: ${err.message}`); }

    setProgress(0.84, 'Initializing WebGL2 renderer & skeleton...', '');
    const initSize = syncCanvasSize();
    const packLen = packBytes.byteLength, sideLen = sideBytes.byteLength;
    const packPtr = Module._malloc(packLen), sidePtr = Module._malloc(sideLen);
    if (!packPtr || !sidePtr) {
      if (packPtr) Module._free(packPtr); if (sidePtr) Module._free(sidePtr);
      return showError('Out of WebAssembly memory while loading character pack.');
    }
    Module.HEAPU8.set(packBytes, packPtr); Module.HEAPU8.set(sideBytes, sidePtr);
    packBytes = sideBytes = null;
    const rc = api.init(packPtr, packLen, sidePtr, sideLen, initSize.w, initSize.h);
    Module._free(sidePtr);
    if (rc !== 0) { Module._free(packPtr); return showError(`Renderer init failed (code ${rc}). Check console.`); }

    /* Stream & upload textures directly to WebGL2 (zero 2D canvas premultiply, zero WASM scratch RAM) */
    const nTex = api.texCount();
    let texOk = 0;
    for (let i = 0; i < nTex; i++) {
      const key = api.texFile(i), srgb = api.texIsSrgb(i);
      const webpRel = texMap[key]?.webp || key.replace(/\.rtex$/i, '.webp');
      setProgress(0.85 + (0.14 * (i + 1)) / Math.max(1, nTex), `Loading textures (${i + 1}/${nTex})...`, key);
      try {
        const bytes = await fetchBin(`assets/${webpRel}`, onBytes);
        const img = await loadImgFromBlob(new Blob([bytes], { type: 'image/webp' }));
        window.__robinUploadImg = img;
        let urc = api.uploadTexImg(i, srgb);
        if (urc !== 0 && Math.max(img.naturalWidth || 0, img.naturalHeight || 0) > 1024) {
          const small = downscaleImg(img, 1024);
          window.__robinUploadImg = small;
          urc = api.uploadTexImg(i, srgb);
          small.width = small.height = 0;
        }
        window.__robinUploadImg = null;
        if (urc === 0) texOk++;
        else console.error(`Texture GL upload failed (${key}, rc=${urc})`);
      } catch (err) {
        window.__robinUploadImg = null;
        console.error(`Texture upload error (${key}):`, err);
      }
    }
    texStat = ` | ${texOk}/${nTex} tex`;

    ready = true;
    syncCanvasSize();
    gestureSelect.innerHTML = Array.from({ length: api.gestureCount() }, (_, i) =>
      `<option value="${i}">${api.gestureName(i) || `Gesture ${i + 1}`}</option>`
    ).join('');
    refreshGpu(); refreshHud(); bindControls();
    new ResizeObserver(syncCanvasSize).observe(canvas);
    window.addEventListener('resize', syncCanvasSize);
    setInterval(refreshHud, 250);
    setProgress(1, 'Ready', '');
    requestAnimationFrame(() => $('loading').classList.add('hidden'));
  }

  window.addEventListener('DOMContentLoaded', boot);
})();
