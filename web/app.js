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
  const ROOT = 'assets/liuying_runtime/';
  const CAM_PRESETS = [['全身',0,'F1'], ['半身',1,'F2'], ['面部',2,'F3'], ['背面',3,'F4']];
  const CAM_ACTIONS = [['重置','R','R'], ['跟随头部','T','T']];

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
    $('loading-stage').textContent = '加载失败';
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
    CAM_ACTIONS.forEach(([label,key,kbd]) =>
      $('cam-actions').append(mkBtn(label, { kbd, dataset:{key} })));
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
    const clip = api.clip(), frames = api.frames();
    const single = frames <= 1;
    if (single || api.paused()) $('fps-badge').textContent = single ? '静止' : '暂停';
    if (clip >= 0) gestureSelect.selectedIndex = clip;
    $('status-line').textContent = clip < 0 ? '静态模型' :
      api.clipName(clip) + ' · ' + (api.frame()+1) + ' / ' + frames + (single ? ' · 单帧' : api.paused() ? ' · 已暂停' : '');
    $('pause').disabled = single;
    $('pause').textContent = !single && api.paused() ? '继续' : '暂停';
    for (const key of ['1','2','3','T']) {
      const btn=document.querySelector('[data-key="'+key+'"]');
      const value=api.toggle(K[key]);
      btn.disabled=value<0;
      btn.classList.toggle('active',value===1);
      btn.setAttribute('aria-pressed',String(value===1));
    }
  }

  function bindControls() {
    const setDrawer = (open) => { document.body.classList.toggle('controls-open',open); drawer.inert = !open; drawer.classList.toggle('collapsed', !open); drawerToggle.setAttribute('aria-expanded', String(open)); };
    drawerToggle.addEventListener('click', () => setDrawer(drawer.classList.contains('collapsed')));
    setDrawer(window.innerWidth >= 1024);

    document.querySelectorAll('[data-key]').forEach((btn) => btn.addEventListener('click', () => {
      if (!ready) return;
      const k = btn.dataset.key, code = K[k];
      if (!code) return;
      api.key(code, 0);
      refreshHud();
    }));
    const face = $('expression');
    face.addEventListener('change', () => {
      if (ready) api.expression(+face.value);
      face.blur();
    });
    gestureSelect.addEventListener('change', () => {
      if (ready) { api.play(+gestureSelect.value); refreshHud(); gestureSelect.blur(); }
    });
    tierSelect.addEventListener('change', () => { if (ready) { api.setTier(+tierSelect.value); syncCanvasSize(); refreshGpu(); tierSelect.blur(); } });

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
      const preset = ['KeyZ','KeyX','KeyC','KeyV','KeyB','KeyN'].indexOf(e.code);
      if (preset >= 0 && !e.repeat && api.expression(preset) === 0) {
        face.selectedIndex = preset;
        e.preventDefault();
        return;
      }
      const rk = CODE[e.code];
      if (!rk) return;
      if (tag === 'BUTTON' && e.code === 'Enter') return;
      e.preventDefault();
      if (e.repeat) return;
      api.key(rk, e.shiftKey ? 1 : 0);

      refreshHud();
    });
  }

  async function boot() {
    buildControls();
    const probe = document.createElement('canvas').getContext('webgl2');
    if (!probe)
      return showError('WebGL2 is not available. Enable hardware acceleration or use a modern browser.');
    probe.getExtension('WEBGL_lose_context')?.loseContext();
    if (typeof createLiuyingModule !== 'function')
      return showError('liuying.js failed to load. Build WebAssembly with build_web.sh first.');
    const ver = new URL(document.querySelector('script[src^="app.js"]').src).search;
    setProgress(0.02, '正在加载 WebAssembly 和资源清单…', '');

    let manifest;
    try {
      [Module, manifest] = await Promise.all([
        createLiuyingModule({
          canvas,
          locateFile: (p) => `${p}${ver}`,
          print: (t) => console.log('[Liuying]', t),
          printErr: (t) => console.error('[Liuying]', t),
        }),
        fetch(`${ROOT}manifest.json${ver}`).then((r) => { if (!r.ok) throw new Error(`HTTP ${r.status}`); return r.json(); }),
      ]);
    } catch (err) { return showError(`Initialization failed: ${err.message}`); }

    const cw = (fn, ret, args = []) => Module.cwrap(`liuying_web_${fn}`, ret, args);
    api = {
      init: cw('init','number',['number','number','number','number','number','number']),
      texCount: cw('tex_count','number'), texFile: cw('tex_file','string',['number']),
      texIsSrgb: cw('tex_is_srgb','number',['number']),
      uploadTexImg: cw('upload_tex_img','number',['number','number']),
      setContextLost: cw('set_context_lost',null,['number']),
      resize: cw('resize',null,['number','number']), setTier: cw('set_tier',null,['number']),
      getTier: cw('get_tier','number'), maxDpr: Module._liuying_web_max_dpr ? cw('max_dpr','number') : null,
      gpuInfo: cw('gpu_info','string'), orbit: cw('orbit',null,['number','number']),
      pan: cw('pan',null,['number','number','number']), zoom: cw('zoom',null,['number']),
      key: cw('key',null,['number','number']), preset: cw('preset',null,['number']),
      expression: cw('expression','number',['number']),
      clipCount: cw('clip_count','number'), clip: cw('clip','number'),
      clipName: cw('clip_name','string',['number']), play: cw('play','number',['number']),
      paused: cw('paused','number'), toggle: cw('toggle','number',['number']),
      frames: cw('frames','number'), frame: cw('frame','number'),
      start: cw('start',null), fps: cw('fps','number'),
    };

    canvas.addEventListener('webglcontextlost', (e) => {
      e.preventDefault();
      api.setContextLost(1);
      $('loading').classList.remove('hidden');
      setProgress(1, 'Graphics context paused — restoring...', '');
    });
    canvas.addEventListener('webglcontextrestored', () => { location.reload(); });

    const packFile = manifest.pack?.file || 'Liuying.pack', sideFile = manifest.sidecar?.file || 'look.side';
    const texMap = manifest.textures || {};

    const totalBytes = (manifest.pack?.bytes || 0) + (manifest.sidecar?.bytes || 0) || 1;
    let loaded = 0, packBytes, sideBytes;
    const onBytes = (n) => {
      loaded += n;
      setProgress(0.05 + Math.min(1, loaded / totalBytes) * 0.78,
        '正在下载流萤模型…', `${fmtMB(loaded)} / ${fmtMB(totalBytes)}`);
    };
    try {
      [packBytes, sideBytes] = await Promise.all([
        fetchBin(`${ROOT}${packFile}`, onBytes), fetchBin(`${ROOT}${sideFile}`, onBytes),
      ]);
    } catch (err) { return showError(`Asset download failed: ${err.message}`); }

    setProgress(0.84, '正在初始化骨架和渲染器…', '');
    document.body.classList.toggle('controls-open',window.innerWidth >= 1024);
    const initSize = syncCanvasSize();
    const packLen = packBytes.byteLength, sideLen = sideBytes.byteLength;
    if (packLen !== manifest.pack.bytes || sideLen !== manifest.sidecar.bytes)
      throw new Error('模型或 look.side 与资源清单不一致');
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
    if (Object.keys(texMap).length !== nTex) throw new Error("纹理数量不匹配");
    let texOk = 0;
    for (let i = 0; i < nTex; i++) {
      const key = api.texFile(i), srgb = api.texIsSrgb(i);
      const info = texMap[key];
      if (!info || Number(info.srgb) !== srgb) throw new Error('纹理映射或色彩空间不匹配 ' + key);
      setProgress(0.85 + 0.14*i/nTex, '载入纹理 ' + (i+1) + '/' + nTex, info.webp);
      const bytes = await fetchBin(ROOT + info.webp + ver, () => {});
      const img = await loadImgFromBlob(new Blob([bytes], { type:'image/webp' }));
      if (img.naturalWidth !== info.width || img.naturalHeight !== info.height)
        throw new Error('纹理尺寸不匹配 ' + key);
      window.__liuyingUploadImg = img;
      try {
        if (api.uploadTexImg(i,srgb) !== 0) throw new Error('WebGL2 上传失败 ' + key);
        texOk++;
      } finally { window.__liuyingUploadImg = null; }
    }
    texStat = ` | ${texOk}/${nTex} tex`;

    ready = true;
    syncCanvasSize();
    $('expression').disabled = api.expression(0) !== 0;
    const count = api.clipCount();
    for (let i=0;i<count;i++) gestureSelect.add(new Option(api.clipName(i),String(i)));
    if (!count) gestureSelect.add(new Option('静态模型'));
    gestureSelect.disabled = !count;
    for (const key of ['LEFT','RIGHT','ENTER'])
      document.querySelector('[data-key="'+key+'"]').disabled = count < (key==='ENTER'?1:2);
    api.start();
    refreshGpu(); refreshHud(); bindControls();
    new ResizeObserver(syncCanvasSize).observe(canvas);
    window.addEventListener('resize', syncCanvasSize);
    setInterval(refreshHud, 250);
    setProgress(1, '就绪', '');
    requestAnimationFrame(() => $('loading').classList.add('hidden'));
  }

  window.addEventListener('DOMContentLoaded', () => boot().catch(err => showError(err.message)));
})();
