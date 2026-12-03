/* ===================== 交互逻辑（核心：进度 / 主题 / 搜索 / 计算器 / 导航 / 流水线） ===================== */
var RMA = window.RMA = { inits: [], redraw: [], themeHooks: [] };

(function () {
  'use strict';

  var PREFIX = 'rm_aim_';
  var memStore = {};

  function $(sel, root) { return (root || document).querySelector(sel); }
  function $$(sel, root) { return Array.prototype.slice.call((root || document).querySelectorAll(sel)); }
  function clamp(v, a, b) { return v < a ? a : (v > b ? b : v); }
  function pad2(n) { return (n < 10 ? '0' : '') + n; }
  function debounce(fn, ms) { var t; return function () { var a = arguments, s = this; clearTimeout(t); t = setTimeout(function () { fn.apply(s, a); }, ms); }; }
  function cssVar(name) { return getComputedStyle(document.documentElement).getPropertyValue(name).trim(); }
  function palette() {
    return {
      cyan: cssVar('--cyan'), orange: cssVar('--orange'), green: cssVar('--green-bright'),
      red: cssVar('--red'), violet: cssVar('--violet'), text: cssVar('--text'),
      muted: cssVar('--muted'), faint: cssVar('--faint'), line: cssVar('--line-2'),
      panel: cssVar('--panel'), bg2: cssVar('--bg-2')
    };
  }
  function hexA(hex, a) {
    var h = String(hex).replace('#', '');
    if (h.length === 3) { h = h[0] + h[0] + h[1] + h[1] + h[2] + h[2]; }
    var n = parseInt(h, 16);
    if (isNaN(n)) { return 'rgba(120,180,220,' + a + ')'; }
    return 'rgba(' + ((n >> 16) & 255) + ',' + ((n >> 8) & 255) + ',' + (n & 255) + ',' + a + ')';
  }

  var store = {
    get: function (key, fallback) {
      try {
        var raw = window.localStorage.getItem(PREFIX + key);
        return raw === null ? fallback : JSON.parse(raw);
      } catch (e) {
        return Object.prototype.hasOwnProperty.call(memStore, key) ? memStore[key] : fallback;
      }
    },
    set: function (key, val) {
      memStore[key] = val;
      try { window.localStorage.setItem(PREFIX + key, JSON.stringify(val)); } catch (e) { /* 离线/隐私模式下退回内存 */ }
    },
    remove: function (key) {
      delete memStore[key];
      try { window.localStorage.removeItem(PREFIX + key); } catch (e) { /* ignore */ }
    },
    clearAll: function () {
      memStore = {};
      try {
        var keys = [];
        for (var i = 0; i < window.localStorage.length; i++) {
          var k = window.localStorage.key(i);
          if (k && k.indexOf(PREFIX) === 0) { keys.push(k); }
        }
        keys.forEach(function (k) { window.localStorage.removeItem(k); });
        window.localStorage.removeItem('rm_aim_theme');
      } catch (e) { /* ignore */ }
    }
  };

  RMA.util = { $: $, $$: $$, clamp: clamp, pad2: pad2, debounce: debounce, palette: palette, hexA: hexA, cssVar: cssVar };
  RMA.store = store;

  /* ---------- 主题 ---------- */
  function applyTheme(theme, persist) {
    document.documentElement.setAttribute('data-theme', theme);
    var btn = $('#themeBtn');
    if (btn) {
      btn.innerHTML = theme === 'light' ? '☀ <span class="lbl">主题</span>' : '🌙 <span class="lbl">主题</span>';
      btn.setAttribute('aria-pressed', theme === 'light' ? 'true' : 'false');
      btn.setAttribute('aria-label', theme === 'light' ? '切换到深色主题' : '切换到浅色主题');
    }
    if (persist) { store.set('theme', theme); }
    setTimeout(function () { RMA.redrawAll(); }, 30);
  }
  RMA.applyTheme = applyTheme;

  /* ---------- Canvas ---------- */
  RMA.makeCanvas = function (cv, draw) {
    function run() {
      if (!cv || !cv.isConnected) { return; }
      var rect = cv.getBoundingClientRect();
      var w = Math.max(240, Math.round(rect.width || cv.clientWidth || 300));
      var h = Math.max(150, Math.round(cv.clientHeight || rect.height || 272));
      var dpr = Math.min(window.devicePixelRatio || 1, 2);
      if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
        cv.width = Math.round(w * dpr);
        cv.height = Math.round(h * dpr);
      }
      var ctx = cv.getContext('2d');
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);
      try { draw(ctx, w, h); } catch (e) { console.error('[canvas]', e); }
    }
    var item = { cv: cv, draw: run };
    RMA.redraw.push(item);
    run();
    return item;
  };
  RMA.redrawAll = function () {
    RMA.redraw.forEach(function (it) { try { it.draw(); } catch (e) { /* ignore */ } });
    RMA.themeHooks.forEach(function (fn) { try { fn(); } catch (e) { /* ignore */ } });
  };
  window.addEventListener('resize', debounce(function () { RMA.redrawAll(); }, 160));
  window.addEventListener('beforeprint', function () {
    RMA.redraw.forEach(function (it) { try { it.draw(); } catch (e) { /* ignore */ } });
  });

  /* ---------- 章节 / 进度 / 导航 ---------- */
  var visited = store.get('visited', {});
  var SECTION_IDS = ['s0', 's1', 's2', 's3', 's4', 's5', 's6', 's7', 's8', 's9', 's10', 's11'];

  function sectionOf(el) {
    var n = el;
    while (n && n !== document.body) {
      if (n.tagName === 'SECTION' && /^s[0-9]+$/.test(n.id)) { return n.id; }
      n = n.parentNode;
    }
    return null;
  }

  function updateProgressUI() {
    var done = 0;
    SECTION_IDS.forEach(function (id) { if (visited[id]) { done++; } });
    var pct = Math.round(done / SECTION_IDS.length * 100);
    var ring = $('#sideRing'), ringText = $('#sideRingText');
    if (ring) { ring.setAttribute('stroke-dashoffset', String(144.5 - 144.5 * pct / 100)); }
    if (ringText) { ringText.textContent = pct + '%'; }
    var big = $('#bigRing'), bigText = $('#bigRingText');
    if (big) { big.setAttribute('stroke-dashoffset', String(351.86 - 351.86 * pct / 100)); }
    if (bigText) { bigText.textContent = pct + '%'; }
    var dc = $('#doneCount');
    if (dc) { dc.textContent = done + ' / ' + SECTION_IDS.length + ' 章已读'; }
    $$('#sideNav a').forEach(function (a) {
      var id = (a.getAttribute('href') || '').replace('#', '');
      if (visited[id]) { a.classList.add('done'); } else { a.classList.remove('done'); }
    });
  }
  RMA.markVisited = function (id) {
    if (!id || !/^s[0-9]+$/.test(id)) { return; }
    if (!visited[id]) { visited[id] = 1; store.set('visited', visited); updateProgressUI(); }
  };
  RMA.updateProgressUI = updateProgressUI;

  function scrollProgress() {
    var doc = document.documentElement;
    var max = (doc.scrollHeight - window.innerHeight);
    var pct = max > 0 ? clamp(window.scrollY / max, 0, 1) * 100 : 0;
    var bar = $('#readProgress i');
    if (bar) { bar.style.width = pct.toFixed(2) + '%'; }
    var current = null;
    var offset = window.scrollY + 140;
    $$('section.sec').forEach(function (s) {
      if (s.offsetTop <= offset) { current = s.id; }
    });
    $$('#sideNav a').forEach(function (a) {
      var id = (a.getAttribute('href') || '').replace('#', '');
      if (id === current) { a.classList.add('active'); } else { a.classList.remove('active'); }
    });
    if (current) { RMA.markVisited(current); }
  }

  function initProgress() {
    updateProgressUI();
    scrollProgress();
    var raf = false;
    window.addEventListener('scroll', function () {
      if (raf) { return; }
      raf = true;
      window.requestAnimationFrame(function () { raf = false; scrollProgress(); });
    }, { passive: true });
    window.addEventListener('resize', debounce(scrollProgress, 120));
    $$('#sideNav a').forEach(function (a) {
      a.addEventListener('click', function () {
        var id = (a.getAttribute('href') || '').replace('#', '');
        RMA.markVisited(id);
      });
    });
  }

  /* ---------- 移动端菜单 ---------- */
  function initSidebar() {
    var btn = $('#menuBtn'), side = $('#sidebar'), backdrop = $('#sidebarBackdrop');
    function close() {
      if (side) { side.classList.remove('open'); }
      if (backdrop) { backdrop.classList.remove('open'); }
      if (btn) { btn.setAttribute('aria-expanded', 'false'); }
    }
    if (btn && side) {
      btn.addEventListener('click', function () {
        var open = side.classList.toggle('open');
        if (backdrop) { backdrop.classList.toggle('open', open); }
        btn.setAttribute('aria-expanded', open ? 'true' : 'false');
      });
    }
    if (backdrop) { backdrop.addEventListener('click', close); }
    $$('#sideNav a').forEach(function (a) { a.addEventListener('click', close); });
    window.addEventListener('keydown', function (e) { if (e.key === 'Escape') { close(); } });
  }

  /* ---------- 主题按钮 ---------- */
  function initTheme() {
    var saved = store.get('theme', null);
    var theme = saved === 'light' ? 'light' : 'dark';
    applyTheme(theme, false);
    var btn = $('#themeBtn');
    if (btn) {
      btn.addEventListener('click', function () {
        var cur = document.documentElement.getAttribute('data-theme') === 'light' ? 'dark' : 'light';
        applyTheme(cur, true);
      });
    }
  }

  /* ---------- 重置 ---------- */
  function initReset() {
    function resetAll() {
      store.clearAll();
      try { window.location.reload(); } catch (e) { window.location.href = window.location.pathname; }
    }
    ['#resetBtn', '#resetProgress2'].forEach(function (sel) {
      var b = $(sel);
      if (b) { b.addEventListener('click', resetAll); }
    });
  }

  /* ---------- 全局搜索 ---------- */
  var SEARCH_INDEX = [];
  function buildSearchIndex() {
    $$('section.sec').forEach(function (sec) {
      var h = sec.querySelector('h2');
      if (!h) { return; }
      SEARCH_INDEX.push({
        kind: '章节', label: h.textContent.trim(),
        text: (sec.getAttribute('data-search-title') || '') + ' ' + (sec.textContent || '').slice(0, 240),
        run: function () { sec.scrollIntoView({ behavior: 'smooth', block: 'start' }); }
      });
    });
    (window.TERMS || []).forEach(function (t) {
      SEARCH_INDEX.push({
        kind: '术语', label: t.cn + ' · ' + t.en, text: t.def,
        run: function () {
          var sec = $('#s11'); if (sec) { sec.scrollIntoView({ behavior: 'smooth' }); }
          var input = $('#termSearch');
          if (input) { input.value = t.cn; input.dispatchEvent(new Event('input')); }
        }
      });
    });
    (window.INNOVATIONS || []).forEach(function (it) {
      SEARCH_INDEX.push({
        kind: '创新', label: it.no + '. ' + it.title, text: it.problem + ' ' + it.mech,
        run: function () {
          var sec = $('#s9'); if (sec) { sec.scrollIntoView({ behavior: 'smooth' }); }
          var card = $('#innoGrid .inno-card[data-no="' + it.no + '"]');
          if (card) { card.classList.add('open'); }
        }
      });
    });
  }

  function openSearch(prefill) {
    var panel = $('#searchPanel'), input = $('#globalSearch'), btn = $('#searchBtn');
    if (!panel) { return; }
    panel.classList.add('open');
    if (btn) { btn.setAttribute('aria-expanded', 'true'); }
    if (input) { input.value = prefill || ''; input.focus(); renderSearch(prefill || ''); }
  }
  function closeSearch() {
    var panel = $('#searchPanel'), btn = $('#searchBtn');
    if (panel) { panel.classList.remove('open'); }
    if (btn) { btn.setAttribute('aria-expanded', 'false'); }
  }
  function renderSearch(q) {
    var box = $('#searchResults');
    if (!box) { return; }
    var query = String(q || '').trim().toLowerCase();
    var hits = SEARCH_INDEX.filter(function (it) {
      if (!query) { return true; }
      return (it.label + ' ' + it.text).toLowerCase().indexOf(query) >= 0;
    }).slice(0, 18);
    box.innerHTML = '';
    if (!hits.length) {
      var empty = document.createElement('div');
      empty.className = 'search-empty';
      empty.textContent = '没有匹配结果，试试“旋转”“P90”“IPPE”“coast”。';
      box.appendChild(empty);
      return;
    }
    hits.forEach(function (it) {
      var b = document.createElement('button');
      b.className = 'search-hit';
      b.setAttribute('type', 'button');
      var kind = document.createElement('span'); kind.className = 'kind'; kind.textContent = it.kind;
      var label = document.createElement('span'); label.textContent = it.label;
      var sum = document.createElement('span'); sum.className = 'sum'; sum.textContent = (it.text || '').slice(0, 34);
      b.appendChild(kind); b.appendChild(label); b.appendChild(sum);
      b.addEventListener('click', function () { closeSearch(); it.run(); });
      box.appendChild(b);
    });
  }
  function initSearch() {
    buildSearchIndex();
    var openBtn = $('#searchBtn'), input = $('#globalSearch'), panelInput = $('#panelSearch'), panelBtn = $('#panelSearchBtn');
    if (openBtn) { openBtn.addEventListener('click', function () { openSearch(''); }); }
    if (input) {
      input.addEventListener('input', function () { renderSearch(input.value); });
      input.addEventListener('keydown', function (e) {
        if (e.key === 'Enter') { var first = $('#searchResults .search-hit'); if (first) { first.click(); } }
        if (e.key === 'Escape') { closeSearch(); }
      });
    }
    var closeB = $('#searchClose');
    if (closeB) { closeB.addEventListener('click', closeSearch); }
    if (panelInput) {
      panelInput.addEventListener('keydown', function (e) {
        if (e.key === 'Enter') { openSearch(panelInput.value); }
      });
    }
    if (panelBtn && panelInput) {
      panelBtn.addEventListener('click', function () { openSearch(panelInput.value); });
    }
    document.addEventListener('click', function (e) {
      var panel = $('#searchPanel');
      if (!panel || !panel.classList.contains('open')) { return; }
      if (panel.contains(e.target) || (openBtn && openBtn.contains(e.target)) || (panelInput && panelInput === e.target)) { return; }
      closeSearch();
    });
    document.addEventListener('keydown', function (e) {
      if (e.key === '/' && !/^(INPUT|TEXTAREA|SELECT)$/.test(document.activeElement.tagName)) {
        e.preventDefault(); openSearch('');
      }
    });
  }

  /* ---------- 今日推荐 ---------- */
  function initToday() {
    var picks = [
      { t: '把口径背死：A 87.1–88.6 / B 85.4–87.0', d: '先看第 08 章的数据口径卡与纠错卡，再看第 01 章的 DPS 计算器。', go: 's8' },
      { t: '旋转失分归因：控制占空吃掉 15 DPS', d: '第 08 章旋转失分归因 + 第 05 章第 9 步“整车旋转估计”。', go: 's8' },
      { t: '双模型对比：mAP 高为什么没赢', d: '第 07 章对比 + 第 06 章因果链，配合第 04 章 LAB 5 看深度噪声。', go: 's7' },
      { t: '课程知识：第二~四讲串一遍', d: '第 03 章概念卡按讲顺序展开，每张先看“常见误区”。', go: 's3' },
      { t: '动手实验室：弹道 + 提前量', d: 'LAB 2 与 LAB 3 各拖 3 分钟，把 7.1 cm 下坠和脱靶量看进肌肉记忆。', go: 's4' },
      { t: '闪卡冲刺：随机 15 张', d: '第 10 章闪卡，答错的题回到对应章节补。', go: 's10' },
      { t: '答辩前 60 分钟路线', d: '按第 00 章第三条路线走：速查数字 → 危险回答 → 演示脚本 → 清单。', go: 's0' }
    ];
    var day = Math.floor((Date.now() - new Date(new Date().getFullYear(), 0, 0)) / 86400000);
    var p1 = picks[day % picks.length];
    var p2 = picks[(day + 3) % picks.length];
    var el1 = $('#todayPick'), el2 = $('#todayPick2');
    function fill(el, p, tag) {
      if (!el) { return; }
      el.innerHTML = '';
      var strong = document.createElement('b'); strong.textContent = tag + '：' + p.t;
      var div = document.createElement('div'); div.className = 'small muted'; div.textContent = p.d;
      var a = document.createElement('a'); a.href = '#' + p.go; a.className = 'small'; a.textContent = '跳到该章 →';
      el.appendChild(strong); el.appendChild(div); el.appendChild(a);
    }
    fill(el1, p1, '今日推荐');
    fill(el2, p2, '另一条');
  }

  /* ---------- 学习路线按钮 ---------- */
  function initRouteButtons() {
    $$('[data-route-start]').forEach(function (b) {
      b.addEventListener('click', function () {
        var id = b.getAttribute('data-route-start');
        var el = document.getElementById(id);
        if (el) { el.scrollIntoView({ behavior: 'smooth' }); RMA.markVisited(id); }
      });
    });
  }

  /* ---------- DPS 计算器 ---------- */
  function initCalc() {
    var ids = ['Near', 'Far', 'Trans', 'Rot'];
    var dps = { Near: 90.89, Far: 90.90, Trans: 89.41, Rot: 85.43 };
    var p90 = { Near: 91.4, Far: 91.4, Trans: 90, Rot: 88 };
    var weights = { Near: 20, Far: 20, Trans: 25, Rot: 35 };
    var presets = {
      'a-live': { dps: { Near: 90.89, Far: 90.90, Trans: 89.41, Rot: 85.43 }, p90: { Near: 91.4, Far: 91.4, Trans: 90, Rot: 88 } },
      'a-clean': { dps: { Near: 91.95, Far: 91.39, Trans: 87.98, Rot: 85.50 }, p90: { Near: 91.4, Far: 91.4, Trans: 90, Rot: 88 } },
      'b-live': { dps: { Near: 91.40, Far: 90.90, Trans: 89.40, Rot: 80.47 }, p90: { Near: 91.4, Far: 91.4, Trans: 90, Rot: 88 } },
      'q-layer': { dps: { Near: 90.89, Far: 90.90, Trans: 89.41, Rot: 89.41 }, p90: { Near: 91.4, Far: 91.4, Trans: 90, Rot: 88 } }
    };
    function val(name) { var el = $('#dps' + name); return el ? parseFloat(el.value) : 0; }
    function p90val(name) { var el = $('#p90' + name); var v = parseFloat(el && el.value); return (isNaN(v) || v <= 0) ? 100 : clamp(v, 1, 200); }
    function score(dpsObj, p90Obj) {
      var total = 0;
      ids.forEach(function (k) {
        var s = Math.min(dpsObj[k] / p90Obj[k], 1);
        total += weights[k] * s;
      });
      return total;
    }
    function raw(dpsObj) { return ids.reduce(function (acc, k) { return acc + weights[k] / 100 * dpsObj[k]; }, 0); }
    function render() {
      var d = {}, p = {};
      ids.forEach(function (k) {
        d[k] = clamp(val(k), 0, 100); p[k] = p90val(k);
        var vis = $('#v' + k); if (vis) { vis.textContent = d[k].toFixed(2); }
        var row = { Near: 1, Far: 2, Trans: 3, Rot: 4 }[k];
        var s = Math.min(d[k] / p[k], 1);
        var pts = weights[k] * s;
        var set = function (id, txt) { var el = $(id); if (el) { el.textContent = txt; } };
        set('#r' + row + 'd', d[k].toFixed(2));
        set('#r' + row + 'p', p[k].toFixed(1));
        set('#r' + row + 's', s.toFixed(4));
        set('#r' + row + 'x', pts.toFixed(2));
      });
      var total = score(d, p);
      var rawDps = raw(d);
      var outRaw = $('#outRaw'); if (outRaw) { outRaw.textContent = rawDps.toFixed(2); }
      var outScore = $('#outScore'); if (outScore) { outScore.textContent = total.toFixed(2); }
      var outPts = $('#outPts'); if (outPts) { outPts.textContent = total.toFixed(2) + ' / 100'; }
      var compare = $('#presetCompare');
      if (compare) {
        var rows = [
          { name: 'A 清洁 r1', d: presets['a-clean'].dps },
          { name: 'A 清洁 live', d: presets['a-live'].dps },
          { name: 'B live', d: presets['b-live'].dps },
          { name: 'Q 层旋转（未冻结）', d: presets['q-layer'].dps }
        ];
        compare.innerHTML = '';
        rows.forEach(function (r) {
          var sc = score(r.d, p);
          var row = document.createElement('div'); row.className = 'bar-row';
          var lab = document.createElement('span'); lab.className = 'lab'; lab.textContent = r.name;
          var track = document.createElement('span'); track.className = 'track';
          var fill = document.createElement('span'); fill.className = 'fill ' + (r.name.indexOf('B') === 0 ? 'b' : (r.name.indexOf('Q') === 0 ? 'q' : 'a'));
          fill.style.width = clamp(sc, 0, 100).toFixed(1) + '%';
          track.appendChild(fill);
          var v = document.createElement('span'); v.className = 'val'; v.textContent = sc.toFixed(1) + ' 分';
          row.appendChild(lab); row.appendChild(track); row.appendChild(v);
          compare.appendChild(row);
        });
      }
    }
    ids.forEach(function (k) {
      var el = $('#dps' + k); if (el) { el.addEventListener('input', render); }
      var pe = $('#p90' + k); if (pe) { pe.addEventListener('input', render); pe.addEventListener('change', render); }
    });
    $$('[data-preset]').forEach(function (btn) {
      btn.addEventListener('click', function () {
        var key = btn.getAttribute('data-preset');
        $$('[data-preset]').forEach(function (b) { b.classList.remove('active'); });
        btn.classList.add('active');
        if (key === 's4') {
          var p90s4 = { Near: 91.4, Far: 91.4, Trans: 90, Rot: 88 };
          ids.forEach(function (k) { var e = $('#p90' + k); if (e) { e.value = p90s4[k]; } });
        } else if (presets[key]) {
          ids.forEach(function (k) {
            var de = $('#dps' + k); if (de) { de.value = presets[key].dps[k]; }
            var pe2 = $('#p90' + k); if (pe2) { pe2.value = presets[key].p90[k]; }
          });
        }
        render();
      });
    });
    render();
  }

  /* ---------- 标签页（课程 + 答辩训练共用） ---------- */
  function activateTab(name, groupRoot) {
    var scope = groupRoot || document;
    $$('.tab', scope).forEach(function (t) {
      var isOn = t.getAttribute('data-tab') === name;
      t.classList.toggle('active', isOn);
      t.setAttribute('aria-selected', isOn ? 'true' : 'false');
    });
    $$('.tabpanel', scope).forEach(function (p) {
      var isOn = p.id === 'tab-' + name;
      p.classList.toggle('active', isOn);
    });
    RMA.redrawAll();
  }
  RMA.activateTab = activateTab;
  function initTabs() {
    $$('.tab').forEach(function (tab) {
      tab.addEventListener('click', function () {
        var group = tab.closest('.tabs');
        var scope = group ? (group.parentNode || document) : document;
        activateTab(tab.getAttribute('data-tab'), scope);
      });
    });
  }

  /* ---------- 知识地图卡片 ---------- */
  function initMapCards() {
    $$('[data-goto-tab]').forEach(function (card) {
      card.addEventListener('click', function () {
        var tab = card.getAttribute('data-goto-tab');
        var target = card.getAttribute('data-goto-target') || 's3';
        var sec = document.getElementById(target);
        if (sec) { sec.scrollIntoView({ behavior: 'smooth' }); }
        setTimeout(function () {
          var group = $('#s3');
          activateTab(tab, group || document);
        }, 220);
      });
    });
  }

  /* ---------- 模型 A 流水线 ---------- */
  function initPipeline() {
    var box = $('#pipeSteps'), detail = $('#pipeDetail');
    if (!box || !detail || !window.PIPELINE) { return; }
    function renderStep(i) {
      var st = window.PIPELINE[i];
      $$('.step', box).forEach(function (b, idx) { b.classList.toggle('active', idx === i); b.setAttribute('aria-selected', idx === i ? 'true' : 'false'); });
      detail.innerHTML = '';
      var h = document.createElement('h4'); h.textContent = 'S' + (i + 1) + ' · ' + st.name;
      var sub = document.createElement('div'); sub.className = 'sub'; sub.textContent = '线程阶段 ' + st.time + ' · 代码位置 ' + st.code;
      var grid = document.createElement('div'); grid.className = 'pd-grid';
      var defs = [
        ['机制', st.mech], ['参数', st.param], ['失败分支', st.fail], ['证据数字', st.evi]
      ];
      defs.forEach(function (d, idx) {
        var b = document.createElement('div');
        b.className = 'pd-box' + (idx === 2 ? ' fail' : (idx === 3 ? ' ev' : ''));
        var hh = document.createElement('h5'); hh.textContent = d[0];
        var p = document.createElement('p'); p.textContent = d[1];
        b.appendChild(hh); b.appendChild(p); grid.appendChild(b);
      });
      detail.appendChild(h); detail.appendChild(sub); detail.appendChild(grid);
    }
    window.PIPELINE.forEach(function (st, i) {
      var b = document.createElement('button');
      b.className = 'step'; b.type = 'button'; b.setAttribute('role', 'tab');
      var n = document.createElement('span'); n.className = 'n'; n.textContent = pad2(i + 1);
      var t = document.createElement('span'); t.textContent = st.name;
      b.appendChild(n); b.appendChild(t);
      b.addEventListener('click', function () { renderStep(i); });
      box.appendChild(b);
    });
    renderStep(0);
  }

  /* ---------- 模型 B 因果链 ---------- */
  function initWhyChain() {
    var box = $('#whyChain'), prev = $('#whyPrev'), next = $('#whyNext'), prog = $('#whyProgress');
    if (!box || !window.WHY_CHAIN) { return; }
    var idx = 0;
    function render() {
      box.innerHTML = '';
      window.WHY_CHAIN.forEach(function (step, i) {
        var d = document.createElement('div');
        d.className = 'script-seg' + (i === idx ? ' cur' : '');
        var st = document.createElement('div'); st.className = 'st';
        var tm = document.createElement('span'); tm.className = 'tm'; tm.textContent = 'STEP ' + (i + 1);
        var h = document.createElement('h5'); h.textContent = step.t;
        st.appendChild(tm); st.appendChild(h);
        var p = document.createElement('p'); p.textContent = step.d;
        var ev = document.createElement('div'); ev.className = 'show'; ev.textContent = '证据：' + step.ev;
        d.appendChild(st); d.appendChild(p); d.appendChild(ev);
        if (i !== idx) { d.style.opacity = '0.55'; }
        box.appendChild(d);
      });
      if (prog) { prog.textContent = (idx + 1) + ' / ' + window.WHY_CHAIN.length; }
      if (prev) { prev.disabled = idx === 0; }
      if (next) { next.disabled = idx === window.WHY_CHAIN.length - 1; }
    }
    if (prev) { prev.addEventListener('click', function () { idx = clamp(idx - 1, 0, window.WHY_CHAIN.length - 1); render(); }); }
    if (next) { next.addEventListener('click', function () { idx = clamp(idx + 1, 0, window.WHY_CHAIN.length - 1); render(); }); }
    render();
  }

  /* ---------- 打印：展开全部折叠内容 ---------- */
  function initPrint() {
    var opened = [];
    window.addEventListener('beforeprint', function () {
      opened = [];
      $$('details').forEach(function (d) {
        if (!d.open) { d.open = true; opened.push(d); }
      });
      RMA.redrawAll();
    });
    window.addEventListener('afterprint', function () {
      opened.forEach(function (d) { d.open = false; });
      opened = [];
    });
  }

  /* ---------- 注册 ---------- */
  RMA.inits.push(['打印', initPrint]);
  RMA.inits.push(['主题', initTheme]);
  RMA.inits.push(['重置', initReset]);
  RMA.inits.push(['侧栏', initSidebar]);
  RMA.inits.push(['进度', initProgress]);
  RMA.inits.push(['搜索', initSearch]);
  RMA.inits.push(['今日推荐', initToday]);
  RMA.inits.push(['路线按钮', initRouteButtons]);
  RMA.inits.push(['计算器', initCalc]);
  RMA.inits.push(['标签页', initTabs]);
  RMA.inits.push(['知识地图', initMapCards]);
  RMA.inits.push(['流水线', initPipeline]);
  RMA.inits.push(['因果链', initWhyChain]);
})();
