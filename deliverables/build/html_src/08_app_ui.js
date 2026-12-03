/* ===================== 交互逻辑（图表 / 消融 / 创新 / 演示脚本 / 闪卡 / 题库 / 术语 / 速查 / 清单） ===================== */
(function () {
  'use strict';
  var U = RMA.util, $ = U.$, $$ = U.$$, clamp = U.clamp, pal = U.palette, hexA = U.hexA, store = RMA.store;

  function setText(sel, txt) { var el = $(sel); if (el) { el.textContent = txt; } }
  function el(tag, cls, txt) {
    var e = document.createElement(tag);
    if (cls) { e.className = cls; }
    if (txt !== undefined) { e.textContent = txt; }
    return e;
  }
  function axisLabel(ctx, text, x, y, color, size, align) {
    ctx.fillStyle = color; ctx.font = (size || 11) + 'px "Microsoft YaHei", sans-serif';
    ctx.textAlign = align || 'left'; ctx.textBaseline = 'middle'; ctx.fillText(text, x, y);
  }

  /* ---------------- 双模型柱状图 ---------------- */
  function initCompare() {
    var cv = $('#cvCompare'); if (!cv) { return; }
    var mode = 'best';
    var DATA = {
      best: { A: [90.89, 90.90, 89.41, 85.43], B: [91.40, 90.90, 89.40, 80.47] },
      mean: { A: [90.64, 89.41, 88.46, 84.97], B: [91.15, 90.75, 86.96, 80.22] }
    };
    var cats = ['近静止', '远静止', '平移', '旋转'];
    var item = RMA.makeCanvas(cv, function (ctx, w, h) {
      var p = pal();
      var d = DATA[mode];
      var padL = 42, padR = 12, padT = 20, padB = 40;
      var pw = w - padL - padR, ph = h - padT - padB;
      var yMin = 75, yMax = 95;
      function Y(v) { return padT + ph - (v - yMin) / (yMax - yMin) * ph; }
      ctx.strokeStyle = hexA(p.line, 0.55); ctx.lineWidth = 0.6;
      for (var g = 75; g <= 95; g += 5) {
        ctx.beginPath(); ctx.moveTo(padL, Y(g)); ctx.lineTo(padL + pw, Y(g)); ctx.stroke();
        axisLabel(ctx, g + '', padL - 6, Y(g), p.faint, 9.5, 'right');
      }
      axisLabel(ctx, 'DPS', 6, padT - 8, p.muted, 10);
      var groupW = pw / cats.length;
      var barW = Math.min(38, groupW * 0.28);
      cats.forEach(function (c, i) {
        var cx = padL + groupW * (i + 0.5);
        var va = d.A[i], vb = d.B[i];
        [ { v: va, color: p.cyan, off: -barW * 0.62 }, { v: vb, color: p.orange, off: barW * 0.62 } ].forEach(function (bb) {
          var y = Y(bb.v), base = Y(yMin);
          ctx.fillStyle = hexA(bb.color, 0.85);
          ctx.fillRect(cx + bb.off - barW / 2, y, barW, base - y);
          ctx.fillStyle = bb.color;
          ctx.font = '10px ui-monospace, Consolas, monospace';
          ctx.textAlign = 'center'; ctx.textBaseline = 'bottom';
          ctx.fillText(bb.v.toFixed(2), cx + bb.off, y - 3);
        });
        axisLabel(ctx, c, cx, h - 12, p.muted, 11, 'center');
      });
      axisLabel(ctx, mode === 'best' ? 'best-of-2（12-02 live）' : 'mean（两次均值）', padL + pw, padT - 8, p.faint, 10, 'right');
    });
    $$('[data-compare-mode]').forEach(function (b) {
      b.addEventListener('click', function () {
        mode = b.getAttribute('data-compare-mode');
        $$('[data-compare-mode]').forEach(function (x) { x.classList.toggle('active', x === b); });
        item.draw();
      });
    });
  }

  /* ---------------- 五维雷达 ---------------- */
  function initRadar() {
    var cv = $('#cvRadar'); if (!cv) { return; }
    RMA.makeCanvas(cv, function (ctx, w, h) {
      var p = pal();
      var dims = ['检测能力', '延迟', '依赖/现场风险', '稳定性', '可复现/方差'];
      var A = [3, 5, 5, 5, 5], B = [5, 3, 2, 3, 3.5];
      var cx = w / 2, cy = h / 2 + 4, R = Math.min(w, h) * 0.34;
      var n = dims.length;
      function point(i, v) {
        var ang = -Math.PI / 2 + i * 2 * Math.PI / n;
        return [cx + Math.cos(ang) * R * v / 5, cy + Math.sin(ang) * R * v / 5];
      }
      for (var ring = 1; ring <= 5; ring++) {
        ctx.beginPath();
        for (var i = 0; i < n; i++) {
          var pt = point(i, ring);
          if (i === 0) { ctx.moveTo(pt[0], pt[1]); } else { ctx.lineTo(pt[0], pt[1]); }
        }
        ctx.closePath();
        ctx.strokeStyle = hexA(p.line, ring === 5 ? 0.6 : 0.32); ctx.lineWidth = 0.8;
        ctx.stroke();
      }
      dims.forEach(function (dd, i) {
        var edge = point(i, 5);
        ctx.strokeStyle = hexA(p.line, 0.3); ctx.lineWidth = 0.7;
        ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(edge[0], edge[1]); ctx.stroke();
        var lp = point(i, 6.1);
        axisLabel(ctx, dd, lp[0], lp[1], p.muted, 10.5, 'center');
      });
      function poly(arr, color, fillA) {
        ctx.beginPath();
        arr.forEach(function (v, i) { var pt = point(i, v); if (i === 0) { ctx.moveTo(pt[0], pt[1]); } else { ctx.lineTo(pt[0], pt[1]); } });
        ctx.closePath();
        ctx.fillStyle = hexA(color, fillA); ctx.fill();
        ctx.strokeStyle = color; ctx.lineWidth = 1.8; ctx.stroke();
        arr.forEach(function (v, i) { var pt = point(i, v); ctx.fillStyle = color; ctx.beginPath(); ctx.arc(pt[0], pt[1], 2.6, 0, Math.PI * 2); ctx.fill(); });
      }
      poly(A, p.cyan, 0.16);
      poly(B, p.orange, 0.12);
      axisLabel(ctx, '5 = 最优（主观评分，仅示意结构差异）', 10, h - 10, p.faint, 10);
    });
  }

  /* ---------------- 版本阶梯 ---------------- */
  function initDpsLadder() {
    var cv = $('#cvDpsLadder'); if (!cv) { return; }
    RMA.makeCanvas(cv, function (ctx, w, h) {
      var p = pal();
      var rows = [
        { name: 'A 11-27（QF 未修）', v: 75.11, color: p.faint, note: '不可混表' },
        { name: 'A Round24', v: 84.03, color: p.cyan },
        { name: 'A 清洁 r1', v: 88.59, color: p.cyan },
        { name: 'A live', v: 88.61, color: p.cyan },
        { name: 'A Q 层估计', v: 89.5, color: p.green },
        { name: 'B 11-27（QF 未修）', v: 75.91, color: p.faint, note: '不可混表' },
        { name: 'B Round24', v: 83.08, color: p.orange },
        { name: 'B 完整批', v: 85.36, color: p.orange },
        { name: 'B live', v: 86.97, color: p.orange }
      ];
      var padL = 132, padR = 56, padT = 26, padB = 26;
      var pw = w - padL - padR, ph = h - padT - padB;
      var xMin = 70, xMax = 92;
      function X(v) { return padL + (v - xMin) / (xMax - xMin) * pw; }
      ctx.strokeStyle = hexA(p.line, 0.5); ctx.lineWidth = 0.6;
      for (var g = 70; g <= 90; g += 5) {
        ctx.beginPath(); ctx.moveTo(X(g), padT - 6); ctx.lineTo(X(g), padT + ph); ctx.stroke();
        axisLabel(ctx, g + '', X(g), padT + ph + 12, p.faint, 9, 'center');
      }
      var rowH = ph / rows.length;
      rows.forEach(function (r, i) {
        var y = padT + i * rowH + rowH * 0.18;
        var bh = rowH * 0.64;
        ctx.fillStyle = hexA(r.color, 0.85);
        ctx.fillRect(padL, y, Math.max(2, X(r.v) - padL), bh);
        axisLabel(ctx, r.name, padL - 8, y + bh / 2, i === 4 ? p.green : p.muted, 10, 'right');
        axisLabel(ctx, r.v.toFixed(2) + (r.note ? ' · ' + r.note : ''), X(r.v) + 7, y + bh / 2, r.color, 10, 'left');
      });
      axisLabel(ctx, '加权 DPS（权重 20/20/25/35）', w - padR, 12, p.muted, 10, 'right');
    });
  }

  /* ---------------- 延迟图 ---------------- */
  function initLatency() {
    var cv = $('#cvLatency'); if (!cv) { return; }
    RMA.makeCanvas(cv, function (ctx, w, h) {
      var p = pal();
      var rows = [
        { name: 'A 近', v: [9.63, 16.43, 17.85] }, { name: 'A 远', v: [9.51, 15.94, 17.34] },
        { name: 'A 平移', v: [8.75, 13.97, 16.01] }, { name: 'A 旋转', v: [8.52, 13.40, 16.06] },
        { name: 'B 近', v: [10.70, 16.74, 19.51] }, { name: 'B 远', v: [9.02, 13.60, 16.59] },
        { name: 'B 平移', v: [8.85, 13.06, 17.05] }, { name: 'B 旋转', v: [9.01, 20.16, 28.36] }
      ];
      var padL = 34, padR = 10, padT = 18, padB = 40;
      var pw = w - padL - padR, ph = h - padT - padB;
      var maxV = 30;
      function Y(v) { return padT + ph - v / maxV * ph; }
      ctx.strokeStyle = hexA(p.line, 0.55); ctx.lineWidth = 0.6;
      for (var g = 0; g <= maxV; g += 5) {
        ctx.beginPath(); ctx.moveTo(padL, Y(g)); ctx.lineTo(padL + pw, Y(g)); ctx.stroke();
        axisLabel(ctx, g + '', padL - 5, Y(g), p.faint, 9, 'right');
      }
      ctx.strokeStyle = hexA(p.orange, 0.5); ctx.setLineDash([4, 4]); ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(padL, Y(16.7)); ctx.lineTo(padL + pw, Y(16.7)); ctx.stroke(); ctx.setLineDash([]);
      axisLabel(ctx, '16.7 ms 预算', padL + pw - 4, Y(16.7) - 8, p.orange, 9, 'right');
      var gw = pw / rows.length;
      var colors = [p.green, p.orange, p.red];
      rows.forEach(function (r, i) {
        var cx = padL + gw * (i + 0.5);
        var bw = Math.min(13, gw * 0.22);
        r.v.forEach(function (v, k) {
          var x = cx + (k - 1) * (bw + 2);
          ctx.fillStyle = hexA(colors[k], 0.88);
          ctx.fillRect(x - bw / 2, Y(v), bw, Y(0) - Y(v));
          if (k === 2) {
            ctx.fillStyle = v > 16.7 ? p.red : p.muted;
            ctx.font = '9px ui-monospace, Consolas, monospace'; ctx.textAlign = 'center'; ctx.textBaseline = 'bottom';
            ctx.fillText(v.toFixed(1), x, Y(v) - 2);
          }
        });
        axisLabel(ctx, r.name, cx, h - 12, p.muted, 10, 'center');
      });
      axisLabel(ctx, 'ms', 6, padT - 6, p.muted, 10);
    });
  }

  /* ---------------- 旋转失分堆叠 ---------------- */
  function initRotLoss() {
    var cv = $('#cvRotLoss'); if (!cv) { return; }
    RMA.makeCanvas(cv, function (ctx, w, h) {
      var p = pal();
      var rows = [
        { name: 'rot_1（70.04）', seg: [15.16, 3.97, 2.27] },
        { name: 'rot_2（67.61）', seg: [15.50, 6.96, 1.34] }
      ];
      var padL = 96, padR = 18, padT = 26, padB = 46;
      var pw = w - padL - padR, ph = h - padT - padB;
      var maxV = 25;
      function X(v) { return padL + v / maxV * pw; }
      ctx.strokeStyle = hexA(p.line, 0.55); ctx.lineWidth = 0.6;
      for (var g = 0; g <= maxV; g += 5) {
        ctx.beginPath(); ctx.moveTo(X(g), padT); ctx.lineTo(X(g), padT + ph); ctx.stroke();
        axisLabel(ctx, g + '', X(g), padT + ph + 14, p.faint, 9, 'center');
      }
      var colors = [p.red, p.orange, p.cyan];
      var names = ['控制占空', '命中率损失', '其他'];
      rows.forEach(function (r, i) {
        var y = padT + ph * (i === 0 ? 0.32 : 0.72) - 11;
        var x0 = padL;
        r.seg.forEach(function (v, k) {
          ctx.fillStyle = hexA(colors[k], 0.88);
          ctx.fillRect(x0, y, X(v) - padL, 22);
          if (v > 1.5) {
            axisLabel(ctx, v.toFixed(2), x0 + (X(v) - padL) / 2, y + 11, '#081426', 10, 'center');
          }
          x0 = X((x0 - padL) / (pw / maxV) + v);
        });
        axisLabel(ctx, r.name, padL - 8, y + 11, p.muted, 10, 'right');
      });
      axisLabel(ctx, 'DPS（距 91.4 上限）', padL, padT - 10, p.muted, 10);
      axisLabel(ctx, '命中率子项（无关联/mesh/超量程/速度无效）为重叠归因，不可相加', 10, h - 10, p.faint, 9.5);
    });
  }

  /* ---------------- 消融表 ---------------- */
  function initAblation() {
    var body = $('#ablBody'); if (!body || !window.ABLATIONS) { return; }
    var filter = 'all';
    function verdictInfo(v) {
      if (v === 'pos') { return { label: '正', cls: 'good' }; }
      if (v === 'neg') { return { label: '负', cls: 'bad' }; }
      if (v === 'none') { return { label: '不成立/无益', cls: 'warn' }; }
      return { label: '基线', cls: '' };
    }
    function render() {
      body.innerHTML = '';
      window.ABLATIONS.forEach(function (a) {
        if (filter !== 'all') {
          if (filter === 'pos' && a.verdict !== 'pos') { return; }
          if (filter === 'neg' && a.verdict !== 'neg') { return; }
          if (filter === 'none' && a.verdict !== 'none') { return; }
        }
        var tr = document.createElement('tr');
        var info = verdictInfo(a.verdict);
        [String(a.no), a.name, a.target, a.result, info.label, a.action].forEach(function (txt, idx) {
          var td = document.createElement('td');
          td.textContent = txt;
          if (idx === 0) { td.className = 'num'; }
          if (idx === 4) { td.className = info.cls; td.style.textAlign = 'center'; }
          tr.appendChild(td);
        });
        body.appendChild(tr);
      });
      if (!body.children.length) {
        var tr2 = document.createElement('tr');
        var td2 = document.createElement('td');
        td2.colSpan = 6; td2.textContent = '当前筛选下没有条目。'; td2.className = 'muted';
        tr2.appendChild(td2); body.appendChild(tr2);
      }
    }
    $$('[data-abl-filter]').forEach(function (b) {
      b.addEventListener('click', function () {
        filter = b.getAttribute('data-abl-filter');
        $$('[data-abl-filter]').forEach(function (x) { x.classList.toggle('active', x === b); });
        render();
      });
    });
    render();
  }

  /* ---------------- 创新卡 ---------------- */
  function initInnovations() {
    var grid = $('#innoGrid'); if (!grid || !window.INNOVATIONS) { return; }
    var filter = 'all';
    function kindLabel(k) { return k === 'mech' ? '机制创新' : (k === 'eng' ? '工程创新' : '方法创新'); }
    function render() {
      grid.innerHTML = '';
      window.INNOVATIONS.forEach(function (it) {
        if (filter !== 'all' && it.kind !== filter) { return; }
        var card = document.createElement('button');
        card.type = 'button';
        card.className = 'inno-card';
        card.setAttribute('data-kind', it.kind);
        card.setAttribute('data-no', String(it.no));
        card.setAttribute('aria-expanded', 'false');
        var top = el('div', 'ic-top');
        top.appendChild(el('span', 'ic-no', 'NO.' + String(it.no).padStart(2, '0')));
        top.appendChild(el('span', 'tag ' + (it.kind === 'mech' ? 'cyan' : (it.kind === 'eng' ? 'orange' : 'violet')), it.type));
        card.appendChild(top);
        card.appendChild(el('h4', '', it.title));
        card.appendChild(el('div', 'prob', '问题：' + it.problem));
        card.appendChild(el('div', 'evi', '证据：' + it.evi));
        card.appendChild(el('div', 'diff-tag', '与普通/开源区别 → 点击展开'));
        var more = el('div', 'more');
        more.appendChild(el('div', '', '机制：' + it.mech));
        more.appendChild(el('div', '', '补充：' + it.extra));
        card.appendChild(more);
        card.addEventListener('click', function () {
          var open = card.classList.toggle('open');
          card.setAttribute('aria-expanded', open ? 'true' : 'false');
        });
        grid.appendChild(card);
      });
    }
    $$('[data-inno-filter]').forEach(function (b) {
      b.addEventListener('click', function () {
        filter = b.getAttribute('data-inno-filter');
        $$('[data-inno-filter]').forEach(function (x) { x.classList.toggle('active', x === b); });
        render();
      });
    });
    render();
  }

  /* ---------------- 演示脚本 + 计时器 ---------------- */
  function initScripts() {
    var box = $('#scriptBox'); if (!box || !window.SCRIPTS) { return; }
    var mode = '5';
    var timer = { total: 300, remain: 300, running: false, handle: null, elapsed: 0 };
    var display = $('#timerDisplay');
    function fmt(sec) {
      sec = Math.max(0, Math.round(sec));
      return U.pad2(Math.floor(sec / 60)) + ':' + U.pad2(sec % 60);
    }
    function updateTimerUI() {
      if (!display) { return; }
      display.textContent = fmt(timer.remain);
      display.className = 'timer-display' + (timer.remain <= 0 ? ' over' : (timer.remain <= 30 ? ' low' : ''));
    }
    function highlight() {
      if (mode !== '5') { return; }
      var elapsed = timer.total - timer.remain;
      $$('#scriptBox .script-seg').forEach(function (seg, i) {
        var info = window.SCRIPTS.five[i];
        if (!info) { return; }
        seg.classList.toggle('cur', elapsed >= info.s && elapsed < info.e);
      });
    }
    function renderScript() {
      box.innerHTML = '';
      if (mode === '5') {
        window.SCRIPTS.five.forEach(function (seg) {
          var d = el('div', 'script-seg');
          var head = el('div', 'st');
          head.appendChild(el('span', 'tm', seg.t));
          head.appendChild(el('h5', '', seg.title));
          d.appendChild(head);
          d.appendChild(el('p', '', seg.text));
          d.appendChild(el('div', 'show', '展示：' + seg.show));
          box.appendChild(d);
        });
        timer.total = 300;
      } else if (mode === '3') {
        var wrap = el('div', 'table-wrap');
        var table = document.createElement('table'); table.className = 'table';
        var thead = document.createElement('thead');
        var trh = document.createElement('tr');
        ['时间', '内容', '台词要点', '展示'].forEach(function (t) { trh.appendChild(el('th', '', t)); });
        thead.appendChild(trh); table.appendChild(thead);
        var tb = document.createElement('tbody');
        window.SCRIPTS.three.forEach(function (r) {
          var tr = document.createElement('tr');
          tr.appendChild(el('td', 'mono-sm', r.t));
          tr.appendChild(el('td', '', r.title));
          tr.appendChild(el('td', '', r.text));
          tr.appendChild(el('td', 'small', r.show));
          tb.appendChild(tr);
        });
        table.appendChild(tb); wrap.appendChild(table); box.appendChild(wrap);
        timer.total = 180;
      } else {
        var card = el('div', 'card');
        card.style.margin = '0';
        card.appendChild(el('h4', '', '60 秒极简版台词（约 55 s）'));
        card.appendChild(el('p', '', window.SCRIPTS.sixty.text));
        card.appendChild(el('div', 'small muted', '展示：' + window.SCRIPTS.sixty.show));
        box.appendChild(card);
        timer.total = 60;
      }
      timer.remain = timer.total;
      timer.running = false;
      if (timer.handle) { clearInterval(timer.handle); timer.handle = null; }
      updateTimerUI();
      highlight();
    }
    function tick() {
      if (!timer.running) { return; }
      timer.remain -= 0.25;
      if (timer.remain <= 0) { timer.remain = 0; timer.running = false; if (timer.handle) { clearInterval(timer.handle); timer.handle = null; } }
      updateTimerUI();
      highlight();
    }
    $$('[data-script-mode]').forEach(function (b) {
      b.addEventListener('click', function () {
        mode = b.getAttribute('data-script-mode');
        $$('[data-script-mode]').forEach(function (x) { x.classList.toggle('active', x === b); });
        renderScript();
      });
    });
    var start = $('#timerStart'), pause = $('#timerPause'), reset = $('#timerReset');
    if (start) {
      start.addEventListener('click', function () {
        if (timer.remain <= 0) { timer.remain = timer.total; }
        timer.running = true;
        if (timer.handle) { clearInterval(timer.handle); }
        timer.handle = setInterval(tick, 250);
      });
    }
    if (pause) {
      pause.addEventListener('click', function () {
        timer.running = !timer.running;
        if (timer.running) {
          if (timer.handle) { clearInterval(timer.handle); }
          timer.handle = setInterval(tick, 250);
        } else if (timer.handle) { clearInterval(timer.handle); timer.handle = null; }
      });
    }
    if (reset) {
      reset.addEventListener('click', function () {
        timer.running = false;
        if (timer.handle) { clearInterval(timer.handle); timer.handle = null; }
        timer.remain = timer.total;
        updateTimerUI();
        highlight();
      });
    }
    renderScript();
  }

  /* ---------------- 闪卡 ---------------- */
  function initFlashcards() {
    var card = $('#flashcard'); if (!card || !window.FLASHCARDS) { return; }
    var marks = store.get('cards', {});
    var total = window.FLASHCARDS.length;
    var idx = 0, flipped = false;
    setText('#flashTotal', String(total));
    function knownCount() { var n = 0; Object.keys(marks).forEach(function (k) { if (marks[k] === 1) { n++; } }); return n; }
    function unknownCount() { var n = 0; Object.keys(marks).forEach(function (k) { if (marks[k] === 0) { n++; } }); return n; }
    function updateMeta() {
      setText('#flashCounter', String(idx + 1));
      setText('#flashKnown', String(knownCount()));
      setText('#flashUnknown', String(unknownCount()));
      var marked = Object.keys(marks).length;
      var bar = $('#flashBar'); if (bar) { bar.style.width = clamp(marked / total * 100, 0, 100).toFixed(1) + '%'; }
    }
    function render() {
      var f = window.FLASHCARDS[idx];
      if (!f) { return; }
      setText('#flashQ', f.q);
      setText('#flashA', f.a);
      setText('#flashE', '证据：' + f.e);
      setText('#flashTag', f.tag);
      setText('#flashFrontTag', 'Q' + (idx + 1) + ' · ' + f.tag);
      card.classList.toggle('flipped', flipped);
      updateMeta();
    }
    function flip() { flipped = !flipped; card.classList.toggle('flipped', flipped); }
    function go(n) { idx = (n + total) % total; flipped = false; render(); }
    function mark(val) {
      marks[idx] = val; store.set('cards', marks);
      updateMeta();
      var nextIdx = idx;
      for (var k = 1; k <= total; k++) {
        var cand = (idx + k) % total;
        if (!Object.prototype.hasOwnProperty.call(marks, String(cand))) { nextIdx = cand; break; }
      }
      setTimeout(function () { idx = nextIdx; flipped = false; render(); }, 160);
    }
    card.addEventListener('click', flip);
    card.addEventListener('keydown', function (e) {
      if (e.key === ' ' || e.key === 'Enter') { e.preventDefault(); e.stopPropagation(); flip(); }
    });
    $('#flashFlip').addEventListener('click', flip);
    $('#flashNext').addEventListener('click', function () { go(idx + 1); });
    $('#flashPrev').addEventListener('click', function () { go(idx - 1); });
    $('#flashShuffle').addEventListener('click', function () { go(Math.floor(Math.random() * total)); });
    $('#flashKnownBtn').addEventListener('click', function () { mark(1); });
    $('#flashUnknownBtn').addEventListener('click', function () { mark(0); });
    $('#flashReset').addEventListener('click', function () {
      marks = {}; store.set('cards', marks); idx = 0; flipped = false; render();
    });
    document.addEventListener('keydown', function (e) {
      var panel = $('#tab-flash');
      if (!panel || !panel.classList.contains('active')) { return; }
      if (e.defaultPrevented) { return; }
      var activeTag = document.activeElement ? document.activeElement.tagName : '';
      if (/^(INPUT|TEXTAREA|SELECT)$/.test(activeTag)) { return; }
      if (e.key === ' ' && /^(BUTTON|A|SUMMARY)$/.test(activeTag)) { return; }
      if (e.key === ' ') { e.preventDefault(); flip(); }
      else if (e.key === 'ArrowRight') { e.preventDefault(); mark(1); }
      else if (e.key === 'ArrowLeft') { e.preventDefault(); mark(0); }
    });
    render();
  }

  /* ---------------- 选择题 / 错题本 ---------------- */
  function initQuiz() {
    var optsBox = $('#quizOpts'); if (!optsBox || !window.QUIZ) { return; }
    var total = window.QUIZ.length;
    var order = window.QUIZ.map(function (_, i) { return i; });
    var pos = 0, score = 0, answered = {};
    var wrong = store.get('quizWrong', []);
    if (!Array.isArray(wrong)) { wrong = []; }
    setText('#quizTotal', String(total));
    function persistWrong() { store.set('quizWrong', wrong); updateWrongCount(); renderWrongList(); }
    function updateWrongCount() { setText('#quizWrongCount', String(wrong.length)); }
    function renderWrongList() {
      var list = $('#quizWrongList'); if (!list) { return; }
      list.innerHTML = '';
      if (!wrong.length) {
        list.appendChild(el('div', 'wrong-item', '还没有错题。答错的题会自动进入这里，可点“只练错题”重做。'));
        return;
      }
      wrong.forEach(function (qi) {
        var q = window.QUIZ[qi]; if (!q) { return; }
        var d = el('div', 'wrong-item');
        d.appendChild(el('b', '', 'Q' + (qi + 1) + '：' + q.q));
        d.appendChild(el('div', '', '正确答案：' + q.o[q.a]));
        d.appendChild(el('div', 'muted', '解析：' + q.x));
        list.appendChild(d);
      });
    }
    function renderQuestion() {
      var qi = order[pos];
      var q = window.QUIZ[qi];
      if (!q) { return; }
      setText('#quizCounter', String(pos + 1));
      setText('#quizTag', q.tag);
      setText('#quizQuestion', q.q);
      setText('#quizScore', String(score));
      var bar = $('#quizBar'); if (bar) { bar.style.width = ((pos / order.length) * 100).toFixed(1) + '%'; }
      optsBox.innerHTML = '';
      var letters = ['A', 'B', 'C', 'D'];
      q.o.forEach(function (text, i) {
        var b = document.createElement('button');
        b.type = 'button';
        b.className = 'quiz-opt';
        b.appendChild(el('span', 'ol', letters[i]));
        b.appendChild(el('span', '', text));
        b.addEventListener('click', function () { choose(qi, i, b); });
        optsBox.appendChild(b);
      });
      var ex = $('#quizExplain'); if (ex) { ex.classList.remove('show'); ex.innerHTML = ''; }
      var nextBtn = $('#quizNext'); if (nextBtn) { nextBtn.disabled = false; }
      setText('#quizState', '选择一个答案后即时判分并给解析');
      if (answered[qi] !== undefined) { restoreAnswer(qi, answered[qi]); }
    }
    function restoreAnswer(qi, chosen) {
      var q = window.QUIZ[qi];
      $$('#quizOpts .quiz-opt').forEach(function (b, i) {
        b.disabled = true;
        if (i === q.a) { b.classList.add('correct'); }
        if (i === chosen && chosen !== q.a) { b.classList.add('wrong'); }
      });
      showExplain(q);
    }
    function showExplain(q) {
      var ex = $('#quizExplain');
      if (!ex) { return; }
      ex.innerHTML = '';
      ex.appendChild(el('b', '', '解析：'));
      ex.appendChild(document.createTextNode(q.x));
      ex.classList.add('show');
    }
    function choose(qi, chosen, btn) {
      if (answered[qi] !== undefined) { return; }
      var q = window.QUIZ[qi];
      answered[qi] = chosen;
      var opts = $$('#quizOpts .quiz-opt');
      opts.forEach(function (b, i) {
        b.disabled = true;
        if (i === q.a) { b.classList.add('correct'); }
        if (i === chosen && chosen !== q.a) { b.classList.add('wrong'); }
      });
      if (chosen === q.a) {
        score++;
        setText('#quizState', '答对了。' + (pos + 1 < order.length ? '继续下一题。' : '这是最后一题。'));
      } else {
        if (wrong.indexOf(qi) < 0) { wrong.push(qi); persistWrong(); }
        setText('#quizState', '答错了，已加入错题本。');
      }
      setText('#quizScore', String(score));
      showExplain(q);
    }
    function next() {
      if (pos + 1 < order.length) { pos++; renderQuestion(); }
      else {
        setText('#quizState', '本轮完成：得分 ' + score + ' / ' + order.length + '。可点“重做全部”或“只练错题”。');
        var bar = $('#quizBar'); if (bar) { bar.style.width = '100%'; }
        var nextBtn = $('#quizNext'); if (nextBtn) { nextBtn.disabled = true; }
      }
    }
    function restart(list) {
      order = list ? list.slice() : window.QUIZ.map(function (_, i) { return i; });
      pos = 0; score = 0; answered = {};
      renderQuestion();
    }
    $('#quizNext').addEventListener('click', next);
    $('#quizRestart').addEventListener('click', function () { restart(null); });
    $('#quizWrongOnly').addEventListener('click', function () {
      if (!wrong.length) { setText('#quizState', '错题本为空，先做一轮全部题目。'); return; }
      restart(wrong);
    });
    updateWrongCount();
    renderWrongList();
    renderQuestion();
  }

  /* ---------------- 术语表 ---------------- */
  function initTerms() {
    var grid = $('#termGrid'); if (!grid || !window.TERMS) { return; }
    var input = $('#termSearch');
    var total = window.TERMS.length;
    function esc(s) { return String(s).replace(/[&<>"]/g, function (c) { return { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]; }); }
    function markText(text, q) {
      var safe = esc(text);
      if (!q) { return safe; }
      var pattern = new RegExp('(' + q.replace(/[.*+?^${}()|[\]\\]/g, '\\$&') + ')', 'ig');
      return safe.replace(pattern, '<mark>$1</mark>');
    }
    function render() {
      var q = (input && input.value || '').trim();
      var ql = q.toLowerCase();
      var shown = 0;
      grid.innerHTML = '';
      window.TERMS.forEach(function (t) {
        var hay = (t.cn + ' ' + t.en + ' ' + t.def + ' ' + t.cat).toLowerCase();
        if (ql && hay.indexOf(ql) < 0) { return; }
        shown++;
        var card = el('div', 'term-card');
        var h = document.createElement('h5');
        h.innerHTML = markText(t.cn, q);
        var en = el('span', 'en');
        en.innerHTML = markText(t.en, q);
        var def = document.createElement('p');
        def.innerHTML = markText(t.def, q);
        var tag = el('span', 'tag', t.cat);
        tag.style.marginTop = '5px';
        card.appendChild(h); card.appendChild(en); card.appendChild(def); card.appendChild(tag);
        grid.appendChild(card);
      });
      setText('#termCount', '显示 ' + shown + ' / ' + total);
      if (!shown) {
        grid.appendChild(el('div', 'search-empty', '没有匹配的术语，试试更短的关键词。'));
      }
    }
    if (input) { input.addEventListener('input', render); }
    render();
  }

  /* ---------------- 关键数字 ---------------- */
  function initNumbers() {
    var grid = $('#numGrid'); if (!grid || !window.NUMBERS) { return; }
    window.NUMBERS.forEach(function (n) {
      var card = el('div', 'num-card');
      card.appendChild(el('span', '', n.l));
      card.appendChild(el('b', '', n.v));
      card.appendChild(el('small', '', n.n));
      grid.appendChild(card);
    });
  }

  /* ---------------- 现场清单 ---------------- */
  function initChecklist() {
    var box = $('#checklist'); if (!box || !window.CHECKLIST) { return; }
    var state = store.get('checklist', {});
    if (!state || typeof state !== 'object') { state = {}; }
    function updateProgress() {
      var done = 0;
      window.CHECKLIST.forEach(function (_, i) { if (state[i]) { done++; } });
      setText('#checkProgress', '已完成 ' + done + ' / ' + window.CHECKLIST.length);
    }
    function render() {
      box.innerHTML = '';
      window.CHECKLIST.forEach(function (item, i) {
        var lab = document.createElement('label');
        lab.className = 'check-item' + (state[i] ? ' checked' : '');
        var cb = document.createElement('input');
        cb.type = 'checkbox';
        cb.checked = !!state[i];
        cb.setAttribute('aria-label', item.t);
        var span = el('span', 'ck-text', item.t);
        var tag = el('span', 'ck-tag', item.tag);
        cb.addEventListener('change', function () {
          state[i] = cb.checked ? 1 : 0;
          store.set('checklist', state);
          lab.classList.toggle('checked', cb.checked);
          updateProgress();
        });
        lab.appendChild(cb); lab.appendChild(span); lab.appendChild(tag);
        box.appendChild(lab);
      });
      updateProgress();
    }
    var reset = $('#checkReset');
    if (reset) {
      reset.addEventListener('click', function () {
        state = {}; store.set('checklist', state); render();
      });
    }
    render();
  }

  RMA.inits.push(['对比柱状图', initCompare]);
  RMA.inits.push(['版本阶梯', initDpsLadder]);
  RMA.inits.push(['五维雷达', initRadar]);
  RMA.inits.push(['延迟图', initLatency]);
  RMA.inits.push(['旋转失分图', initRotLoss]);
  RMA.inits.push(['消融表', initAblation]);
  RMA.inits.push(['创新卡', initInnovations]);
  RMA.inits.push(['演示脚本', initScripts]);
  RMA.inits.push(['闪卡', initFlashcards]);
  RMA.inits.push(['题库', initQuiz]);
  RMA.inits.push(['术语表', initTerms]);
  RMA.inits.push(['数字速查', initNumbers]);
  RMA.inits.push(['检查清单', initChecklist]);

  /* ---------------- 启动 ---------------- */
  function runAll() {
    RMA.inits.forEach(function (pair) {
      try { pair[1](); } catch (err) { console.error('[init] ' + pair[0] + ' 失败', err); }
    });
    window.setTimeout(function () { RMA.redrawAll(); }, 120);
    window.addEventListener('load', function () { RMA.redrawAll(); });
  }
  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', runAll);
  } else {
    runAll();
  }
})();
