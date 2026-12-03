/* ===================== 交互逻辑（实验室：投影 / 弹道 / 提前量 / 旋转选板 / 滤波 / 检测阈值） ===================== */
(function () {
  'use strict';
  var U = RMA.util, $ = U.$, $$ = U.$$, clamp = U.clamp, pal = U.palette, hexA = U.hexA;
  var G = 9.81;

  function setText(sel, txt) { var el = $(sel); if (el) { el.textContent = txt; } }
  function setHTML(sel, html) { var el = $(sel); if (el) { el.innerHTML = html; } }
  function onInput(ids, fn) {
    ids.forEach(function (id) {
      var el = $('#' + id);
      if (el) { el.addEventListener('input', fn); el.addEventListener('change', fn); }
    });
  }
  function drawArrow(ctx, x1, y1, x2, y2, color, width) {
    ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = width || 1.4;
    ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    var ang = Math.atan2(y2 - y1, x2 - x1), s = 6;
    ctx.beginPath(); ctx.moveTo(x2, y2);
    ctx.lineTo(x2 - s * Math.cos(ang - 0.4), y2 - s * Math.sin(ang - 0.4));
    ctx.lineTo(x2 - s * Math.cos(ang + 0.4), y2 - s * Math.sin(ang + 0.4));
    ctx.closePath(); ctx.fill();
  }
  function label(ctx, text, x, y, color, size, align) {
    ctx.fillStyle = color; ctx.font = (size || 12) + 'px "Microsoft YaHei", sans-serif';
    ctx.textAlign = align || 'left'; ctx.textBaseline = 'middle'; ctx.fillText(text, x, y);
  }

  /* ---------------- LAB 1：相机投影 ---------------- */
  function initProj() {
    var cv = $('#cvProj'); if (!cv) { return; }
    var item = RMA.makeCanvas(cv, function (ctx, w, h) {
      var p = pal();
      var fx = parseFloat($('#projFx').value) || 1303.7;
      var Z = parseFloat($('#projZ').value) || 4.5;
      var Wm = parseFloat($('#projW').value) || 0.1258;
      var Hm = 0.0596;
      var pxW = fx * Wm / Z, pxH = fx * Hm / Z;
      var fov = 2 * Math.atan(720 / fx) * 180 / Math.PI;
      var mPerPx = Z / fx;
      setText('#vProjFx', fx.toFixed(1));
      setText('#vProjZ', Z.toFixed(1));
      setText('#vProjW', Wm.toFixed(3));
      setText('#projPxW', pxW.toFixed(1) + ' px');
      setText('#projPxH', pxH.toFixed(1) + ' px');
      setText('#projFov', fov.toFixed(1) + '°');
      setText('#projPxM', (mPerPx * 100).toFixed(2) + ' cm/px');
      setText('#projRatio', (pxW / 1440 * 100).toFixed(2) + '%');
      setText('#projCenter', '画面中心（偏移 0）');

      var pad = 12;
      var scale = Math.min((w - pad * 2) / 1440, (h - pad * 2) / 1080);
      var iw = 1440 * scale, ih = 1080 * scale;
      var ox = (w - iw) / 2, oy = (h - ih) / 2;
      ctx.fillStyle = hexA(p.cyan, 0.04); ctx.fillRect(ox, oy, iw, ih);
      ctx.strokeStyle = hexA(p.cyan, 0.4); ctx.lineWidth = 1; ctx.strokeRect(ox, oy, iw, ih);
      ctx.strokeStyle = hexA(p.line, 0.5); ctx.lineWidth = 0.6;
      for (var gx = 1; gx < 6; gx++) {
        var x = ox + iw * gx / 6;
        ctx.beginPath(); ctx.moveTo(x, oy); ctx.lineTo(x, oy + ih); ctx.stroke();
      }
      for (var gy = 1; gy < 6; gy++) {
        var y = oy + ih * gy / 6;
        ctx.beginPath(); ctx.moveTo(ox, y); ctx.lineTo(ox + iw, y); ctx.stroke();
      }
      var cx = ox + iw / 2, cy = oy + ih / 2;
      var bw = Math.max(2, pxW * scale), bh = Math.max(2, pxH * scale);
      ctx.fillStyle = hexA(p.orange, 0.85);
      ctx.fillRect(cx - bw / 2, cy - bh / 2, bw, bh);
      ctx.strokeStyle = p.orange; ctx.lineWidth = 1;
      ctx.strokeRect(cx - bw / 2 - 2, cy - bh / 2 - 2, bw + 4, bh + 4);
      label(ctx, '1440 × 1080 像素平面', ox + 8, oy + 14, p.muted, 11);
      label(ctx, '装甲板 ' + pxW.toFixed(1) + ' × ' + pxH.toFixed(1) + ' px', Math.min(w - 8, cx + bw / 2 + 8), cy, p.orange, 11);
      label(ctx, 'fx=' + fx.toFixed(0) + ' px · Z=' + Z.toFixed(2) + ' m · FOV=' + fov.toFixed(1) + '°', ox + 8, oy + ih - 12, p.muted, 11);
    });
    onInput(['projFx', 'projZ', 'projW'], function () { item.draw(); });
  }

  /* ---------------- LAB 2：弹道 ---------------- */
  function initBall() {
    var cv = $('#cvBall'); if (!cv) { return; }
    var item = RMA.makeCanvas(cv, function (ctx, w, h) {
      var p = pal();
      var v0 = parseFloat($('#ballV0').value) || 25;
      var d = parseFloat($('#ballD').value) || 3;
      var hh = parseFloat($('#ballH').value) || 0;
      setText('#vBallV0', v0.toFixed(1));
      setText('#vBallD', d.toFixed(1));
      setText('#vBallH', hh.toFixed(2));
      var a = G * d * d / (2 * v0 * v0);
      var delta = d * d - 4 * a * (a + hh);
      var ok = delta >= 0;
      var theta = null, tf = null, drop = null, theta2 = null;
      if (ok) {
        var sq = Math.sqrt(delta);
        var u1 = (d - sq) / (2 * a);
        var u2 = (d + sq) / (2 * a);
        theta = Math.atan(u1) * 180 / Math.PI;
        theta2 = Math.atan(u2) * 180 / Math.PI;
        var rad = Math.atan(u1);
        tf = d / (v0 * Math.cos(rad));
        drop = 0.5 * G * tf * tf;
        setText('#ballTheta', theta.toFixed(2) + '°');
        setText('#ballTf', (tf * 1000).toFixed(1) + ' ms');
        setText('#ballDrop', (drop * 100).toFixed(2) + ' cm');
        setText('#ballDelta', delta.toFixed(3));
        setText('#ballTheta2', theta2.toFixed(2) + '°');
        setText('#ballIter', '≈ 3 次 |Δ t_f| 小于 1 ms');
        setHTML('#ballStatus', '<b>命中</b>：低伸解 θ=' + theta.toFixed(2) + '°，抬枪后子弹在 t_f=' + (tf * 1000).toFixed(0) + ' ms 到达靶心。');
      } else {
        setText('#ballTheta', '无解');
        setText('#ballTf', '—');
        setText('#ballDrop', '—');
        setText('#ballDelta', delta.toFixed(3));
        setText('#ballTheta2', '—');
        setText('#ballIter', '—');
        setHTML('#ballStatus', '<b>无解</b>：判别式 Δ 小于 0，物理上打不到；代码返回空 Command（fail-closed），不控制、不开火。');
      }
      var xMin = 0, xMax = Math.max(d * 1.18, 1);
      var yMin = Math.min(-0.35, hh - 0.4, ok ? -(drop + 0.25) : -0.35);
      var yMax = Math.max(hh + 0.45, 0.6, ok ? Math.max(hh, 0) + 0.25 : 0.6);
      var ml = 44, mr = 16, mt = 16, mb = 30;
      var pw = w - ml - mr, ph = h - mt - mb;
      function X(x) { return ml + (x - xMin) / (xMax - xMin) * pw; }
      function Y(y) { return mt + ph - (y - yMin) / (yMax - yMin) * ph; }
      ctx.strokeStyle = hexA(p.line, 0.6); ctx.lineWidth = 0.6;
      for (var i = 0; i <= 4; i++) {
        var yy = mt + ph * i / 4;
        ctx.beginPath(); ctx.moveTo(ml, yy); ctx.lineTo(ml + pw, yy); ctx.stroke();
      }
      ctx.strokeStyle = hexA(p.muted, 0.7); ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(ml, Y(0)); ctx.lineTo(ml + pw, Y(0)); ctx.stroke();
      label(ctx, 'x (m)', ml + pw, mt + ph + 16, p.muted, 10, 'right');
      label(ctx, 'y (m)', ml - 6, mt + 6, p.muted, 10, 'right');
      for (var t = 0; t <= 4; t++) {
        var xv = xMin + (xMax - xMin) * t / 4;
        label(ctx, xv.toFixed(1), X(xv), mt + ph + 14, p.faint, 9, 'center');
      }
      ctx.fillStyle = hexA(p.cyan, 0.9);
      ctx.beginPath(); ctx.arc(X(0), Y(0), 4, 0, Math.PI * 2); ctx.fill();
      label(ctx, '炮口', X(0) + 8, Y(0) - 10, p.cyan, 10);
      var targetW = 0.08;
      ctx.fillStyle = hexA(p.green, 0.9);
      ctx.fillRect(X(d) - 4, Y(hh) - 18, 8, 18);
      ctx.strokeStyle = p.green; ctx.lineWidth = 1.2;
      ctx.strokeRect(X(d) - 12, Y(hh) - 22, 24, 26);
      label(ctx, '靶', X(d), Y(hh) + 14, p.green, 10, 'center');
      if (ok) {
        var rad = theta * Math.PI / 180;
        var N = 90;
        ctx.strokeStyle = p.cyan; ctx.lineWidth = 1.8;
        ctx.beginPath();
        for (var k = 0; k <= N; k++) {
          var tt = tf * k / N;
          var px = v0 * Math.cos(rad) * tt;
          var py = v0 * Math.sin(rad) * tt - 0.5 * G * tt * tt;
          if (k === 0) { ctx.moveTo(X(px), Y(py)); } else { ctx.lineTo(X(px), Y(py)); }
        }
        ctx.stroke();
        var rad2 = theta2 * Math.PI / 180;
        ctx.strokeStyle = hexA(p.orange, 0.55); ctx.lineWidth = 1.2; ctx.setLineDash([4, 4]);
        var tf2 = d / (v0 * Math.cos(rad2));
        ctx.beginPath();
        for (var k2 = 0; k2 <= N; k2++) {
          var t2 = tf2 * k2 / N;
          var px2 = v0 * Math.cos(rad2) * t2;
          var py2 = v0 * Math.sin(rad2) * t2 - 0.5 * G * t2 * t2;
          if (k2 === 0) { ctx.moveTo(X(px2), Y(py2)); } else { ctx.lineTo(X(px2), Y(py2)); }
        }
        ctx.stroke(); ctx.setLineDash([]);
        ctx.strokeStyle = hexA(p.muted, 0.8); ctx.setLineDash([3, 3]); ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(X(0), Y(0)); ctx.lineTo(X(d), Y(hh)); ctx.stroke(); ctx.setLineDash([]);
        label(ctx, '直线瞄准', (X(0) + X(d)) / 2, (Y(0) + Y(hh)) / 2 - 8, p.muted, 10, 'center');
        drawArrow(ctx, X(d), Y(hh), X(d), Y(hh - drop), p.orange, 1.2);
        label(ctx, '下坠 ' + (drop * 100).toFixed(1) + ' cm', X(d) - 6, Y(hh - drop / 2), p.orange, 10, 'right');
      } else {
        ctx.strokeStyle = hexA(p.red, 0.8); ctx.setLineDash([4, 4]); ctx.lineWidth = 1.2;
        ctx.beginPath(); ctx.moveTo(X(0), Y(0)); ctx.lineTo(X(d), Y(hh)); ctx.stroke(); ctx.setLineDash([]);
        label(ctx, '打不到：Δ 小于 0', ml + pw / 2, mt + 20, p.red, 12, 'center');
      }
      label(ctx, 'v0=' + v0.toFixed(1) + ' m/s · d=' + d.toFixed(1) + ' m · h=' + hh.toFixed(2) + ' m', ml, mt + 8, p.muted, 11);
    });
    onInput(['ballV0', 'ballD', 'ballH'], function () { item.draw(); });
  }

  /* ---------------- LAB 3：提前量 ---------------- */
  function initLead() {
    var cv = $('#cvLead'); if (!cv) { return; }
    var mode = 'lead', t0 = performance.now(), st = { ctx: null, w: 0, h: 0 };
    var MODE = { lead: '有提前量', nolead: '无提前量' };
    function fit() {
      var rect = cv.getBoundingClientRect();
      var w = Math.max(240, Math.round(rect.width || 300));
      var h = Math.max(150, Math.round(cv.clientHeight || 272));
      var dpr = Math.min(window.devicePixelRatio || 1, 2);
      cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
      var ctx = cv.getContext('2d');
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      st.ctx = ctx; st.w = w; st.h = h;
    }
    function frame() {
      if (!cv.isConnected) { return; }
      if (!st.ctx) { fit(); }
      var ctx = st.ctx, w = st.w, h = st.h, p = pal();
      var speed = parseFloat($('#leadSpeed').value) || 1.0;
      var lat = (parseFloat($('#leadLat').value) || 0) / 1000;
      var omega = 2, amp = speed / omega, tf = 4.5 / 25;
      var t = (performance.now() - t0) / 1000;
      var obs = amp * Math.sin(omega * (t - lat));
      var realHit = amp * Math.sin(omega * (t + tf));
      var aim = mode === 'lead' ? amp * Math.sin(omega * (t + tf)) : obs;
      var err = Math.abs(aim - realHit) * 100;
      var half = 6.29;
      var hit = err <= half;
      setText('#vLeadSpeed', speed.toFixed(2));
      setText('#vLeadLat', String(Math.round(lat * 1000)));
      setText('#leadErr', err.toFixed(1) + ' cm');
      setText('#leadObs', (obs * 100).toFixed(1) + ' cm');
      setText('#leadReal', (realHit * 100).toFixed(1) + ' cm');
      setText('#leadStatus', hit ? '命中' : '脱靶');
      var statusEl = $('#leadStatus');
      if (statusEl) { statusEl.className = hit ? 'gr' : 'rd'; }
      ctx.clearRect(0, 0, w, h);
      var pad = 26, midY = h * 0.6, span = Math.max(0.55, amp * 1.35);
      function X(v) { return w / 2 + clamp(v / span, -1, 1) * (w / 2 - pad); }
      ctx.strokeStyle = hexA(p.line, 0.7); ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(pad, midY); ctx.lineTo(w - pad, midY); ctx.stroke();
      for (var i = -2; i <= 2; i++) {
        var gx = X(i * span / 2);
        ctx.strokeStyle = hexA(p.line, 0.5); ctx.beginPath(); ctx.moveTo(gx, midY - 6); ctx.lineTo(gx, midY + 6); ctx.stroke();
      }
      ctx.fillStyle = hexA(p.green, 0.9);
      ctx.fillRect(X(realHit) - 13, midY - 34, 26, 50);
      ctx.strokeStyle = p.green; ctx.lineWidth = 1.4;
      ctx.strokeRect(X(realHit) - 13, midY - 34, 26, 50);
      label(ctx, '子弹到达时靶位', X(realHit), midY - 44, p.green, 10, 'center');
      ctx.strokeStyle = hexA(p.cyan, 0.8); ctx.lineWidth = 1.2;
      ctx.beginPath(); ctx.arc(X(obs), midY + 62, 5, 0, Math.PI * 2); ctx.stroke();
      label(ctx, '观测到', X(obs), midY + 76, p.cyan, 9, 'center');
      ctx.strokeStyle = hit ? p.green : p.red; ctx.lineWidth = 2;
      var ax = X(aim);
      ctx.beginPath(); ctx.moveTo(ax - 11, midY - 18); ctx.lineTo(ax + 11, midY - 18);
      ctx.moveTo(ax, midY - 30); ctx.lineTo(ax, midY - 4); ctx.stroke();
      label(ctx, mode === 'lead' ? '预测瞄准点' : '直接瞄观测点', ax, midY - 40, hit ? p.green : p.red, 10, 'center');
      if (!hit) {
        ctx.strokeStyle = hexA(p.red, 0.85); ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(X(aim), midY + 8); ctx.lineTo(X(realHit), midY + 8); ctx.stroke();
        label(ctx, err.toFixed(1) + ' cm', (X(aim) + X(realHit)) / 2, midY + 20, p.red, 11, 'center');
      }
      label(ctx, MODE[mode] + ' · 延迟 ' + Math.round(lat * 1000) + ' ms · 飞行 ' + Math.round(tf * 1000) + ' ms · 峰值 ' + speed.toFixed(2) + ' m/s', pad, 16, p.muted, 11);
      label(ctx, '正弦往复靶（幅值 ' + (amp * 100).toFixed(1) + ' cm，ω=2 rad/s）', pad, 34, p.faint, 10);
      window.requestAnimationFrame(frame);
    }
    $$('[data-lead-mode]').forEach(function (b) {
      b.addEventListener('click', function () {
        mode = b.getAttribute('data-lead-mode');
        $$('[data-lead-mode]').forEach(function (x) { x.classList.toggle('active', x === b); });
      });
    });
    window.addEventListener('resize', function () { st.ctx = null; });
    window.requestAnimationFrame(frame);
  }

  /* ---------------- LAB 4：旋转靶选板 ---------------- */
  function initRot() {
    var cv = $('#cvRot'); if (!cv) { return; }
    var pick = 0;
    function facingAt(phaseRad, k, leadRad) {
      var ang = phaseRad + k * Math.PI / 2 + leadRad;
      return -Math.cos(ang);
    }
    function bestOf(phaseRad, leadRad) {
      var best = 0, bv = -2;
      for (var k = 0; k < 4; k++) { var v = facingAt(phaseRad, k, leadRad); if (v > bv) { bv = v; best = k; } }
      return { idx: best, val: bv };
    }
    var item = RMA.makeCanvas(cv, function (ctx, w, h) {
      var p = pal();
      var omega = parseFloat($('#rotW').value) || 2;
      var phaseDeg = parseFloat($('#rotPhase').value) || 0;
      var leadMs = parseFloat($('#rotLead').value) || 220;
      var useHyst = $('#rotHyst') ? $('#rotHyst').checked : true;
      var phase = (phaseDeg % 360) * Math.PI / 180;
      var leadRad = omega * leadMs / 1000;
      setText('#vRotW', omega.toFixed(1));
      setText('#vRotPhase', String(Math.round((phaseDeg % 360 + 360) % 360)));
      setText('#vRotLead', String(Math.round(leadMs)));
      var impactPhase = phase + leadRad;
      var best = bestOf(phase, leadRad);
      var vals = [0, 1, 2, 3].map(function (k) { return facingAt(phase, k, leadRad); });
      setText('#rotF0', vals[0].toFixed(3));
      setText('#rotF90', vals[1].toFixed(3));
      setText('#rotF180', vals[2].toFixed(3));
      setText('#rotF270', vals[3].toFixed(3));
      var allBest = vals[best.idx];
      if (useHyst) {
        if (facingAt(phase, pick, leadRad) < allBest - 0.10) { pick = best.idx; }
      } else {
        pick = best.idx;
      }
      setText('#rotBest', '槽位 ' + best.idx + '（facing ' + allBest.toFixed(2) + '）');
      setText('#rotPick', '槽位 ' + pick + '（facing ' + vals[pick].toFixed(2) + '）');
      var delayDeg = 0;
      var step = 0.25 * Math.PI / 180, cur = pick, found = -1, foundH = -1;
      for (var a = 0; a < Math.PI / 2; a += step) {
        var bNo = bestOf(phase + a, leadRad).idx;
        if (found < 0 && bNo !== pick) { found = a; }
        var valCur = facingAt(phase + a, pick, leadRad);
        var bNow = bestOf(phase + a, leadRad);
        if (foundH < 0 && bNow.idx !== pick && bNow.val > valCur + 0.10) { foundH = a; }
      }
      if (found >= 0 && foundH >= 0) { delayDeg = (foundH - found) * 180 / Math.PI; }
      setText('#rotSwitch', '4 次/圈 · 迟滞延后 ' + delayDeg.toFixed(0) + '°');
      var cx = w * 0.56, cy = h * 0.52, R = Math.min(w, h) * 0.30;
      ctx.strokeStyle = hexA(p.line, 0.7); ctx.lineWidth = 1;
      ctx.beginPath(); ctx.arc(cx, cy, R, 0, Math.PI * 2); ctx.stroke();
      ctx.fillStyle = hexA(p.violet, 0.20);
      ctx.beginPath(); ctx.arc(cx, cy, 14, 0, Math.PI * 2); ctx.fill();
      label(ctx, '车体转轴', cx, cy + 26, p.muted, 10, 'center');
      ctx.fillStyle = hexA(p.cyan, 0.9);
      ctx.beginPath(); ctx.moveTo(cx - R - 96, cy); ctx.lineTo(cx - R - 60, cy - 10); ctx.lineTo(cx - R - 60, cy + 10); ctx.closePath(); ctx.fill();
      label(ctx, '相机', cx - R - 100, cy - 16, p.cyan, 10, 'center');
      function plate(k) {
        var ang = impactPhase + k * Math.PI / 2;
        var px = cx + R * Math.cos(ang), py = cy - R * Math.sin(ang);
        var tx = -Math.sin(ang), ty = -Math.cos(ang);
        var hw = 16;
        var on = (k === pick);
        ctx.strokeStyle = on ? p.orange : hexA(p.text, 0.72);
        ctx.lineWidth = on ? 7 : 3.5;
        ctx.beginPath();
        ctx.moveTo(px - tx * hw, py - ty * hw);
        ctx.lineTo(px + tx * hw, py + ty * hw);
        ctx.stroke();
        var nx = px + Math.cos(ang) * 24, ny = py - Math.sin(ang) * 24;
        drawArrow(ctx, px, py, nx, ny, hexA(p.cyan, on ? 0.95 : 0.45), on ? 1.6 : 1);
        label(ctx, 'P' + k, px + Math.cos(ang) * 36, py - Math.sin(ang) * 36, on ? p.orange : p.muted, 10, 'center');
      }
      for (var g = 0; g < 4; g++) { plate(g); }
      label(ctx, '命中时刻最优：槽位 ' + best.idx + ' · facing ' + allBest.toFixed(2), 12, 18, p.orange, 12);
      label(ctx, 'ω=' + omega.toFixed(1) + ' rad/s · 提前量 ' + Math.round(leadMs) + ' ms = ' + (leadMs * omega / 1000 * 180 / Math.PI).toFixed(0) + '°', 12, 36, p.muted, 11);
      label(ctx, '换板周期 ' + (Math.PI / 2 / omega).toFixed(3) + ' s · 图中为命中时刻板位（当前相位 + ' + (leadRad * 180 / Math.PI).toFixed(0) + '°）', 12, h - 12, p.faint, 10);
    });
    onInput(['rotW', 'rotPhase', 'rotLead'], function () { item.draw(); });
    var hyst = $('#rotHyst'); if (hyst) { hyst.addEventListener('change', function () { item.draw(); }); }
  }

  /* ---------------- LAB 5：滤波 ---------------- */
  function initFilter() {
    var cv = $('#cvFilter'); if (!cv) { return; }
    var N = 120, dt = 0.1, seed = 7;
    var traj = 'sine';
    function rng(seedVal) {
      var s = seedVal >>> 0;
      return function () {
        s += 0x6D2B79F5;
        var t = s;
        t = Math.imul(t ^ (t >>> 15), t | 1);
        t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
        return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
      };
    }
    function gauss(r) {
      var u = 0, v = 0;
      while (u === 0) { u = r(); }
      while (v === 0) { v = r(); }
      return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
    }
    function truth(i) {
      var t = i * dt;
      if (traj === 'cv') { return 0.25 + 0.6 * t; }
      return 0.5 * Math.sin(1.2 * t) + 0.05;
    }
    function truthVel(i) {
      if (traj === 'cv') { return 0.6; }
      return 0.6 * Math.cos(1.2 * i * dt);
    }
    var noise = 0.35, alpha = 0.35;
    var data = { z: [], ab: [], kf: [], rawV: [], abV: [], kfV: [], truth: [] };
    function compute() {
      var r = rng(seed), sigma = noise;
      data.truth = []; data.z = []; data.ab = []; data.kf = []; data.rawV = []; data.abV = []; data.kfV = [];
      var abX = 0, abV = 0;
      var kfX = 0, kfV = 0;
      var P = [[1, 0], [0, 1]];
      var q = 2.0;
      var prevZ = null;
      for (var i = 0; i < N; i++) {
        var x = truth(i);
        var z = x + gauss(r) * sigma;
        data.truth.push(x); data.z.push(z);
        if (i === 0) { abX = z; abV = 0; kfX = z; kfV = 0; }
        else {
          var abPred = abX + abV * dt;
          var res = z - abPred;
          abX = abPred + alpha * res;
          abV = abV + 0.02 * res / dt;
        }
        var kfPredX = kfX + kfV * dt;
        var kfPredV = kfV;
        var p00 = P[0][0] + dt * (P[0][1] + P[1][0]) + dt * dt * P[1][1];
        var p01 = P[0][1] + dt * P[1][1];
        var p10 = p01;
        var p11 = P[1][1];
        var q00 = q * Math.pow(dt, 4) / 4, q01 = q * Math.pow(dt, 3) / 2, q11 = q * dt * dt;
        p00 += q00; p01 += q01; p10 += q01; p11 += q11;
        var S = p00 + sigma * sigma;
        var K0 = p00 / S, K1 = p10 / S;
        var y = z - kfPredX;
        kfX = kfPredX + K0 * y;
        kfV = kfPredV + K1 * y;
        P = [[(1 - K0) * p00, (1 - K0) * p01], [p10 - K1 * p00, p11 - K1 * p01]];
        data.ab.push(abX); data.kf.push(kfX);
        data.abV.push(abV); data.kfV.push(kfV);
        if (prevZ !== null) { data.rawV.push((z - prevZ) / dt); } else { data.rawV.push(0); }
        prevZ = z;
      }
    }
    function rmse(errFn) {
      var s = 0, n = 0;
      for (var i = 2; i < N; i++) { var e = errFn(i); s += e * e; n++; }
      return Math.sqrt(s / Math.max(1, n));
    }
    function render() {
      var p = pal();
      var ctx = cv.getContext('2d');
      var rect = cv.getBoundingClientRect();
      var w = Math.max(240, Math.round(rect.width || 300));
      var h = Math.max(150, Math.round(cv.clientHeight || 300));
      var dpr = Math.min(window.devicePixelRatio || 1, 2);
      cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);
      var padL = 44, padR = 12, padT = 16, padB = 26;
      var pw = w - padL - padR, ph = h - padT - padB;
      var yMin = 1e9, yMax = -1e9;
      for (var i = 0; i < N; i++) { yMin = Math.min(yMin, data.truth[i], data.z[i]); yMax = Math.max(yMax, data.truth[i], data.z[i]); }
      var span = Math.max(0.15, yMax - yMin);
      yMin -= span * 0.12; yMax += span * 0.12;
      function X(i) { return padL + i / (N - 1) * pw; }
      function Y(v) { return padT + ph - (v - yMin) / (yMax - yMin) * ph; }
      ctx.strokeStyle = hexA(p.line, 0.6); ctx.lineWidth = 0.6;
      for (var g = 0; g <= 4; g++) {
        var yy = padT + ph * g / 4;
        ctx.beginPath(); ctx.moveTo(padL, yy); ctx.lineTo(padL + pw, yy); ctx.stroke();
      }
      ctx.strokeStyle = p.red; ctx.lineWidth = 1;
      data.z.forEach(function (v, i) { ctx.beginPath(); ctx.arc(X(i), Y(v), 1.5, 0, Math.PI * 2); ctx.fillStyle = hexA(p.red, 0.55); ctx.fill(); });
      function line(arr, color, width) {
        ctx.strokeStyle = color; ctx.lineWidth = width || 1.6; ctx.beginPath();
        arr.forEach(function (v, i) { if (i === 0) { ctx.moveTo(X(i), Y(v)); } else { ctx.lineTo(X(i), Y(v)); } });
        ctx.stroke();
      }
      line(data.truth, p.green, 2.2);
      line(data.ab, p.orange, 1.6);
      line(data.kf, p.cyan, 1.9);
      label(ctx, '位置 (m)', 6, padT + 8, p.muted, 10);
      label(ctx, '时间（每格 ' + (N / 4 * dt).toFixed(1) + ' s）', padL + pw, h - 8, p.faint, 10, 'right');
      setText('#fRawRmse', (rmse(function (i) { return data.z[i] - data.truth[i]; }) * 100).toFixed(1) + ' cm');
      setText('#fAbRmse', (rmse(function (i) { return data.ab[i] - data.truth[i]; }) * 100).toFixed(1) + ' cm');
      setText('#fKfRmse', (rmse(function (i) { return data.kf[i] - data.truth[i]; }) * 100).toFixed(1) + ' cm');
      setText('#fRawVel', rmse(function (i) { return data.rawV[i] - truthVel(i); }).toFixed(2) + ' m/s');
      setText('#fKfVel', rmse(function (i) { return data.kfV[i] - truthVel(i); }).toFixed(2) + ' m/s');
    }
    function refresh() {
      noise = parseFloat($('#filterNoise').value) || 0.35;
      alpha = parseFloat($('#filterAlpha').value) || 0.35;
      setText('#vFilterNoise', noise.toFixed(2));
      setText('#vFilterAlpha', alpha.toFixed(2));
      compute(); render();
    }
    $$('[data-filter-traj]').forEach(function (b) {
      b.addEventListener('click', function () {
        traj = b.getAttribute('data-filter-traj');
        $$('[data-filter-traj]').forEach(function (x) { x.classList.toggle('active', x === b); });
        refresh();
      });
    });
    onInput(['filterNoise', 'filterAlpha'], refresh);
    var rerun = $('#filterRerun');
    if (rerun) { rerun.addEventListener('click', function () { seed = (seed * 73 + 19) % 9973; refresh(); }); }
    var reset = $('#filterReset');
    if (reset) {
      reset.addEventListener('click', function () {
        $('#filterNoise').value = 0.35; $('#filterAlpha').value = 0.35;
        traj = 'sine';
        $$('[data-filter-traj]').forEach(function (x) { x.classList.toggle('active', x.getAttribute('data-filter-traj') === 'sine'); });
        refresh();
      });
    }
    window.addEventListener('resize', U.debounce(function () { render(); }, 150));
    refresh();
  }

  /* ---------------- LAB 6：检测阈值 ---------------- */
  function initDet() {
    var cv = $('#cvDet'); if (!cv) { return; }
    var item = RMA.makeCanvas(cv, function (ctx, w, h) {
      var p = pal();
      var thr = parseFloat($('#detThr').value) || 70;
      var ratioGate = parseFloat($('#detRatio').value) || 3.0;
      setText('#vDetThr', String(Math.round(thr)));
      setText('#vDetRatio', ratioGate.toFixed(2));
      var baseH = 22;
      var grow = Math.max(0, (70 - thr)) * 0.4;
      var bars = [
        { x: 120, plate: 0 }, { x: 172, plate: 0 },
        { x: 250, plate: 1 }, { x: 302, plate: 1 }
      ].map(function (b) {
        return { x: b.x, plate: b.plate, w: 6, hgt: baseH + grow, intensity: 150 };
      });
      var detected = bars.filter(function (b) { return b.intensity >= thr; });
      function ratio(a, b) { return Math.abs(b.x - a.x) / ((a.hgt + b.hgt) / 2); }
      var valid = [], falseOnes = [], blocked = [];
      for (var i = 0; i < detected.length; i++) {
        for (var j = i + 1; j < detected.length; j++) {
          var A = detected[i], B = detected[j];
          var r = ratio(A, B);
          if (r < 1.2 || r > 4.5) { continue; }
          if (A.plate === B.plate) { valid.push({ a: A, b: B, r: r }); }
          else if (r > ratioGate) { blocked.push({ a: A, b: B, r: r }); }
          else { falseOnes.push({ a: A, b: B, r: r }); }
        }
      }
      var avgLen = detected.reduce(function (s, b) { return s + b.hgt; }, 0) / Math.max(1, detected.length);
      var gateActive = avgLen >= 14;
      setText('#detBars', String(detected.length));
      setText('#detPairs', String(valid.length));
      setText('#detFalse', String(falseOnes.length));
      setText('#detGate', gateActive ? '生效（均长 ≥14 px）' : '不生效（灯条太短）');
      var maxFalse = blocked.concat(falseOnes).reduce(function (m, pr) { return Math.max(m, pr.r); }, 0);
      setText('#detMaxRatio', maxFalse ? maxFalse.toFixed(2) : '—');
      var hint = $('#detHint');
      if (hint) {
        hint.textContent = falseOnes.length ? '出现伪配对：调高比例门限或提高阈值' : (blocked.length ? '伪配对已被比例门限挡住' : '干净：无跨板配对');
        hint.className = falseOnes.length ? 'rd' : 'gr';
      }
      var padX = 34, padY = 46;
      var scale = Math.min(1.9, (w - padX * 2) / 420);
      var oy = h * 0.64;
      ctx.fillStyle = hexA(p.bg2 || '#0A1A30', 0.6);
      ctx.fillRect(padX, padY, w - padX * 2, h - padY - 26);
      ctx.strokeStyle = hexA(p.line, 0.7); ctx.strokeRect(padX, padY, w - padX * 2, h - padY - 26);
      function sx(x) { return padX + x * scale; }
      ctx.fillStyle = hexA(p.muted, 0.20);
      ctx.fillRect(sx(196), oy - 34 * scale, 32 * scale, 30 * scale);
      label(ctx, '辉光', sx(212), oy - 42 * scale, p.faint, 9, 'center');
      ctx.fillStyle = hexA(p.orange, 0.85);
      ctx.fillRect(sx(74), oy - 38 * scale, 30 * scale, 36 * scale);
      ctx.fillRect(sx(308), oy - 38 * scale, 30 * scale, 36 * scale);
      label(ctx, '装甲板 1', sx(124), oy + 30, p.muted, 10, 'center');
      label(ctx, '装甲板 2', sx(276), oy + 30, p.muted, 10, 'center');
      bars.forEach(function (b) {
        ctx.fillStyle = hexA(p.cyan, 0.9);
        ctx.fillRect(sx(b.x) - 3 * scale, oy - b.hgt * scale, b.w * scale, b.hgt * scale);
      });
      detected.forEach(function (b) {
        ctx.strokeStyle = p.cyan; ctx.lineWidth = 1; ctx.setLineDash([2, 2]);
        ctx.strokeRect(sx(b.x) - 3 * scale - 3, oy - b.hgt * scale - 3, b.w * scale + 6, b.hgt * scale + 6);
        ctx.setLineDash([]);
      });
      function pairLine(pr, color, dash) {
        ctx.strokeStyle = color; ctx.lineWidth = 1.4;
        if (dash) { ctx.setLineDash([4, 3]); }
        ctx.beginPath();
        ctx.moveTo(sx(pr.a.x), oy - pr.a.hgt * scale / 2);
        ctx.lineTo(sx(pr.b.x), oy - pr.b.hgt * scale / 2);
        ctx.stroke();
        ctx.setLineDash([]);
        label(ctx, 'bar_h=' + pr.r.toFixed(2), (sx(pr.a.x) + sx(pr.b.x)) / 2, oy - pr.a.hgt * scale / 2 - 10, color, 9, 'center');
      }
      valid.forEach(function (pr) { pairLine(pr, p.green); });
      blocked.forEach(function (pr) { pairLine(pr, p.orange, true); });
      falseOnes.forEach(function (pr) { pairLine(pr, p.red); });
      label(ctx, '阈值 ' + Math.round(thr) + ' · 灯条均长 ' + avgLen.toFixed(1) + ' px · 检出 ' + detected.length + ' 条 · 伪配对 ' + falseOnes.length, padX, padY - 12, p.text, 11);
      label(ctx, '绿色=同板有效配对  红色=跨板伪配对（门限内）  橙色虚线=被比例门限拒绝', padX, h - 10, p.muted, 9.5);
    });
    onInput(['detThr', 'detRatio'], function () { item.draw(); });
  }

  RMA.inits.push(['LAB1 投影', initProj]);
  RMA.inits.push(['LAB2 弹道', initBall]);
  RMA.inits.push(['LAB3 提前量', initLead]);
  RMA.inits.push(['LAB4 旋转选板', initRot]);
  RMA.inits.push(['LAB5 滤波', initFilter]);
  RMA.inits.push(['LAB6 检测阈值', initDet]);
})();
