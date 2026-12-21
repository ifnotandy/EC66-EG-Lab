/* EC66 操作台前端：轮询 /api/state；按钮 POST /api/action，另有 /api/step /api/speed /api/gripper。
   模拟后端用 canvas 绘制合成俯视/腕部画面；真机后端切换为 /api/cam/*.jpg 快照。 */
(() => {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const state = { cur: null, step: 40, polling: false, camMode: null, lastCamTick: 0 };

  // ---------------- 网络 ----------------
  async function post(path, body) {
    const r = await fetch(path, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body),
    });
    return r.json();
  }

  async function refresh() {
    if (state.polling) return;
    state.polling = true;
    try {
      const r = await fetch('/api/state', { cache: 'no-store' });
      const s = await r.json();
      state.cur = s;
      render(s);
    } catch (e) {
      $('badge-conn').textContent = '服务未连接';
      $('badge-conn').className = 'badge bad';
      $('status-line').textContent = '无法连接本地服务，请确认 server.py 仍在运行';
      $('status-line').className = 'statusline fail';
    } finally {
      state.polling = false;
    }
  }

  async function sendAction(btn) {
    btn.classList.add('pressed');
    setTimeout(() => btn.classList.remove('pressed'), 150);
    try {
      const res = await post('/api/action', { action: btn.dataset.action });
      if (res.state) { state.cur = res.state; render(res.state); }
    } catch (e) {
      $('status-line').textContent = '发送失败：无法连接服务';
      $('status-line').className = 'statusline fail';
    }
  }

  async function chooseStep(mm) {
    try {
      const res = await post('/api/step', { step_mm: mm });
      if (res.state) { state.cur = res.state; render(res.state); }
    } catch (e) { /* 轮询会恢复显示 */ }
  }

  async function chooseSpeed(v) {
    try {
      const res = await post('/api/speed', { speed_mm_s: v });
      if (res.state) { state.cur = res.state; render(res.state); }
    } catch (e) { /* 轮询会恢复显示 */ }
  }

  const gripRange = $('grip-range');
  function onGripInput() {
    $('grip-range-val').textContent = gripRange.value + '%';
  }
  async function onGripChange() {
    const pct = Number(gripRange.value);
    $('grip-range-val').textContent = pct + '%';
    try {
      const res = await post('/api/gripper', { percent: pct });
      if (res.state) { state.cur = res.state; render(res.state); }
    } catch (e) { /* 轮询会恢复显示 */ }
    gripRange.blur();
  }
  gripRange.addEventListener('input', onGripInput);
  gripRange.addEventListener('change', onGripChange);

  // ---------------- 渲染 ----------------
  function fmt(v, digits = 0) {
    if (v === null || v === undefined || !isFinite(v)) return '—';
    return Number(v).toFixed(digits);
  }
  function setText(id, text) {
    const el = $(id);
    if (el && el.textContent !== text) el.textContent = text;
  }
  function setClass(el, cls) {
    if (el && el.className !== cls) el.className = cls;
  }

  function render(s) {
    // 顶栏
    setText('badge-backend', s.backend_label || s.backend || '—');
    const conn = $('badge-conn');
    if (s.connected) { setText('badge-conn', '已连接'); setClass(conn, 'badge ok'); }
    else { setText('badge-conn', '未连接'); setClass(conn, 'badge bad'); }
    setText('badge-robot', s.robot_state_text || '—');
    const warn = $('badge-warning');
    if (s.warning) {
      warn.textContent = s.warning;
      warn.title = s.warning;
      warn.className = 'badge warn';
    } else { warn.className = 'badge warn hidden'; }

    // 步长与速度
    state.step = s.step_mm;
    document.querySelectorAll('.step-btn[data-step]').forEach((b) => {
      b.classList.toggle('active', Number(b.dataset.step) === s.step_mm);
    });
    document.querySelectorAll('.ctl .mm').forEach((el) => { el.textContent = s.step_mm + ' mm'; });
    document.querySelectorAll('.speed-btn[data-speed]').forEach((b) => {
      b.classList.toggle('active', Math.abs(Number(b.dataset.speed) - Number(s.speed_mm_s)) < 0.5);
    });

    // 大读数
    const tcp = s.tcp_mm || [];
    setText('val-x', tcp.length ? fmt(tcp[0]) : '—');
    setText('val-y', tcp.length ? fmt(tcp[1]) : '—');
    setText('val-z', tcp.length ? fmt(tcp[2]) : '—');
    setText('val-yaw', (s.yaw_deg === null || s.yaw_deg === undefined) ? '—' : fmt(s.yaw_deg, 0));
    const g = s.gripper || {};
    setText('val-grip', (g.percent === null || g.percent === undefined) ? '—' : fmt(g.percent));

    // 关节角
    const j = s.joints_deg || [];
    for (let i = 0; i < 6; i++) {
      setText('val-j' + (i + 1), j.length > i ? fmt(j[i], 1) : '—');
    }

    // 状态胶囊
    setText('val-mode', s.robot_mode_text || '—');
    const servo = s.servo_on;
    const servoEl = $('val-servo');
    if (servo === true) { setText('val-servo', '开'); setClass(servoEl, 'ok'); }
    else if (servo === false) { setText('val-servo', '关'); setClass(servoEl, ''); }
    else { setText('val-servo', '—'); setClass(servoEl, ''); }
    const obj = $('val-obj');
    if (s.held === null || s.held === undefined) { setText('val-obj', '未知'); setClass(obj, ''); }
    else if (s.held) { setText('val-obj', '已夹住'); setClass(obj, 'good'); }
    else { setText('val-obj', '在桌上'); setClass(obj, ''); }
    setText('val-phase', s.phase || '—');

    // 状态消息
    const line = $('status-line');
    const msg = s.message || '';
    if (line.textContent !== msg) line.textContent = msg;
    line.title = msg;
    let cls = 'statusline';
    if (s.busy) cls += ' busy';
    else if (/未完成|拒绝|失败|未连接|不一致|限位|中止|不可用|超时|未就绪/.test(msg)) cls += ' fail';
    setClass(line, cls);

    // 夹爪滑条跟随（用户正在拖动时不覆盖）
    if (document.activeElement !== gripRange && typeof g.percent === 'number') {
      const v = String(Math.max(0, Math.min(100, Math.round(g.percent / 5) * 5)));
      if (gripRange.value !== v) gripRange.value = v;
      setText('grip-range-val', v + '%');
    }

    // 相机
    const cams = (s.capabilities && s.capabilities.cameras) || 'synthetic';
    setCameraMode(cams, s);
    if (cams === 'synthetic') {
      const ctxH = prep($('cam-high'));
      if (ctxH) drawHigh(ctxH, s);
      const ctxW = prep($('cam-wrist'));
      if (ctxW) drawWrist(ctxW, s);
    }
  }

  function setCameraMode(mode, s) {
    if (mode !== state.camMode) {
      state.camMode = mode;
      const synth = mode === 'synthetic';
      ['high', 'wrist'].forEach((role) => {
        $('cam-' + role).classList.toggle('hidden', !synth);
        $('cam-' + role + '-img').classList.toggle('hidden', synth);
        $('cam-' + role + '-off').classList.add('hidden');
        $('cam-' + role + '-tag').textContent = synth ? '合成示意' : '实拍快照';
      });
    }
    if (mode === 'snapshot') {
      ['high', 'wrist'].forEach((role) => {
        const ok = s.cams_ok ? s.cams_ok[role] : false;
        const off = $('cam-' + role + '-off');
        if (!ok) {
          const err = (s.cams_error && s.cams_error[role]) || '相机不可用（或尚未出图）';
          if (off.textContent !== err) off.textContent = err;
          off.classList.remove('hidden');
        }
      });
    }
  }

  function tickCameras() {
    if (state.camMode !== 'snapshot') return;
    const now = Date.now();
    if (now - state.lastCamTick < 420) return;
    state.lastCamTick = now;
    const ok = (state.cur && state.cur.cams_ok) || {};
    ['high', 'wrist'].forEach((role) => {
      if (!ok[role]) return;                 // 状态说相机不可用时不反复请求
      const img = $('cam-' + role + '-img');
      img.src = '/api/cam/' + role + '.jpg?t=' + now;
    });
  }
  ['high', 'wrist'].forEach((role) => {
    const img = $('cam-' + role + '-img');
    img.addEventListener('load', () => { $('cam-' + role + '-off').classList.add('hidden'); });
    img.addEventListener('error', () => {
      const off = $('cam-' + role + '-off');
      if (off.classList.contains('hidden') || !off.textContent) off.textContent = '相机暂无画面';
      off.classList.remove('hidden');
    });
  });

  // ---------------- Canvas 基础 ----------------
  function prep(cv) {
    const r = cv.getBoundingClientRect();
    if (r.width < 20 || r.height < 20) return null;
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const w = Math.round(r.width * dpr), h = Math.round(r.height * dpr);
    if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
    const ctx = cv.getContext('2d');
    ctx.setTransform(w / 640, 0, 0, h / 480, 0, 0);
    ctx.clearRect(0, 0, 640, 480);
    return ctx;
  }

  function rr(ctx, x, y, w, h, r) {
    const rad = Math.min(r, w / 2, h / 2);
    ctx.beginPath();
    ctx.moveTo(x + rad, y);
    ctx.lineTo(x + w - rad, y);
    ctx.quadraticCurveTo(x + w, y, x + w, y + rad);
    ctx.lineTo(x + w, y + h - rad);
    ctx.quadraticCurveTo(x + w, y + h, x + w - rad, y + h);
    ctx.lineTo(x + rad, y + h);
    ctx.quadraticCurveTo(x, y + h, x, y + h - rad);
    ctx.lineTo(x, y + rad);
    ctx.quadraticCurveTo(x, y, x + rad, y);
    ctx.closePath();
  }

  function text(ctx, str, x, y, color, size, align) {
    ctx.fillStyle = color;
    ctx.font = `400 ${size}px "Cascadia Mono", Consolas, "Microsoft YaHei", monospace`;
    ctx.textAlign = align || 'left';
    ctx.textBaseline = 'alphabetic';
    ctx.fillText(str, x, y);
  }

  // ---------------- 俯视合成画面 ----------------
  function drawHigh(ctx, s) {
    const bg = ctx.createLinearGradient(0, 0, 0, 480);
    bg.addColorStop(0, '#0b1119'); bg.addColorStop(1, '#070a0e');
    ctx.fillStyle = bg; ctx.fillRect(0, 0, 640, 480);

    // 世界 -> 画面：上 = +X（前），右 = +Y（左）
    const PX = (x, y) => [320 + y * 0.70, 424 - (x - 40) * 0.605];

    const tx = 320 - 360 * 0.70, ty = 424 - (660 - 40) * 0.605, tw = 720 * 0.70, th = 580 * 0.605;
    rr(ctx, tx, ty, tw, th, 14);
    ctx.fillStyle = '#0f1720'; ctx.fill();
    ctx.strokeStyle = '#1f2f3f'; ctx.lineWidth = 1.5; ctx.stroke();

    ctx.lineWidth = 1.2;
    for (let x = 100; x <= 600; x += 100) {
      const [, py] = PX(x, 0);
      ctx.strokeStyle = '#1b2937';
      ctx.beginPath(); ctx.moveTo(tx, py); ctx.lineTo(tx + tw, py); ctx.stroke();
      text(ctx, 'X' + x, tx + 8, py - 5, '#6b8096', 14);
    }
    for (let y = -300; y <= 300; y += 100) {
      const [px] = PX(0, y);
      ctx.strokeStyle = '#1b2937';
      ctx.beginPath(); ctx.moveTo(px, ty); ctx.lineTo(px, ty + th); ctx.stroke();
      text(ctx, 'Y' + (y > 0 ? '+' : '') + y, px, ty + th + 16, '#6b8096', 13, 'center');
    }

    const [bx, by] = PX(0, 0);
    ctx.beginPath(); ctx.arc(bx, by, 14, 0, Math.PI * 2);
    ctx.fillStyle = '#17222e'; ctx.fill();
    ctx.strokeStyle = '#3cc6ff'; ctx.lineWidth = 2; ctx.stroke();
    text(ctx, '基座', bx, by + 29, '#93a6ba', 13, 'center');

    const tcp = s.tcp_mm;
    if (!tcp) return;
    const [gx, gy] = PX(tcp[0], tcp[1]);
    const held = !!s.held;

    ctx.strokeStyle = 'rgba(60,198,255,0.16)'; ctx.lineWidth = 4;
    ctx.beginPath(); ctx.moveTo(bx, by); ctx.lineTo(gx, gy); ctx.stroke();

    const cube = s.object_mm;
    if (cube) {
      const [cx, cy] = PX(cube[0], cube[1]);
      const sz = 21;
      ctx.fillStyle = 'rgba(0,0,0,0.45)';
      rr(ctx, cx - sz / 2 + 2, cy - sz / 2 + 3, sz, sz, 3); ctx.fill();
      const cg = ctx.createLinearGradient(cx - sz / 2, cy - sz / 2, cx + sz / 2, cy + sz / 2);
      cg.addColorStop(0, '#ffc44d'); cg.addColorStop(1, '#e8930f');
      rr(ctx, cx - sz / 2, cy - sz / 2, sz, sz, 3);
      ctx.fillStyle = cg; ctx.fill();
      ctx.strokeStyle = held ? '#3ddc97' : '#ffe0a3'; ctx.lineWidth = held ? 2.4 : 1.4; ctx.stroke();
    }

    // 夹爪：两根手指（开度为间距），绕中心按偏航角旋转
    const frac = (s.gripper && s.gripper.percent !== null && s.gripper.percent !== undefined)
      ? Math.max(0, Math.min(1, s.gripper.percent / 100)) : 1;
    const gap = 8 + frac * 48;
    const col = held ? '#3ddc97' : '#3cc6ff';
    const fw = 22, fh = 9;
    const yawRad = (Number(s.yaw_deg) || 0) * Math.PI / 180;
    ctx.save();
    ctx.translate(gx, gy);
    ctx.rotate(yawRad);
    ctx.fillStyle = col;
    rr(ctx, -gap / 2 - fw, -fh / 2, fw, fh, 3); ctx.fill();
    rr(ctx, gap / 2, -fh / 2, fw, fh, 3); ctx.fill();
    ctx.restore();
    ctx.beginPath(); ctx.arc(gx, gy, 8, 0, Math.PI * 2);
    ctx.strokeStyle = held ? 'rgba(61,220,151,0.55)' : 'rgba(60,198,255,0.5)';
    ctx.lineWidth = 1.2; ctx.setLineDash([3, 3]); ctx.stroke(); ctx.setLineDash([]);
    ctx.beginPath(); ctx.arc(gx, gy, 3.2, 0, Math.PI * 2);
    ctx.fillStyle = '#ffffff'; ctx.fill();

    // 方位标
    ctx.strokeStyle = '#5d7b96'; ctx.fillStyle = '#5d7b96'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(608, 132); ctx.lineTo(608, 104); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(608, 104); ctx.lineTo(604, 110); ctx.lineTo(612, 110); ctx.closePath(); ctx.fill();
    text(ctx, '+X 前', 606, 99, '#93a6ba', 12, 'center');
    ctx.beginPath(); ctx.moveTo(608, 132); ctx.lineTo(626, 132); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(626, 132); ctx.lineTo(620, 128); ctx.lineTo(620, 136); ctx.closePath(); ctx.fill();
    text(ctx, '+Y', 622, 152, '#93a6ba', 12, 'center');
    ctx.beginPath(); ctx.arc(608, 132, 2.5, 0, Math.PI * 2); ctx.fill();
  }

  // ---------------- 腕部合成画面 ----------------
  function drawWrist(ctx, s) {
    const rg = ctx.createRadialGradient(320, 240, 30, 320, 240, 360);
    rg.addColorStop(0, '#0f1821'); rg.addColorStop(1, '#06090d');
    ctx.fillStyle = rg; ctx.fillRect(0, 0, 640, 480);

    ctx.strokeStyle = '#131d28'; ctx.lineWidth = 1;
    for (let i = -6; i <= 6; i++) {
      const d = i * 55 + 0.5;
      ctx.beginPath(); ctx.moveTo(320 + d, 0); ctx.lineTo(320 + d, 480); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(0, 240 + d); ctx.lineTo(640, 240 + d); ctx.stroke();
    }

    const tcp = s.tcp_mm;
    const cube = s.object_mm;
    const held = !!s.held;
    const SCALE = 2.2;

    let relX = 0, relY = 0, clearance = null;
    if (tcp && cube) {
      relX = (cube[1] - tcp[1]) * SCALE;              // 画面右 = +Y
      relY = -(cube[0] - tcp[0]) * SCALE;             // 画面上 = +X
      clearance = tcp[2] - (cube[2] + 15);
      if (held) { relX = 0; relY = 0; }
    }

    if (cube) {
      const sz = 30 * SCALE;
      const px = 320 + relX, py = 240 + relY;
      if (Math.abs(relX) < 290 && Math.abs(relY) < 200) {
        ctx.fillStyle = 'rgba(0,0,0,0.5)';
        rr(ctx, px - sz / 2 + 4, py - sz / 2 + 5, sz, sz, 6); ctx.fill();
        const cg = ctx.createLinearGradient(px - sz / 2, py - sz / 2, px + sz / 2, py + sz / 2);
        cg.addColorStop(0, '#ffc44d'); cg.addColorStop(1, '#e8930f');
        rr(ctx, px - sz / 2, py - sz / 2, sz, sz, 6);
        ctx.fillStyle = cg; ctx.fill();
        ctx.strokeStyle = held ? '#3ddc97' : '#ffe0a3';
        ctx.lineWidth = held ? 3 : 1.6; ctx.stroke();
        ctx.strokeStyle = 'rgba(255,255,255,0.18)'; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(px - sz / 2 + 8, py - sz / 2 + 9); ctx.lineTo(px + sz / 2 - 14, py - sz / 2 + 9); ctx.stroke();
      } else {
        const ang = Math.atan2(relY, relX);
        const ax = 320 + Math.cos(ang) * 270, ay = 240 + Math.sin(ang) * 185;
        ctx.save(); ctx.translate(ax, ay); ctx.rotate(ang);
        ctx.fillStyle = '#ffb224';
        ctx.beginPath(); ctx.moveTo(16, 0); ctx.lineTo(-8, -9); ctx.lineTo(-8, 9); ctx.closePath(); ctx.fill();
        ctx.restore();
      }
    }

    const frac = (s.gripper && s.gripper.percent !== null && s.gripper.percent !== undefined)
      ? Math.max(0, Math.min(1, s.gripper.percent / 100)) : 1;
    const gap = held ? 66 : 24 + frac * 150;
    const col = held ? '#3ddc97' : '#3cc6ff';
    const fw = 28, fh = 196, fy = 240 - fh / 2;
    const fg = ctx.createLinearGradient(0, fy, 0, fy + fh);
    fg.addColorStop(0, '#22354a'); fg.addColorStop(0.5, '#1a2a3b'); fg.addColorStop(1, '#12202e');
    ctx.fillStyle = fg;
    ctx.strokeStyle = col; ctx.lineWidth = 2.2;
    rr(ctx, 320 - gap / 2 - fw, fy, fw, fh, 9); ctx.fill(); ctx.stroke();
    rr(ctx, 320 + gap / 2, fy, fw, fh, 9); ctx.fill(); ctx.stroke();

    ctx.strokeStyle = 'rgba(60,198,255,0.28)'; ctx.lineWidth = 1; ctx.setLineDash([5, 5]);
    ctx.beginPath(); ctx.moveTo(320, 0); ctx.lineTo(320, 480); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0, 240); ctx.lineTo(640, 240); ctx.stroke();
    ctx.setLineDash([]);
    ctx.beginPath(); ctx.arc(320, 240, 4, 0, Math.PI * 2);
    ctx.fillStyle = '#e9f0f7'; ctx.fill();

    if (cube && tcp) {
      const msg = held
        ? '方块：已夹住'
        : `方块相对夹爪  前 ${fmt(cube[0] - tcp[0])} mm · 左 ${fmt(cube[1] - tcp[1])} mm · 距顶面 ${fmt(clearance)} mm`;
      ctx.fillStyle = 'rgba(6,9,13,0.78)';
      rr(ctx, 12, 428, 616, 36, 9); ctx.fill();
      text(ctx, msg, 26, 452, '#d3deea', 16);
    }
  }

  // ---------------- 绑定与启动 ----------------
  document.querySelectorAll('[data-action]').forEach((btn) => {
    btn.addEventListener('click', () => sendAction(btn));
  });
  document.querySelectorAll('.step-btn[data-step]').forEach((btn) => {
    btn.addEventListener('click', () => chooseStep(Number(btn.dataset.step)));
  });
  document.querySelectorAll('.speed-btn[data-speed]').forEach((btn) => {
    btn.addEventListener('click', () => chooseSpeed(Number(btn.dataset.speed)));
  });
  refresh();
  setInterval(refresh, 200);
  setInterval(tickCameras, 100);
})();
