'use strict';

const HEADER_BYTES = 44, VISION_BYTES = 128;
const PAGE_RECORD_FPS = 15;
const LINE = {
  rawLeft: 1, rawRight: 2, rawFarLeft: 3, rawFarRight: 4,
  birdLeft: 5, birdRight: 6, birdFarLeft: 7, birdFarRight: 8,
  workLeft: 9, workRight: 10, center: 11, seedLeft: 12, seedRight: 13
};
const LINE_COLOR = { left: '#54ff8c', right: '#ff535d', center: '#51eaff', far: '#b5bdf6' };
const el = id => document.getElementById(id);
const feed = el('feed'), stage = feed.parentElement, canvas = el('recordCanvas');
const birdFeed = el('birdFeed');
const view = feed.getContext('2d', { alpha: false });
const birdView = birdFeed.getContext('2d', { alpha: false });
const views = [
  { canvas: feed, context: view, bird: false, cssWidth: 0 },
  { canvas: birdFeed, context: birdView, bird: true, cssWidth: 0 }
];
const recordView = canvas.getContext('2d');
const rawCanvas = document.createElement('canvas');
const rawView = rawCanvas.getContext('2d', { alpha: false });
const recordMime = recordView && window.MediaRecorder && canvas.captureStream &&
  ['video/webm;codecs=vp8', 'video/webm'].find(type => MediaRecorder.isTypeSupported(type));
let rawPixels = null;
let current = null, pending = null, controller = null, retry = 0;
let drawing = false, generation = 0, lastFrameAt = 0, live = false;
let received = 0, drawn = 0, rateStart = performance.now();
let recording = null, downloadUrl = '';
let requestedMode = null, modeChange = 0, changingMode = false, modeFailed = false;

const number = (value, digits = 1) => Number(value).toFixed(digits);
const ringNames = ['普通', '左环 · 入口', '右环 · 入口', '左环 · 入环', '右环 · 入环',
  '左环 · 环内', '右环 · 环内', '左环 · 出环', '右环 · 出环', '左环 · 结束', '右环 · 结束'];
const crossNames = ['普通', '左半十字', '右半十字'];

function decodeHeader(bytes) {
  const data = new DataView(bytes.buffer);
  const format = data.getUint8(5);
  if (data.getUint32(0) !== 0x54435646 || data.getUint8(4) !== 1 ||
      (format !== 0 && format !== 1) || data.getUint16(6, true) !== HEADER_BYTES) {
    throw new Error('未知图传协议');
  }
  const width = data.getUint16(12, true), height = data.getUint16(14, true);
  const pixels = width * height;
  const imageSize = data.getUint32(16, true), visionSize = data.getUint32(20, true);
  if (pixels === 0 || pixels > 2 * 1024 * 1024 || imageSize !== (format === 1 ? pixels : 0) ||
      visionSize < VISION_BYTES || visionSize > 64 * 1024) {
    throw new Error('图传数据长度无效');
  }
  const fps = data.getUint32(28, true), spi = data.getUint32(36, true);
  return { id: data.getUint32(8, true), width, height, imageSize, visionSize,
    mode: format === 1 ? 'gray' : 'lines',
    txFps: fps === 0xffffffff ? null : fps / 1000,
    visionUs: data.getUint32(24, true), packUs: data.getUint32(32, true),
    spiUs: spi === 0xffffffff ? null : spi };
}

function projectToRaw(matrix, x, y) {
  if (!matrix) return null;
  const den = matrix[6] * x + matrix[7] * y + matrix[8];
  if (!Number.isFinite(den) || Math.abs(den) < .0001) return null;
  const point = [(matrix[0] * x + matrix[1] * y + matrix[2]) / den,
    (matrix[3] * x + matrix[4] * y + matrix[5]) / den];
  return point.every(Number.isFinite) ? point : null;
}

function decodeFrame(frame) {
  const { header, payload } = frame;
  const data = new DataView(payload.buffer, header.imageSize, header.visionSize);
  const height = data.getUint16(0, true), flags = data.getUint16(4, true);
  if (height < 1 || height > header.height) throw new Error('有效图像高度无效');
  const matrix = flags & 8 ? Array.from({ length: 9 }, (_, i) => data.getFloat32(44 + 4 * i, true)) : null;
  const location = (x, y) => ({ x, y, raw: projectToRaw(matrix, x, y) });
  function corner(offset, straight) {
    const id = data.getInt16(offset, true), angle = data.getInt16(offset + 2, true);
    if (id < 0) return { straight };
    return { id, straight, deg: angle === -32768 ? null : angle / 100,
      ...location(data.getFloat32(offset + 4, true), data.getFloat32(offset + 8, true)) };
  }
  // Bits 5–14 contain the scan start row when bit 15 is set.
  const packedScanY = flags & 0x8000 ? (flags >> 5) & 0x3ff : null;
  if (packedScanY !== null && packedScanY >= height) throw new Error('起扫行无效');
  const white = [data.getInt16(12, true), data.getInt16(14, true), data.getInt16(16, true)];
  const scanStartY = packedScanY ?? (white[0] >= 0 ? white[1] + white[2] : null);
  const aimId = data.getInt16(18, true);
  const vision = { height, matrix, pixelsPerMeter: data.getUint16(2, true),
    circle: data.getUint8(6), track: data.getUint8(7), peak: data.getUint8(8), cross: data.getUint8(9),
    crossPatch: !!(flags & 4), left: corner(80, !!(flags & 1)), right: corner(92, !!(flags & 2)),
    farLeft: corner(104), farRight: corner(116),
    white, scanStartY,
    aimId, error: data.getFloat32(20, true), aimDistance: data.getFloat32(24, true),
    car: flags & 16 ? location(data.getFloat32(28, true), data.getFloat32(32, true)) : null,
    aim: aimId >= 0 ? location(data.getFloat32(36, true), data.getFloat32(40, true)) : null };

  const lines = new Map();
  let offset = VISION_BYTES;
  const groups = data.getUint16(10, true);
  for (let group = 0; group < groups; ++group) {
    if (offset + 4 > data.byteLength) throw new Error('边线数据长度无效');
    const id = data.getUint8(offset), format = data.getUint8(offset + 1);
    const count = data.getUint16(offset + 2, true);
    offset += 4;
    if (format !== 1 || lines.has(id) || offset + 4 * count > data.byteLength) {
      throw new Error('边线数据无效');
    }
    const points = [];
    for (let i = 0; i < count; ++i, offset += 4) {
      const x = data.getInt16(offset, true), y = data.getInt16(offset + 2, true);
      points.push(x === -32768 || y === -32768 ? null : [x / 16, y / 16]);
    }
    lines.set(id, points);
  }
  if (offset !== data.byteLength) throw new Error('边线数据长度不符');
  return { header, vision, lines };
}

function showVision(frame, state = '') {
  const m = frame?.vision, header = frame?.header;
  const coords = point => point ? '(' + point.map(value => number(value)).join(', ') + ')' : '--';
  const bird = point => point ? coords([point.x, point.y]) : '--';
  const ms = value => value == null ? '--' : number(value / 1000, 2) + ' ms';
  el('visionState').textContent = header ? '画面帧 #' + header.id : state;
  el('imageSize').textContent = m ? '有效图像 ' + header.width + ' × ' + m.height : '有效图像 --';
  const seedY = id => frame?.lines.get(id)?.[0]?.[1] ?? '--';
  el('scanSummary').textContent = m?.scanStartY != null ?
    `起扫 Y=${m.scanStartY} · 左 ${seedY(LINE.seedLeft)} · 右 ${seedY(LINE.seedRight)}` : '起扫 Y=--';
  el('cropRows').textContent = m ? '底部裁剪 ' + (header.height - m.height) + ' 行' : '底部裁剪 --';
  el('sourceText').textContent = header ? (header.mode === 'gray' ? 'Gray8' : '仅线条') +
    ' / ' + header.width + ' × ' + header.height : '等待图传帧';
  el('calibration').textContent = m?.matrix ? '来自当前帧 · ' + m.pixelsPerMeter + ' px/m' : '--';
  el('birdScale').textContent = m?.matrix && m.pixelsPerMeter ? m.pixelsPerMeter / 100 + ' px / cm' : '--';
  el('txFps').textContent = header?.txFps == null ? '--' : number(header.txFps) + ' fps';
  el('visionMs').textContent = ms(header?.visionUs);
  el('packMs').textContent = ms(header?.packUs);
  el('spiMs').textContent = ms(header?.spiUs);
  el('frameBytes').textContent = header ? number((HEADER_BYTES + header.imageSize + header.visionSize) / 1024) + ' KiB' : '--';
  for (const side of ['left', 'right']) {
    const c = m?.[side], found = c?.id !== undefined;
    el(side + 'Straight').textContent = c ? (c.straight ? '是' : '否') : '--';
    el(side + 'Found').textContent = c ? (found ? '已检测' : '未检测') : '--';
    el(side + 'Found').classList.toggle('hit', found);
    el(side + 'Id').textContent = found ? c.id : '--';
    el(side + 'Bird').textContent = found ? bird(c) : '--';
    el(side + 'Raw').textContent = found ? coords(c.raw) : '--';
    el(side + 'Deg').textContent = found && c.deg !== null ? number(c.deg) + '°' : '--';
  }
  el('ringState').textContent = ringNames[m?.circle] ?? '--';
  el('ringTrack').textContent = ['自动', '左线', '右线'][m?.track] ?? '--';
  el('ringPeak').textContent = ['全局最长', '第一有效峰', '第二有效峰'][m?.peak] ?? '--';
  el('ringFar').textContent = frame ? (frame.lines.get(LINE.birdFarLeft)?.length ?? 0) +
    ' · ' + (frame.lines.get(LINE.birdFarRight)?.length ?? 0) : '--';
  el('crossState').textContent = crossNames[m?.cross] ?? '--';
  el('crossPatch').textContent = m ? (m.crossPatch ? '已激活' : '未激活') : '--';
  el('aimState').textContent = m ? (m.aim ? '当前点有效' : '无当前预瞄点') : state;
  el('errorDeg').textContent = m ? number(m.error, 2) + '°' : '--';
  el('aimId').textContent = m?.aim ? m.aimId : '--';
  el('aimDist').textContent = m ? number(m.aimDistance, 2) + ' m' : '--';
  el('aimBird').textContent = bird(m?.aim);
  el('aimRaw').textContent = coords(m?.aim?.raw);
  el('carBird').textContent = bird(m?.car);
  el('carRaw').textContent = coords(m?.car?.raw);
}

function updateGray(header, data) {
  if (!rawPixels || rawPixels.width !== header.width || rawPixels.height !== header.height) {
    rawCanvas.width = header.width;
    rawCanvas.height = header.height;
    rawPixels = rawView.createImageData(header.width, header.height);
  }
  const rgba = rawPixels.data;
  for (let i = 0, j = 0; i < header.imageSize; ++i, j += 4) {
    rgba[j] = rgba[j + 1] = rgba[j + 2] = data[i];
    rgba[j + 3] = 255;
  }
  rawView.putImageData(rawPixels, 0, 0);
}

function renderFrame(g, frame, cssWidth, bird) {
  const { width, height } = g.canvas;
  g.fillStyle = '#0c0f11';
  g.fillRect(0, 0, width, height);
  if (!frame) return;
  const { header, vision: m, lines } = frame;
  const w = header.width, h = header.height;
  const scale = Math.min(width / w, height / h);
  let px = width / cssWidth / scale;
  let bounds = [0, 0, w, m.height];
  const inside = p => p && p[0] >= bounds[0] && p[1] >= bounds[1] &&
    p[0] < bounds[2] && p[1] < bounds[3];
  g.save();
  g.setTransform(scale, 0, 0, scale, (width - w * scale) / 2, (height - h * scale) / 2);
  g.beginPath();
  g.rect(0, 0, w, bird ? h : m.height);
  g.clip();
  if (!bird && header.mode === 'gray') {
    g.imageSmoothingEnabled = true;
    g.drawImage(rawCanvas, 0, 0, w, m.height, 0, 0, w, m.height);
  }
  if (bird) {
    // The camera and bird view share a frame, with separate viewport scales.
    const calibrated = m.car && m.pixelsPerMeter;
    const birdHeight = calibrated ? 1.6 * m.pixelsPerMeter : h;
    const birdScale = h / birdHeight, birdWidth = w / birdScale;
    const x0 = m.car ? m.car.x - birdWidth / 2 : 0;
    const y0 = m.car ? m.car.y - .9 * birdHeight : 0;
    bounds = [x0, y0, x0 + birdWidth, y0 + birdHeight];
    g.scale(birdScale, birdScale);
    g.translate(-x0, -y0);
    px /= birdScale;

    if (calibrated) {
      const gridStep = m.pixelsPerMeter / 5;
      g.strokeStyle = '#263235';
      g.lineWidth = .6 * px;
      g.beginPath();
      for (let x = Math.ceil(x0 / gridStep) * gridStep; x < bounds[2]; x += gridStep) {
        g.moveTo(x, y0);
        g.lineTo(x, bounds[3]);
      }
      for (let y = Math.ceil(y0 / gridStep) * gridStep; y < bounds[3]; y += gridStep) {
        g.moveTo(x0, y);
        g.lineTo(bounds[2], y);
      }
      g.stroke();
    }
  }
  g.lineCap = 'round';
  g.lineJoin = 'round';
  g.lineWidth = 2 * px;

  function line(points, color) {
    g.strokeStyle = color;
    g.beginPath();
    let joined = false;
    for (const p of points) {
      if (!p) { joined = false; continue; }
      if (!joined) g.moveTo(p[0], p[1]);
      g.lineTo(p[0], p[1]);
      joined = true;
    }
    g.stroke();
  }

  function drawLine(id, color, pointsOnly = false) {
    const points = lines.get(id) ?? [];
    if (!pointsOnly) { line(points, color); return; }
    const r = .8 * px;
    g.fillStyle = color;
    g.beginPath();
    for (const p of points) if (inside(p)) g.rect(p[0] - r, p[1] - r, 2 * r, 2 * r);
    g.fill();
  }

  function position(p, raw) {
    return p?.x === undefined ? null : (raw ? p.raw : [p.x, p.y]);
  }

  function drawCorner(c, label, color, raw) {
    const p = position(c, raw);
    if (!inside(p)) return;
    const [x, y] = p, r = 5 * px;
    g.strokeStyle = g.fillStyle = color;
    g.beginPath();
    if (label === 'FR') g.rect(x - r, y - r, 2 * r, 2 * r);
    else if (label === 'FL') {
      g.moveTo(x, y - r); g.lineTo(x + r, y + r); g.lineTo(x - r, y + r); g.closePath();
    } else if (label === 'L') {
      g.moveTo(x, y - r); g.lineTo(x + r, y); g.lineTo(x, y + r); g.lineTo(x - r, y); g.closePath();
    } else {
      g.moveTo(x - r, y - r); g.lineTo(x + r, y + r); g.moveTo(x - r, y + r); g.lineTo(x + r, y - r);
    }
    g.stroke();
    g.font = 10 * px + 'px Consolas, monospace';
    g.fillText(label, Math.min(bounds[2] - g.measureText(label).width - px, x + r + 2 * px),
      Math.max(bounds[1] + 10 * px, y - 3 * px));
  }

  function drawError(raw) {
    const a = position(m.aim, raw), c = position(m.car, raw);
    const project = (x, y) => raw ? projectToRaw(m.matrix, x, y) : [x, y];
    if (inside(a) && inside(c) && m.car.y - m.aim.y >= .01) {
      const b = project(m.car.x, m.aim.y);
      if (inside(b)) {
        g.fillStyle = 'rgba(153,174,255,.12)';
        g.beginPath(); g.moveTo(...c); g.lineTo(...b); g.lineTo(...a); g.closePath(); g.fill();
        g.save();
        g.lineWidth = px; g.setLineDash([3 * px, 3 * px]);
        line([c, b, a], '#a9baff');
        g.setLineDash([]); g.lineWidth = 1.6 * px;
        line([c, a], '#c8d5ff');
        const radius = Math.min((m.car.y - m.aim.y) * .6, 18 * px *
          (m.car.y - m.aim.y) / Math.max(.001, Math.hypot(b[0] - c[0], b[1] - c[1])));
        const theta = m.error * Math.PI / 180, arc = [];
        for (let i = 0; i <= 12; ++i) {
          const angle = theta * i / 12;
          arc.push(project(m.car.x + radius * Math.sin(angle), m.car.y - radius * Math.cos(angle)));
        }
        if (arc.every(inside)) line(arc, '#ffdb91');
        const label = 'ERR ' + (m.error > 0 ? '+' : '') + number(m.error, 2) + '°';
        g.font = 11 * px + 'px Consolas, monospace';
        const labelWidth = g.measureText(label).width;
        const x = Math.max(bounds[0] + 5 * px, Math.min(c[0] + 10 * px, bounds[2] - labelWidth - 8 * px));
        const y = Math.max(bounds[1] + 15 * px, c[1] - 9 * px);
        g.fillStyle = 'rgba(7,14,29,.9)';
        g.fillRect(x - 4 * px, y - 12 * px, labelWidth + 8 * px, 16 * px);
        g.fillStyle = '#ffdb91'; g.fillText(label, x, y);
        g.restore();
      }
    }
    if (inside(a)) {
      g.strokeStyle = g.fillStyle = '#b6ff00';
      g.beginPath(); g.arc(a[0], a[1], 4 * px, 0, 2 * Math.PI); g.stroke();
      g.beginPath(); g.arc(a[0], a[1], px, 0, 2 * Math.PI); g.fill();
    }
    if (inside(c)) {
      line([[c[0] - 4 * px, c[1]], [c[0] + 4 * px, c[1]], null,
        [c[0], c[1] - 4 * px], [c[0], c[1] + 4 * px]], '#ff6384');
    }
  }

  function marks(raw) {
    drawCorner(m.left, 'L', '#ffe45c', raw);
    drawCorner(m.right, 'R', '#d873ff', raw);
    drawCorner(m.farLeft, 'FL', '#4dffc3', raw);
    drawCorner(m.farRight, 'FR', '#ff8c42', raw);
    drawError(raw);
  }

  if (bird) {
    drawLine(LINE.birdLeft, LINE_COLOR.left, true);
    drawLine(LINE.birdRight, LINE_COLOR.right, true);
    drawLine(LINE.birdFarLeft, LINE_COLOR.far, true);
    drawLine(LINE.birdFarRight, LINE_COLOR.far, true);
    drawLine(LINE.workLeft, LINE_COLOR.left);
    drawLine(LINE.workRight, LINE_COLOR.right);
    drawLine(LINE.center, LINE_COLOR.center);
  } else {
    drawLine(LINE.rawLeft, LINE_COLOR.left);
    drawLine(LINE.rawRight, LINE_COLOR.right);
    drawLine(LINE.rawFarLeft, LINE_COLOR.far);
    drawLine(LINE.rawFarRight, LINE_COLOR.far);
    const [whiteX, whiteY, whiteLength] = m.white;
    const scanY = m.scanStartY;
    if (scanY !== null && inside([0, scanY])) {
      g.save();
      g.lineWidth = px;
      g.setLineDash([4 * px, 3 * px]);
      line([[0, scanY], [w, scanY]], '#d0e0ff');
      g.restore();
    }
    const whiteBaseY = whiteY + whiteLength;
    if (whiteLength > 0 && inside([whiteX, whiteBaseY])) {
      line([[whiteX, whiteY], [whiteX, whiteBaseY]], '#4a7aff');
    }
    for (const [id, color] of [[LINE.seedLeft, LINE_COLOR.left], [LINE.seedRight, LINE_COLOR.right]]) {
      const seed = lines.get(id)?.[0];
      if (!inside(seed)) continue;
      const origin = [whiteX, seed[1]];
      if (inside(origin)) {
        g.save();
        g.setLineDash([6 * px, 4 * px]);
        g.lineWidth = 3.4 * px;
        line([origin, seed], 'rgba(12,15,17,.80)');
        g.lineWidth = 1.7 * px;
        line([origin, seed], color);
        g.restore();
      }
      g.strokeStyle = color;
      g.beginPath(); g.arc(seed[0], seed[1], 4 * px, 0, 2 * Math.PI); g.stroke();
    }
    line((lines.get(LINE.center) ?? []).map(p => {
      const raw = p && projectToRaw(m.matrix, ...p);
      return raw && raw[0] > -w && raw[0] < 2 * w && raw[1] > -h && raw[1] < 2 * h ? raw : null;
    }), LINE_COLOR.center);
  }
  marks(!bird);
  g.restore();
}

function drawViews() {
  for (const panel of views) {
    if (panel.cssWidth > 0) renderFrame(panel.context, current, panel.cssWidth, panel.bird);
  }
}

function resizeView() {
  const dpr = window.devicePixelRatio || 1;
  for (const panel of views) {
    const rect = panel.canvas.getBoundingClientRect();
    panel.cssWidth = rect.width;
    if (rect.width <= 0 || rect.height <= 0) continue;
    const width = Math.max(1, Math.round(rect.width * dpr));
    const height = Math.max(1, Math.round(rect.height * dpr));
    if (panel.canvas.width !== width) panel.canvas.width = width;
    if (panel.canvas.height !== height) panel.canvas.height = height;
  }
  drawViews();
}
const viewObserver = new ResizeObserver(resizeView);
for (const panel of views) viewObserver.observe(panel.canvas);
window.addEventListener('resize', resizeView);

function setOnline(active, text) {
  live = active;
  el('onlineDot').classList.toggle('off', !active);
  el('onlineText').textContent = text;
  syncRecordButtons();
  el('photo').disabled = !live || current?.header.mode !== 'gray';
}

function syncStreamMode() {
  const active = current?.header.mode;
  for (const [mode, id] of [['gray', 'modeGray'], ['lines', 'modeLines']]) {
    const button = el(id);
    button.disabled = changingMode || !requestedMode;
    button.setAttribute('aria-pressed', active === mode);
  }
  let status = '';
  if (changingMode) status = '正在提交…';
  else if (modeFailed) status = '切换失败，请重试';
  else if (requestedMode && !active) status = '等待板卡画面';
  else if (requestedMode && requestedMode !== active) status = '等待板卡切换';
  const modeStatus = el('modeStatus');
  if (modeStatus.textContent !== status) modeStatus.textContent = status;
}

function clearFeed(text, state) {
  current = null;
  resizeView();
  el('frameHint').textContent = 'FRAME --';
  setOnline(false, text);
  showVision(null, state);
  syncStreamMode();
  recordDisplayedGray();
}

function drawNext() {
  drawing = false;
  const frame = pending;
  pending = null;
  if (!frame || frame.generation !== generation || performance.now() - lastFrameAt > 3000) return;
  try {
    const decoded = decodeFrame(frame);
    const { width, height, id, mode } = frame.header;
    if (mode === 'gray') updateGray(frame.header, frame.payload);
    const modeChanged = mode !== current?.header.mode;
    current = decoded;
    const ratio = width + ' / ' + height;
    if (stage.style.aspectRatio !== ratio) {
      for (const panel of views) panel.canvas.parentElement.style.aspectRatio = ratio;
      resizeView();
    } else {
      drawViews();
    }
    showVision(current);
    el('frameHint').textContent = 'FRAME ' + id + (mode === 'gray' ? ' · GRAY8 ' : ' · 仅线条 ') + width + '×' + height;
    if (modeChanged) {
      el('photoState').textContent = '';
      syncStreamMode();
    }
    setOnline(true, 'STREAM LIVE');
    ++drawn;
    recordDisplayedGray();
  } catch (err) {
    controller?.abort();
  }
}

// There is one incomplete packet and one pending frame, even when rendering falls behind.
async function readFrames(body, gen) {
  const reader = body.getReader();
  const wireHeader = new Uint8Array(HEADER_BYTES);
  let target = wireHeader, header = null, offset = 0;
  try {
    while (gen === generation) {
      const { done, value } = await reader.read();
      if (done || gen !== generation) break;
      let pos = 0;
      while (pos < value.length) {
        const count = Math.min(value.length - pos, target.length - offset);
        target.set(value.subarray(pos, pos + count), offset);
        offset += count;
        pos += count;
        if (offset !== target.length) continue;
        offset = 0;
        if (header === null) {
          header = decodeHeader(wireHeader);
          target = new Uint8Array(header.imageSize + header.visionSize);
        } else {
          ++received;
          lastFrameAt = performance.now();
          pending = { header, payload: target, generation: gen };
          if (!drawing) { drawing = true; requestAnimationFrame(drawNext); }
          target = wireHeader;
          header = null;
        }
      }
    }
  } finally {
    reader.releaseLock();
  }
}

async function connectFeed() {
  clearTimeout(retry);
  controller?.abort();
  const gen = ++generation;
  const request = new AbortController();
  controller = request;
  pending = null;
  lastFrameAt = performance.now();
  clearFeed('CONNECTING', '连接中 · 等待新帧');
  try {
    const response = await fetch('/stream', { cache: 'no-store', signal: request.signal });
    if (!response.ok || !response.body) throw new Error('HTTP ' + response.status);
    await readFrames(response.body, gen);
  } catch (err) {
    // The next connection starts at a new packet header.
  } finally {
    if (gen === generation) {
      ++generation;
      request.abort();
      controller = null;
      pending = null;
      clearFeed('WAITING FOR STREAM', '断线 · 等待重连');
      retry = setTimeout(connectFeed, 1500);
    }
  }
}
el('reconnect').onclick = connectFeed;
setInterval(() => {
  const now = performance.now(), elapsed = (now - rateStart) / 1000;
  el('browserFps').textContent = number(received / elapsed) + ' fps';
  el('drawFps').textContent = number(drawn / elapsed) + ' fps';
  received = drawn = 0;
  rateStart = now;
  if (controller && now - lastFrameAt > 3000 && current) clearFeed('WAITING FOR FRAME', '等待新帧');
  if (controller && now - lastFrameAt > 10000) controller.abort();
}, 1000);

async function updateMetrics() {
  const request = new AbortController();
  const timeout = setTimeout(() => request.abort(), 2000);
  const modeAtPoll = changingMode ? -1 : modeChange;
  try {
    const response = await fetch('/stats', { cache: 'no-store', signal: request.signal });
    if (!response.ok) throw new Error('HTTP ' + response.status);
    const m = await response.json();
    el('pcFps').textContent = number(m.pc_rx_fps) + ' fps';
    el('clients').textContent = m.clients;
    el('ageMs').textContent = m.age_ms == null ? '--' : number(m.age_ms, 0) + ' ms';
    el('frames').textContent = m.received;
    el('frameId').textContent = m.frame_id ?? '--';
    el('timeHint').textContent = 'UPTIME ' + number(m.uptime_s, 0) + ' s';
    el('port').textContent = m.port;
    el('boardState').textContent = m.board_connected ? 'CYT4BB7 已连接' : '等待 CYT4BB7';
    if (!changingMode && modeAtPoll === modeChange) {
      requestedMode = m.requested_mode === 'gray' || m.requested_mode === 'lines' ? m.requested_mode : null;
      syncStreamMode();
    }
  } catch (err) {
    el('timeHint').textContent = 'METRICS OFFLINE';
    el('boardState').textContent = '电脑服务离线';
    el('pcFps').textContent = '--';
  } finally {
    clearTimeout(timeout);
    setTimeout(updateMetrics, 500);
  }
}

async function setStreamMode(mode) {
  if (!requestedMode || changingMode) return;
  changingMode = true;
  modeFailed = false;
  ++modeChange;
  syncStreamMode();
  const request = new AbortController();
  const timeout = setTimeout(() => request.abort(), 2000);
  try {
    const response = await fetch('/mode', { method: 'POST', signal: request.signal,
      headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ mode }) });
    if (!response.ok) throw new Error('HTTP ' + response.status);
    requestedMode = (await response.json()).mode;
  } catch (err) {
    modeFailed = true;
  } finally {
    clearTimeout(timeout);
    changingMode = false;
    syncStreamMode();
  }
}
el('modeGray').onclick = () => setStreamMode('gray');
el('modeLines').onclick = () => setStreamMode('lines');

function takePhoto() {
  if (!live || current?.header.mode !== 'gray') return;
  const { header, vision } = current;
  const shot = document.createElement('canvas');
  shot.width = header.width;
  shot.height = vision.height;
  paintCapture(shot.getContext('2d'), rawCanvas, shot.width, shot.height);
  const link = document.createElement('a');
  link.href = shot.toDataURL('image/png');
  link.download = 'gray_' + new Date().toISOString().replace(/[:.]/g, '-') +
    '_f' + header.id + '_' + shot.width + 'x' + shot.height + '.png';
  link.click();
  el('photoState').textContent = '已请求下载第 ' + header.id + ' 帧 · ' + shot.width + '×' + shot.height;
}
el('photo').onclick = takePhoto;

function recordNote(text, error = false) {
  el('recordNote').textContent = text;
  el('recordNote').classList.toggle('error', error);
}

function syncRecordButtons() {
  const canStart = !!recordMime && live && !recording;
  el('startRecord').disabled = !canStart;
  el('startGrayRecord').disabled = !canStart || current?.header.mode !== 'gray';
  el('stopRecord').disabled = !recording?.recorder || recording.stopping;
}

function paintCapture(g, source, width, height) {
  const target = g.canvas;
  g.fillStyle = '#000';
  g.fillRect(0, 0, target.width, target.height);
  if (!source) return;
  const scale = Math.min(target.width / width, target.height / height);
  const w = width * scale, h = height * scale;
  g.drawImage(source, 0, 0, width, height, (target.width - w) / 2, (target.height - h) / 2, w, h);
}

function pageLayout(shell) {
  const rect = shell.getBoundingClientRect();
  return { width: document.documentElement.clientWidth,
    height: Math.ceil(rect.bottom + window.scrollY + parseFloat(getComputedStyle(shell).marginBottom)),
    shellWidth: rect.width };
}

async function capturePage(session) {
  const { shell, pageStyle, feedCopy } = session;
  const { width, height, shellWidth } = pageLayout(shell);
  const clone = shell.cloneNode(true);
  clone.style.width = shellWidth + 'px';

  // Copy both canvases and their matching DOM values in the same browser task.
  for (const { canvas: source } of views) {
    const copyWidth = source.clientWidth, copyHeight = source.clientHeight;
    if (!copyWidth || !copyHeight) continue;
    if (feedCopy.width !== copyWidth) feedCopy.width = copyWidth;
    if (feedCopy.height !== copyHeight) feedCopy.height = copyHeight;
    feedCopy.getContext('2d').drawImage(source, 0, 0, copyWidth, copyHeight);
    const photo = document.createElement('img');
    photo.id = source.id;
    photo.src = feedCopy.toDataURL('image/jpeg', 0.92);
    clone.querySelector('#' + source.id).replaceWith(photo);
  }

  const body = document.createElement('body');
  body.append(pageStyle.cloneNode(true), clone);
  const html = new XMLSerializer().serializeToString(body);
  const svg = `<svg xmlns="http://www.w3.org/2000/svg" width="${width}" height="${height}">` +
    `<foreignObject width="100%" height="100%">${html}</foreignObject></svg>`;
  const image = new Image();
  image.src = 'data:image/svg+xml;charset=utf-8,' + encodeURIComponent(svg);
  await image.decode();
  if (recording === session && !session.stopping) paintCapture(recordView, image, width, height);
}

async function drawRecord(session) {
  if (session.painting || session.stopping) return;
  session.painting = true;
  try {
    if (session.mode === 'page') {
      await capturePage(session);
    } else {
      session.frameTrack?.requestFrame();
      paintCapture(recordView, current && rawCanvas, current?.header.width, current?.vision.height);
    }
  } finally {
    session.painting = false;
  }
}

function recordFrame(session) {
  drawRecord(session).catch(() => {
    if (recording === session) {
      session.failed = true;
      stopRecording();
    }
  });
}

function recordDisplayedGray() {
  const session = recording;
  if (session?.mode !== 'gray' || session.recorder?.state !== 'recording') return;
  if (current?.header.mode === 'lines') {
    session.stoppedForLines = true;
    stopRecording();
  } else {
    recordFrame(session);
  }
}

function releaseRecording(session) {
  clearInterval(session.timer);
  session.stream?.getTracks().forEach(track => track.stop());
  recording = null;
  el('recordState').classList.remove('recording');
  syncRecordButtons();
}

async function startRecording(mode) {
  if (recording || !recordMime || !live || !current) return;
  const page = mode === 'page';
  if (!page && current.header.mode !== 'gray') return;
  const session = { mode, label: page ? '整页' : '灰度图', painting: false, stopping: false };
  recording = session;
  syncRecordButtons();
  el('recordText').textContent = '准备录制' + session.label;
  recordNote('录制期间请保持页面打开。');
  try {
    if (page) {
      session.shell = document.querySelector('.shell');
      session.pageStyle = document.querySelector('head style');
      session.feedCopy = document.createElement('canvas');
      const { width, height } = pageLayout(session.shell);
      const scale = Math.min(1, 1440 / width, 2160 / height);
      canvas.width = Math.ceil(width * scale);
      canvas.height = Math.ceil(height * scale);
    } else {
      canvas.width = current.header.width;
      canvas.height = current.vision.height;
    }
    await drawRecord(session);

    if (page) {
      session.stream = canvas.captureStream(PAGE_RECORD_FPS);
    } else if (typeof window.CanvasCaptureMediaStreamTrack?.prototype.requestFrame === 'function') {
      session.stream = canvas.captureStream(0);
      [session.frameTrack] = session.stream.getVideoTracks();
    } else {
      session.stream = canvas.captureStream();
    }
    const clip = new MediaRecorder(session.stream, { mimeType: recordMime,
      videoBitsPerSecond: page ? 8_000_000 : 1_000_000 });
    const chunks = [], started = Date.now();
    clip.ondataavailable = e => { if (e.data.size) chunks.push(e.data); };
    clip.onerror = () => {
      session.failed = true;
      if (recording === session) stopRecording();
    };
    clip.onstop = () => {
      releaseRecording(session);
      el('recordText').textContent = chunks.length ? '已生成录像' : '未生成录像';
      if (!chunks.length) { recordNote('没有录制到视频，请确认画面正常后重试。', true); return; }
      if (downloadUrl) URL.revokeObjectURL(downloadUrl);
      downloadUrl = URL.createObjectURL(new Blob(chunks, { type: clip.mimeType }));
      const link = el('download');
      link.href = downloadUrl;
      link.download = 'vision_' + (page ? 'full' : 'gray') + '_' +
        new Date().toISOString().replace(/[:.]/g, '-') + '.webm';
      link.hidden = false;
      link.click();
      if (session.stoppedForLines) recordNote('已切换到仅线条，灰度录像已保存。');
      else recordNote(session.failed ? '已尝试保存异常前的录像。' : '录像已生成，可点击“再次下载录像”保存。', session.failed);
    };
    clip.start(1000);
    session.recorder = clip;
    session.timer = setInterval(() => {
      if (session.stopping) return;
      const status = '录制' + session.label + ' · ' + Math.floor((Date.now() - started) / 1000) + ' s';
      if (el('recordText').textContent !== status) el('recordText').textContent = status;
      if (page || !current) recordFrame(session);
    }, page ? 1000 / PAGE_RECORD_FPS : 1000);
    if (!page) recordDisplayedGray();
    syncRecordButtons();
    el('recordState').classList.add('recording');
    el('recordText').textContent = '录制' + session.label + ' · 0 s';
    recordNote('正在录制' + session.label + ' ' + canvas.width + '×' + canvas.height + '。');
  } catch (err) {
    releaseRecording(session);
    el('recordText').textContent = '未录制';
    recordNote('无法开始录制：' + err.message, true);
  }
}

function stopRecording() {
  if (!recording?.recorder || recording.stopping) return;
  recording.stopping = true;
  clearInterval(recording.timer);
  syncRecordButtons();
  el('recordText').textContent = '正在保存…';
  if (recording.recorder.state !== 'inactive') recording.recorder.stop();
}
el('startRecord').onclick = () => startRecording('page');
el('startGrayRecord').onclick = () => startRecording('gray');
el('stopRecord').onclick = stopRecording;
if (!recordMime) recordNote('当前浏览器不支持网页录制，请使用新版 Chrome 或 Edge。', true);
window.addEventListener('beforeunload', event => {
  if (recording) { event.preventDefault(); event.returnValue = ''; }
});

connectFeed();
updateMetrics();
