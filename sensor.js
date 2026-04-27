/* ═══════════════════════════════════════════════════════════════
   LiDAR Sensor Explainer — sensor.js
   Top-down sweep animation, live data array, bar chart,
   resolution comparison panels, obstacle shapes.
═══════════════════════════════════════════════════════════════ */
'use strict';

// ─── Obstacle Shapes ─────────────────────────────────────────────────────────
// Each shape is defined as a polygon in canvas-space (relative to scene centre)
// We'll do ray–segment intersection to find hit distances.

const SHAPES = {
  car: [
    // Roughly a car silhouette seen from above (elongated rectangle with rounded corners)
    [-55, -16], [-55,  16], [ 55,  16], [ 55, -16]
  ],
  wall: [
    [-70, -8], [-70, 8], [70, 8], [70, -8]
  ],
  pole: [
    [-6, -6], [-6, 6], [6, 6], [6, -6]
  ],
  person: [
    // ellipse approximation as octagon
    [-8, -22], [-14, -12], [-14, 12], [-8, 22], [8, 22], [14, 12], [14, -12], [8, -22]
  ]
};

// Obstacle position in top-down canvas (offsets from sensor origin)
const OBS_OFFSET = { x: 0, y: -160 }; // y is "forward" in the canvas

// ─── State ────────────────────────────────────────────────────────────────────
let numRays        = 10;
let sweepSpeed     = 3;
let currentShape   = 'car';
let sweeping       = false;
let sweepFrame     = null;
let sweepIndex     = 0;   // current ray index
let hitDistances   = [];  // collected distances (null = no hit)
let allRaysDone    = false;

// Step highlights
const STEPS = ['step1', 'step2', 'step3', 'step4'];
let currentStepHighlight = -1;

// ─── DOM refs ─────────────────────────────────────────────────────────────────
const topCanvas     = document.getElementById('topCanvas');
const topCtx        = topCanvas.getContext('2d');
const barCanvas     = document.getElementById('barChart');
const barCtx        = barCanvas.getContext('2d');
const btnSweep      = document.getElementById('btnSweep');
const btnReset      = document.getElementById('btnReset');
const sliderRays    = document.getElementById('numRays');
const sliderSpeed   = document.getElementById('sweepSpeed');
const shapeSelect   = document.getElementById('obstacleShape');
const nVal          = document.getElementById('nVal');
const speedVal      = document.getElementById('speedVal');
const arrayValues   = document.getElementById('arrayValues');
const scanStatus    = document.getElementById('scanStatus');
const cmpCoarse     = document.getElementById('cmpCoarse');
const cmpMid        = document.getElementById('cmpMid');
const cmpFine       = document.getElementById('cmpFine');

// Speed labels
const SPEED_LABELS = ['', 'very slow', 'slow', 'medium', 'fast', 'very fast'];

// ─── Init ─────────────────────────────────────────────────────────────────────
function init() {
  resizeCanvas();
  resetSweep();
  drawStatic();
  drawBarChart([]);
  drawComparisonPanels();

  // Controls
  btnSweep.addEventListener('click', () => { sweeping ? stopSweep() : startSweep(); });
  btnReset.addEventListener('click', () => { stopSweep(); resetSweep(); drawStatic(); drawBarChart([]); });

  sliderRays.addEventListener('input', () => {
    numRays = parseInt(sliderRays.value);
    nVal.textContent = numRays;
    stopSweep(); resetSweep(); drawStatic();
  });

  sliderSpeed.addEventListener('input', () => {
    sweepSpeed = parseInt(sliderSpeed.value);
    speedVal.textContent = SPEED_LABELS[sweepSpeed];
  });

  shapeSelect.addEventListener('change', () => {
    currentShape = shapeSelect.value;
    stopSweep(); resetSweep(); drawStatic(); drawBarChart([]);
    drawComparisonPanels();
  });

  window.addEventListener('resize', debounce(() => {
    resizeCanvas();
    drawStatic();
    drawComparisonPanels();
    if (!sweeping) drawBarChart(hitDistances.filter(d => d !== null));
  }, 150));
}

function resizeCanvas() {
  const w = topCanvas.parentElement.clientWidth - 40;
  topCanvas.width  = w;
  topCanvas.height = 420;
}

function resetSweep() {
  sweepIndex   = 0;
  hitDistances = [];
  allRaysDone  = false;
  arrayValues.innerHTML = '';
  scanStatus.textContent = 'Waiting for sweep…';
  scanStatus.className  = 'scan-status';
  setStepActive(-1);
}

// ─── Sweep control ────────────────────────────────────────────────────────────
function startSweep() {
  if (sweeping) return;
  sweeping = true;
  btnSweep.textContent = '⏹ Stop';
  allRaysDone = false;
  const msPerRay = [0, 600, 350, 180, 80, 30][sweepSpeed];
  scanStatus.textContent = 'Scanning…';
  scanStatus.className   = 'scan-status active';

  function fire() {
    if (!sweeping || sweepIndex >= numRays) {
      sweeping = false;
      btnSweep.textContent = '▶ Start Sweep';
      allRaysDone = true;
      setStepActive(3); // step 4 — done
      scanStatus.textContent = `Scan complete — ${hitDistances.filter(d=>d!==null).length} hits recorded`;
      scanStatus.className   = 'scan-status done';
      drawFull(sweepIndex - 1, null, true);
      drawBarChart(hitDistances);
      return;
    }

    const ray   = getRayAngle(sweepIndex, numRays);
    const dist  = castRay(ray);
    hitDistances[sweepIndex] = dist;
    const isHit = dist !== null;

    // Step highlight logic
    setStepActive(0); // laser fires
    setTimeout(() => {
      setStepActive(1); // ray travels
      setTimeout(() => {
        if (isHit) setStepActive(2); // distance recorded
        drawFull(sweepIndex, ray, false);
        appendArrayValue(dist, sweepIndex);
        drawBarChart(hitDistances);
        sweepIndex++;
        sweepFrame = setTimeout(fire, msPerRay);
      }, msPerRay * 0.4);
    }, msPerRay * 0.2);
  }

  setStepActive(0);
  fire();
}

function stopSweep() {
  sweeping = false;
  if (sweepFrame) { clearTimeout(sweepFrame); sweepFrame = null; }
  btnSweep.textContent = '▶ Start Sweep';
}

// ─── Step highlights ──────────────────────────────────────────────────────────
function setStepActive(idx) {
  STEPS.forEach((id, i) => {
    const el = document.getElementById(id);
    el.classList.remove('step-active', 'step-done');
    if (i < idx)  el.classList.add('step-done');
    if (i === idx) el.classList.add('step-active');
  });
}

// ─── Ray geometry ─────────────────────────────────────────────────────────────
// Sweep arc: from -80° to +80° relative to "forward" (up in canvas)
const SWEEP_MIN_DEG = -80;
const SWEEP_MAX_DEG =  80;
const MAX_RANGE = 260; // pixels (max sensor range)

function getRayAngle(i, n) {
  // Returns angle in degrees, 0 = straight up (forward)
  return SWEEP_MIN_DEG + (i / (n - 1)) * (SWEEP_MAX_DEG - SWEEP_MIN_DEG);
}

function degToRad(d) { return d * Math.PI / 180; }

// Cast from sensor origin (centre-bottom of canvas) in direction `angleDeg`
// Returns hit distance in pixels (or null if no hit)
function castRay(angleDeg) {
  const W = topCanvas.width;
  const H = topCanvas.height;
  const sx = W / 2;
  const sy = H - 60; // sensor position

  // Direction vector (canvas: y increases downward, we want "up" = 0°)
  const rad = degToRad(angleDeg - 90); // -90 to convert to canvas coords
  const dx = Math.cos(rad);
  const dy = Math.sin(rad);

  // Obstacle polygon in canvas coords
  const poly = getObstaclePoly();

  // Ray–segment intersection for all edges
  let minT = null;
  const n = poly.length;
  for (let i = 0; i < n; i++) {
    const a = poly[i];
    const b = poly[(i + 1) % n];
    const t = raySegIntersect(sx, sy, dx, dy, a[0], a[1], b[0], b[1]);
    if (t !== null && t > 5 && t <= MAX_RANGE) {
      if (minT === null || t < minT) minT = t;
    }
  }
  return minT; // pixels (scale: 1px ≈ 0.025m in our visual)
}

function raySegIntersect(ox, oy, dx, dy, ax, ay, bx, by) {
  // Solve: O + t*D = A + u*(B-A)
  const ex = bx - ax, ey = by - ay;
  const denom = dx * ey - dy * ex;
  if (Math.abs(denom) < 1e-9) return null;
  const fx = ax - ox, fy = ay - oy;
  const t = (fx * ey - fy * ex) / denom;
  const u = (fx * dy - fy * dx) / denom;
  if (t >= 0 && u >= 0 && u <= 1) return t;
  return null;
}

function getObstaclePoly() {
  const W = topCanvas.width;
  const H = topCanvas.height;
  const cx = W / 2 + OBS_OFFSET.x;
  const cy = H - 60 + OBS_OFFSET.y; // sensor y - forward offset
  return SHAPES[currentShape].map(([px, py]) => [cx + px, cy + py]);
}

// ─── Drawing ───────────────────────────────────────────────────────────────────
function drawStatic() {
  drawFull(-1, null, false);
}

function drawFull(activeRayIdx, activeAngle, showAll) {
  const W = topCanvas.width;
  const H = topCanvas.height;
  const ctx = topCtx;
  ctx.clearRect(0, 0, W, H);

  // Background
  const bg = ctx.createRadialGradient(W/2, H-60, 10, W/2, H/2, H*0.8);
  bg.addColorStop(0, '#0d1a30');
  bg.addColorStop(1, '#050810');
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, W, H);

  // Grid
  drawGrid(ctx, W, H);

  const sx = W / 2;
  const sy = H - 60;

  // ── Range arc ──
  ctx.beginPath();
  ctx.arc(sx, sy, MAX_RANGE, degToRad(SWEEP_MIN_DEG - 90), degToRad(SWEEP_MAX_DEG - 90));
  ctx.strokeStyle = 'rgba(110,231,247,0.1)';
  ctx.lineWidth   = 1;
  ctx.setLineDash([4, 6]);
  ctx.stroke();
  ctx.setLineDash([]);

  // Sweep boundary lines
  [SWEEP_MIN_DEG, SWEEP_MAX_DEG].forEach(deg => {
    const rad = degToRad(deg - 90);
    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.lineTo(sx + Math.cos(rad) * MAX_RANGE, sy + Math.sin(rad) * MAX_RANGE);
    ctx.strokeStyle = 'rgba(110,231,247,0.08)';
    ctx.lineWidth   = 1;
    ctx.stroke();
  });

  // ── Previously fired rays ──
  if (showAll) {
    for (let i = 0; i < numRays; i++) {
      drawRay(ctx, sx, sy, getRayAngle(i, numRays), hitDistances[i], false, i === activeRayIdx);
    }
  } else {
    for (let i = 0; i < sweepIndex; i++) {
      drawRay(ctx, sx, sy, getRayAngle(i, numRays), hitDistances[i], false, false);
    }
  }

  // ── Active (current) ray ──
  if (activeAngle !== null && !showAll) {
    drawRay(ctx, sx, sy, activeAngle, hitDistances[sweepIndex] ?? null, true, false);
  }

  // ── Remaining ghost rays ──
  if (!showAll) {
    for (let i = sweepIndex + 1; i < numRays; i++) {
      const rad = degToRad(getRayAngle(i, numRays) - 90);
      ctx.beginPath();
      ctx.moveTo(sx, sy);
      ctx.lineTo(sx + Math.cos(rad) * MAX_RANGE, sy + Math.sin(rad) * MAX_RANGE);
      ctx.strokeStyle = 'rgba(99,120,180,0.07)';
      ctx.lineWidth   = 1;
      ctx.stroke();
    }
  }

  // ── Obstacle ──
  drawObstacle(ctx, W, H);

  // ── Sensor (ego vehicle) ──
  drawSensor(ctx, sx, sy);

  // ── Angle labels ──
  if (activeAngle !== null || showAll) {
    const idx = showAll ? activeRayIdx : sweepIndex;
    const ang = showAll ? getRayAngle(idx, numRays) : activeAngle;
    const dist = hitDistances[idx];
    if (ang !== undefined) {
      ctx.fillStyle = 'rgba(110,231,247,0.8)';
      ctx.font      = 'bold 12px JetBrains Mono, monospace';
      ctx.textAlign = 'left';
      ctx.fillText(`θ = ${ang.toFixed(1)}°`, sx + 30, sy - 10);
      if (dist !== null && dist !== undefined) {
        const dM = (dist / 95).toFixed(2);
        ctx.fillStyle = '#fbbf24';
        ctx.fillText(`d = ${dM} m`, sx + 30, sy + 8);
      }
    }
  }

  // ── "Angle step h" label ──
  const h = (SWEEP_MAX_DEG - SWEEP_MIN_DEG) / (numRays - 1);
  ctx.fillStyle = 'rgba(167,139,250,0.7)';
  ctx.font      = '11px JetBrains Mono, monospace';
  ctx.textAlign = 'right';
  ctx.fillText(`h = ${h.toFixed(1)}° per ray`, W - 12, H - 8);
}

function drawRay(ctx, sx, sy, angleDeg, hitDist, isActive, isDone) {
  const rad = degToRad(angleDeg - 90);
  const ex  = sx + Math.cos(rad) * (hitDist ?? MAX_RANGE);
  const ey  = sy + Math.sin(rad) * (hitDist ?? MAX_RANGE);

  const hit = hitDist !== null && hitDist !== undefined;

  // Ray line
  ctx.beginPath();
  ctx.moveTo(sx, sy);
  ctx.lineTo(ex, ey);
  if (isActive) {
    ctx.strokeStyle = 'rgba(110,231,247,0.9)';
    ctx.lineWidth   = 2;
    ctx.shadowColor = 'rgba(110,231,247,0.6)';
    ctx.shadowBlur  = 8;
  } else if (hit) {
    ctx.strokeStyle = 'rgba(110,231,247,0.3)';
    ctx.lineWidth   = 1;
    ctx.shadowBlur  = 0;
  } else {
    ctx.strokeStyle = 'rgba(99,120,180,0.12)';
    ctx.lineWidth   = 1;
    ctx.shadowBlur  = 0;
  }
  ctx.stroke();
  ctx.shadowBlur = 0;

  // Hit dot
  if (hit) {
    ctx.beginPath();
    ctx.arc(ex, ey, isActive ? 5 : 3.5, 0, Math.PI * 2);
    ctx.fillStyle   = isActive ? '#fbbf24' : 'rgba(251,191,36,0.7)';
    ctx.shadowColor = '#fbbf24';
    ctx.shadowBlur  = isActive ? 10 : 4;
    ctx.fill();
    ctx.shadowBlur = 0;
  }
}

function drawObstacle(ctx, W, H) {
  const poly = getObstaclePoly();
  ctx.beginPath();
  ctx.moveTo(poly[0][0], poly[0][1]);
  for (let i = 1; i < poly.length; i++) ctx.lineTo(poly[i][0], poly[i][1]);
  ctx.closePath();

  const obs = ctx.createLinearGradient(poly[0][0], poly[0][1], poly[2][0], poly[2][1]);
  obs.addColorStop(0, 'rgba(248,113,113,0.6)');
  obs.addColorStop(1, 'rgba(220,38,38,0.3)');
  ctx.fillStyle   = obs;
  ctx.strokeStyle = 'rgba(248,113,113,0.8)';
  ctx.lineWidth   = 2;
  ctx.shadowColor = 'rgba(248,113,113,0.4)';
  ctx.shadowBlur  = 12;
  ctx.fill();
  ctx.stroke();
  ctx.shadowBlur = 0;

  // Label
  const cx = poly.reduce((s, p) => s + p[0], 0) / poly.length;
  const cy = poly.reduce((s, p) => s + p[1], 0) / poly.length;
  ctx.fillStyle = 'rgba(255,255,255,0.9)';
  ctx.font      = 'bold 11px Inter, sans-serif';
  ctx.textAlign = 'center';
  ctx.fillText({ car:'CAR', wall:'WALL', pole:'POLE', person:'PERSON' }[currentShape], cx, cy + 4);
}

function drawSensor(ctx, sx, sy) {
  // Vehicle body
  ctx.fillStyle   = '#6ee7f7';
  ctx.shadowColor = 'rgba(110,231,247,0.5)';
  ctx.shadowBlur  = 14;
  roundRect(ctx, sx - 16, sy - 26, 32, 46, 6);
  ctx.fill();
  ctx.shadowBlur = 0;

  // Sensor dome
  ctx.beginPath();
  ctx.arc(sx, sy - 10, 8, 0, Math.PI * 2);
  ctx.fillStyle   = '#0d1323';
  ctx.strokeStyle = '#6ee7f7';
  ctx.lineWidth   = 2;
  ctx.fill();
  ctx.stroke();

  // Sensor spin dot
  ctx.beginPath();
  ctx.arc(sx, sy - 10, 3, 0, Math.PI * 2);
  ctx.fillStyle = '#fbbf24';
  ctx.fill();

  // Label
  ctx.fillStyle = 'rgba(110,231,247,0.7)';
  ctx.font      = 'bold 9px Inter, sans-serif';
  ctx.textAlign = 'center';
  ctx.fillText('LiDAR', sx, sy + 26);
}

function drawGrid(ctx, W, H) {
  ctx.strokeStyle = 'rgba(99,120,180,0.06)';
  ctx.lineWidth   = 1;
  const step = 40;
  for (let x = 0; x < W; x += step) {
    ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke();
  }
  for (let y = 0; y < H; y += step) {
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
  }

  // Distance rings at 50px intervals
  const sx = W / 2, sy = H - 60;
  [80, 120, 160, 200, 240].forEach(r => {
    ctx.beginPath();
    ctx.arc(sx, sy, r, degToRad(SWEEP_MIN_DEG - 90), degToRad(SWEEP_MAX_DEG - 90));
    ctx.strokeStyle = 'rgba(99,120,180,0.06)';
    ctx.stroke();
    // Distance label
    const m = (r / 95).toFixed(1);
    ctx.fillStyle = 'rgba(99,120,180,0.3)';
    ctx.font      = '9px JetBrains Mono, monospace';
    ctx.textAlign = 'left';
    ctx.fillText(`${m}m`, sx + r + 2, sy);
  });
}

function roundRect(ctx, x, y, w, h, r) {
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.lineTo(x + w - r, y);
  ctx.quadraticCurveTo(x + w, y, x + w, y + r);
  ctx.lineTo(x + w, y + h - r);
  ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
  ctx.lineTo(x + r, y + h);
  ctx.quadraticCurveTo(x, y + h, x, y + h - r);
  ctx.lineTo(x, y + r);
  ctx.quadraticCurveTo(x, y, x + r, y);
  ctx.closePath();
}

// ─── Array value display ───────────────────────────────────────────────────────
function appendArrayValue(dist, i) {
  const el   = document.createElement('span');
  el.className = 'array-val';
  const m = dist !== null ? (dist / 95).toFixed(2) : '∞';
  el.textContent = m;
  el.title = `Ray ${i}: ${m} m`;
  arrayValues.appendChild(el);
}

// ─── Bar chart ────────────────────────────────────────────────────────────────
function drawBarChart(distances) {
  const canvas = barCanvas;
  const ctx    = barCtx;
  const W = canvas.parentElement.clientWidth - 44;
  const H = 160;
  canvas.width  = W;
  canvas.height = H;
  ctx.clearRect(0, 0, W, H);

  if (!distances || distances.length === 0) {
    ctx.fillStyle = 'rgba(148,163,184,0.3)';
    ctx.font      = '13px Inter, sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('Run a sweep to see scan data here', W / 2, H / 2);
    return;
  }

  const pad    = { top: 10, right: 10, bottom: 28, left: 40 };
  const gW     = W - pad.left - pad.right;
  const gH     = H - pad.top  - pad.bottom;
  const hits   = distances.filter(d => d !== null && d !== undefined);
  const maxD   = hits.length ? Math.max(...hits) : MAX_RANGE;
  const n      = distances.length;

  ctx.save();
  ctx.translate(pad.left, pad.top);

  // Grid lines
  [0, 0.25, 0.5, 0.75, 1].forEach(f => {
    const y = gH - f * gH;
    ctx.strokeStyle = 'rgba(99,120,180,0.1)';
    ctx.lineWidth   = 1;
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(gW, y); ctx.stroke();
    ctx.fillStyle = 'rgba(148,163,184,0.5)';
    ctx.font      = '10px JetBrains Mono, monospace';
    ctx.textAlign = 'right';
    ctx.fillText(((f * maxD / 95)).toFixed(1) + 'm', -5, y + 4);
  });

  // Bars
  const bw  = (gW / n) * 0.7;
  const gap = (gW / n) * 0.3;
  distances.forEach((d, i) => {
    const x = i * (gW / n) + gap / 2;
    if (d === null || d === undefined) {
      // No-hit bar (faint)
      ctx.fillStyle = 'rgba(99,120,180,0.15)';
      ctx.fillRect(x, gH * 0.05, bw, gH * 0.95);
      return;
    }
    const h = (d / maxD) * gH;

    const grad = ctx.createLinearGradient(0, gH - h, 0, gH);
    grad.addColorStop(0, 'rgba(110,231,247,0.9)');
    grad.addColorStop(1, 'rgba(110,231,247,0.2)');
    ctx.fillStyle = grad;
    ctx.fillRect(x, gH - h, bw, h);

    // Ray index
    ctx.fillStyle = 'rgba(148,163,184,0.5)';
    ctx.font      = '9px JetBrains Mono, monospace';
    ctx.textAlign = 'center';
    ctx.fillText(i, x + bw / 2, gH + 14);
  });

  ctx.restore();
}

// ─── Comparison panels ────────────────────────────────────────────────────────
function drawComparisonPanels() {
  drawCompPanel(cmpCoarse, 4);
  drawCompPanel(cmpMid,    10);
  drawCompPanel(cmpFine,   36);
}

function drawCompPanel(canvas, n) {
  const colors = { 4: '#f87171', 10: '#fb923c', 36: '#4ade80' };
  const color  = colors[n] || '#6ee7f7';

  // Simulate rays for this obstacle
  const saved = { numRays: window._simNumRays };
  const origN = numRays;
  numRays = n;

  // First resize panel canvas
  const W = canvas.parentElement.clientWidth - 32;
  const H = 160;
  canvas.width  = W;
  canvas.height = H;

  const ctx = canvas.getContext('2d');
  ctx.clearRect(0, 0, W, H);

  // Dark bg
  ctx.fillStyle = '#080c18';
  ctx.fillRect(0, 0, W, H);

  // Draw mini top-down scene
  drawMiniScene(ctx, W, H, n, color);

  numRays = origN;
}

function drawMiniScene(ctx, W, H, n, accentColor) {
  // Grid
  ctx.strokeStyle = 'rgba(99,120,180,0.05)';
  ctx.lineWidth = 1;
  for (let x = 0; x < W; x += 20) { ctx.beginPath(); ctx.moveTo(x,0); ctx.lineTo(x,H); ctx.stroke(); }
  for (let y = 0; y < H; y += 20) { ctx.beginPath(); ctx.moveTo(0,y); ctx.lineTo(W,y); ctx.stroke(); }

  const sx = W / 2;
  const sy = H - 20; // sensor near bottom
  const scale = H / topCanvas.height * 0.85;

  // Range arc
  const maxR = MAX_RANGE * scale;
  ctx.beginPath();
  ctx.arc(sx, sy, maxR, degToRad(SWEEP_MIN_DEG - 90), degToRad(SWEEP_MAX_DEG - 90));
  ctx.strokeStyle = 'rgba(110,231,247,0.08)';
  ctx.lineWidth = 1;
  ctx.setLineDash([3, 5]);
  ctx.stroke();
  ctx.setLineDash([]);

  // Cast and draw n rays
  const origCanvas = { width: topCanvas.width, height: topCanvas.height };
  // We need to temporarily scale the sensor origin for hit detection
  // Use a ratio to scale hit distances
  for (let i = 0; i < n; i++) {
    const angleDeg = SWEEP_MIN_DEG + (i / (n - 1)) * (SWEEP_MAX_DEG - SWEEP_MIN_DEG);
    const rad      = degToRad(angleDeg - 90);

    // Cast ray using full canvas coords, then scale result
    const fullDist = castRayFull(angleDeg, topCanvas.width, topCanvas.height);
    const dist     = fullDist !== null ? fullDist * scale : null;

    const ex = sx + Math.cos(rad) * (dist ?? maxR);
    const ey = sy + Math.sin(rad) * (dist ?? maxR);

    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.lineTo(ex, ey);
    ctx.strokeStyle = dist ? `${accentColor}55` : 'rgba(99,120,180,0.1)';
    ctx.lineWidth   = 1;
    ctx.stroke();

    if (dist !== null) {
      ctx.beginPath();
      ctx.arc(ex, ey, 2.5, 0, Math.PI * 2);
      ctx.fillStyle = accentColor;
      ctx.fill();
    }
  }

  // Obstacle (scaled)
  const W0 = topCanvas.width, H0 = topCanvas.height;
  const cx0 = W0 / 2 + OBS_OFFSET.x;
  const cy0 = H0 - 60 + OBS_OFFSET.y;
  const miniPoly = SHAPES[currentShape].map(([px, py]) => [
    sx + (cx0 - W0/2 + px) * scale,
    sy + (cy0 - (H0-60) + py) * scale
  ]);
  ctx.beginPath();
  ctx.moveTo(miniPoly[0][0], miniPoly[0][1]);
  for (let i = 1; i < miniPoly.length; i++) ctx.lineTo(miniPoly[i][0], miniPoly[i][1]);
  ctx.closePath();
  ctx.fillStyle   = 'rgba(248,113,113,0.4)';
  ctx.strokeStyle = 'rgba(248,113,113,0.8)';
  ctx.lineWidth   = 1.5;
  ctx.fill(); ctx.stroke();

  // Sensor dot
  ctx.beginPath();
  ctx.arc(sx, sy, 5, 0, Math.PI * 2);
  ctx.fillStyle   = '#6ee7f7';
  ctx.shadowColor = 'rgba(110,231,247,0.5)';
  ctx.shadowBlur  = 6;
  ctx.fill();
  ctx.shadowBlur = 0;

  // n label
  ctx.fillStyle = accentColor;
  ctx.font      = 'bold 11px Inter, sans-serif';
  ctx.textAlign = 'left';
  ctx.fillText(`n = ${n}`, 8, H - 6);
}

// Cast ray in a specific canvas size (for comparison panels)
function castRayFull(angleDeg, cW, cH) {
  const sx  = cW / 2;
  const sy  = cH - 60;
  const rad = degToRad(angleDeg - 90);
  const dx  = Math.cos(rad);
  const dy  = Math.sin(rad);

  // Obstacle polygon
  const cx  = cW / 2 + OBS_OFFSET.x;
  const cy  = cH - 60 + OBS_OFFSET.y;
  const poly = SHAPES[currentShape].map(([px, py]) => [cx + px, cy + py]);

  let minT = null;
  const n = poly.length;
  for (let i = 0; i < n; i++) {
    const a = poly[i];
    const b = poly[(i + 1) % n];
    const t = raySegIntersect(sx, sy, dx, dy, a[0], a[1], b[0], b[1]);
    if (t !== null && t > 5 && t <= MAX_RANGE) {
      if (minT === null || t < minT) minT = t;
    }
  }
  return minT;
}

// ─── Utilities ────────────────────────────────────────────────────────────────
function debounce(fn, delay) {
  let t;
  return (...args) => { clearTimeout(t); t = setTimeout(() => fn(...args), delay); };
}

// ─── Boot ─────────────────────────────────────────────────────────────────────
document.addEventListener('DOMContentLoaded', init);
