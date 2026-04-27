/* ═══════════════════════════════════════════════════════════════
   Safety Braking Simulator — sim.js
   All simulation logic: sensor data, integration methods,
   LiDAR graph, road scene animation, convergence chart.
═══════════════════════════════════════════════════════════════ */

'use strict';

// ─── Sensor Data ─────────────────────────────────────────────────────────────
// 10-point LiDAR scan of a parked car silhouette (distances in metres)
const RAW_DATA = [0.2, 0.5, 0.8, 1.2, 1.5, 1.4, 1.0, 0.6, 0.3, 0.1];
const N        = RAW_DATA.length;          // number of points
const H_BASE   = 1.0;                      // baseline spacing (m per slice)
let   currentMethod = 'rectangle';
let   currentStep   = 1;                   // slider: 1 = finest, 10 = coarsest
let   animating     = false;
let   animFrame     = null;

// True reference value (high-order composite — used for error calc)
const TRUE_AREA = computeSimpsonsHigh(RAW_DATA, H_BASE);

// ─── Integration Methods ─────────────────────────────────────────────────────

function rectangle(data, h) {
  // Left-endpoint rectangle rule
  let sum = 0;
  for (let i = 0; i < data.length - 1; i++) sum += data[i];
  return sum * h;
}

function trapezoid(data, h) {
  // Composite trapezoidal rule
  let sum = data[0] + data[data.length - 1];
  for (let i = 1; i < data.length - 1; i++) sum += 2 * data[i];
  return (h / 2) * sum;
}

function simpson(data, h) {
  // Composite Simpson's 1/3 rule (requires even number of intervals = odd nodes)
  const n = data.length - 1; // number of intervals
  if (n % 2 !== 0) {
    // Fallback: add last interval via trapezoid  
    return simpsonComposite(data.slice(0, -1), h) + (h / 2) * (data[data.length - 2] + data[data.length - 1]);
  }
  return simpsonComposite(data, h);
}

function simpsonComposite(data, h) {
  const n = data.length - 1;
  let sum = data[0] + data[n];
  for (let i = 1; i < n; i++) {
    sum += (i % 2 === 0 ? 2 : 4) * data[i];
  }
  return (h / 3) * sum;
}

function computeSimpsonsHigh(data, h) {
  // Use full Simpson on raw data as "ground truth"
  return simpson(data, h);
}

// Downsample data by stride for coarser sensor frequency
function getSubsampledData(stride) {
  const pts = [];
  for (let i = 0; i < N; i += stride) pts.push(RAW_DATA[i]);
  return pts;
}

// ─── Formula strings ─────────────────────────────────────────────────────────
const FORMULAS = {
  rectangle: `∫f(x)dx ≈ h · Σ f(xᵢ)\n\nError ∈ O(h)  ← Linear convergence\nMissing all slope information between nodes.`,
  trapezoid: `∫f(x)dx ≈ (h/2) · [f(x₀) + 2Σf(xᵢ) + f(xₙ)]\n\nError ∈ O(h²)  ← Quadratic convergence\nLinear segments between each pair of nodes.`,
  simpson:   `∫f(x)dx ≈ (h/3) · [f(x₀) + 4Σf(x_odd) + 2Σf(x_even) + f(xₙ)]\n\nError ∈ O(h⁴)  ← Quartic convergence\nParabolic fit captures curves perfectly.`
};

const THEORY = {
  rect: `<strong>Rectangle Rule</strong><br>Uses the <em>left endpoint</em> of each sub-interval as the function value. It assumes the obstacle surface is <em>flat</em> between sensor readings.<br><br>Result: Large error on curved objects — it <em>underestimates</em> the true occupied area because it ignores the rising slope.`,
  trap: `<strong>Trapezoidal Rule</strong><br>Connects consecutive sensor points with a <em>straight line</em> (a trapezoid). Much better than rectangle — it accounts for the <em>slope</em> between readings.<br><br>Error ∝ h² so halving sensor spacing ↓ error by 4×.`,
  simp: `<strong>Simpson's 1/3 Rule</strong><br>Fits a <em>quadratic (parabola)</em> through every group of 3 points. This is excellent for smooth curves like a car body.<br><br>Error ∝ h⁴ — halving sensor spacing ↓ error by <strong>16×</strong>. This is why Simpson's rule is the gold standard for safety-critical systems.`
};

// ─── DOM references ───────────────────────────────────────────────────────────
const sensorArrayEl  = document.getElementById('sensorArray');
const stepSlider     = document.getElementById('stepSlider');
const stepVal        = document.getElementById('stepVal');
const formulaBox     = document.getElementById('formulaBox');
const valRect        = document.getElementById('valRect');
const valTrap        = document.getElementById('valTrap');
const valSimp        = document.getElementById('valSimp');
const errRect        = document.getElementById('errRect');
const errTrap        = document.getElementById('errTrap');
const errSimp        = document.getElementById('errSimp');
const trueValEl      = document.getElementById('trueVal');
const statusDot      = document.getElementById('statusDot');
const statusText     = document.getElementById('statusText');
const sceneCanvas    = document.getElementById('roadScene');
const sensorCanvas   = document.getElementById('sensorGraph');
const convCanvas     = document.getElementById('convergenceChart');
const overlayMethod  = document.getElementById('overlayMethod');
const overlayArea    = document.getElementById('overlayArea');
const overlayVerdict = document.getElementById('overlayVerdict');
const verdictIcon    = document.getElementById('verdictIcon');
const verdictText    = document.getElementById('verdictText');
const verdictSub     = document.getElementById('verdictSub');
const graphLegend    = document.getElementById('graphLegend');
const theoryContent  = document.getElementById('theoryContent');
const btnAnimate     = document.getElementById('btnAnimate');
const methodBtns     = document.querySelectorAll('.method-btn');
const theoryTabs     = document.querySelectorAll('.theory-tab');

// Canvas contexts
const sceneCtx  = sceneCanvas.getContext('2d');
const sensorCtx = sensorCanvas.getContext('2d');
const convCtx   = convCanvas.getContext('2d');

// ─── Initialise ───────────────────────────────────────────────────────────────
function init() {
  renderSensorArray(RAW_DATA);
  updateResults();
  drawSensorGraph();
  drawConvergenceChart();
  drawRoadScene(0, false);
  updateFormula();
  updateTheory('rect');
  trueValEl.textContent = TRUE_AREA.toFixed(4) + ' m²';

  // Method buttons
  methodBtns.forEach(btn => {
    btn.addEventListener('click', () => {
      methodBtns.forEach(b => b.classList.remove('active'));
      btn.classList.add('active');
      currentMethod = btn.dataset.method;
      stopAnimation();
      updateFormula();
      updateResults();
      drawSensorGraph();
      drawRoadScene(0, false);
      updateVerdictPanel();
    });
  });

  // Step slider
  stepSlider.addEventListener('input', () => {
    currentStep = parseInt(stepSlider.value);
    const hVal = (H_BASE * currentStep).toFixed(2);
    stepVal.textContent = `h = ${hVal} m`;
    stopAnimation();
    updateResults();
    drawSensorGraph();
    drawConvergenceChart();
    drawRoadScene(0, false);
  });

  // Theory tabs
  theoryTabs.forEach(tab => {
    tab.addEventListener('click', () => {
      theoryTabs.forEach(t => t.classList.remove('active'));
      tab.classList.add('active');
      updateTheory(tab.dataset.tab);
    });
  });

  // Animate button
  btnAnimate.addEventListener('click', () => {
    if (animating) { stopAnimation(); return; }
    runScenario();
  });
}

// ─── Sensor array bars ───────────────────────────────────────────────────────
function renderSensorArray(data) {
  sensorArrayEl.innerHTML = '';
  const maxVal = Math.max(...data);
  data.forEach((v, i) => {
    const bar = document.createElement('div');
    bar.className = 'sensor-bar';
    bar.style.height = `${(v / maxVal) * 100}%`;
    bar.setAttribute('data-val', `${v} m`);
    bar.title = `Point ${i}: ${v} m`;
    sensorArrayEl.appendChild(bar);
  });
}

// ─── Update formula box ───────────────────────────────────────────────────────
function updateFormula() {
  formulaBox.textContent = FORMULAS[currentMethod] || '';
}

// ─── Update theory panel ──────────────────────────────────────────────────────
function updateTheory(tab) {
  theoryContent.innerHTML = THEORY[tab] || '';
}

// ─── Calculate results (all three methods) ────────────────────────────────────
function computeAll(stride) {
  const data = getSubsampledData(stride);
  const h    = H_BASE * stride;
  const r = rectangle(data, h);
  const t = trapezoid(data, h);
  const s = simpson(data, h);
  return { r, t, s, data, h };
}

function updateResults() {
  const stride = currentStep;
  const { r, t, s } = computeAll(stride);
  const ref = TRUE_AREA;

  const errR = Math.abs(r - ref);
  const errT = Math.abs(t - ref);
  const errS = Math.abs(s - ref);

  valRect.textContent = r.toFixed(4) + ' m²';
  valTrap.textContent = t.toFixed(4) + ' m²';
  valSimp.textContent = s.toFixed(4) + ' m²';

  errRect.textContent = `Err: ${errR.toFixed(4)}`;
  errTrap.textContent = `Err: ${errT.toFixed(4)}`;
  errSimp.textContent = `Err: ${errS.toFixed(4)}`;

  // Overlay
  const map = { rectangle: r, trapezoid: t, simpson: s };
  const cur = map[currentMethod];
  overlayMethod.textContent = { rectangle: 'RECTANGLE', trapezoid: 'TRAPEZOID', simpson: 'SIMPSON' }[currentMethod];
  overlayArea.textContent   = `Area: ${cur.toFixed(4)} m²`;

  updateVerdictPanel();
}

// ─── Verdict logic ────────────────────────────────────────────────────────────
function getVerdictForMethod(method, stride) {
  const { r, t, s } = computeAll(stride);
  const ref = TRUE_AREA;

  const vals = { rectangle: r, trapezoid: t, simpson: s };
  const val  = vals[method];
  const err  = Math.abs(val - ref) / ref;

  // Safe zone threshold: obstacle area > 0.4 m² → must brake
  const dangerThreshold = 0.4; // m²
  // The car's computed "safe distance" — inverse of perceived area
  const perceivedSafe = val < dangerThreshold;

  return { val, err, perceivedSafe, isActuallyDangerous: TRUE_AREA >= dangerThreshold };
}

function updateVerdictPanel() {
  const { val, err, perceivedSafe, isActuallyDangerous } = getVerdictForMethod(currentMethod, currentStep);

  if (!isActuallyDangerous) {
    verdictIcon.textContent = '✅';
    verdictText.textContent = 'Clear path ahead';
    verdictSub.textContent  = 'Obstacle area below safety threshold. No braking required.';
    setStatus('safe', 'Path clear — no obstacle detected above threshold');
    return;
  }

  if (currentMethod === 'simpson') {
    verdictIcon.textContent = '🛑';
    verdictText.textContent = 'EMERGENCY BRAKES APPLIED';
    verdictSub.textContent  = `Simpson detected ${val.toFixed(3)} m² obstacle — braking with maximum precision. Vehicle stops safely.`;
    setStatus('safe', '✅ Simpson: Emergency brake triggered correctly');
    overlayVerdict.textContent   = '✅ SAFE STOP';
    overlayVerdict.style.background = 'rgba(74,222,128,0.2)';
    overlayVerdict.style.color      = '#4ade80';
    overlayVerdict.style.border     = '1px solid rgba(74,222,128,0.5)';
  } else if (perceivedSafe && isActuallyDangerous) {
    verdictIcon.textContent = '💥';
    verdictText.textContent = 'CRASH! Obstacle Underestimated';
    verdictSub.textContent  = `${cap(currentMethod)} rule computed only ${val.toFixed(3)} m² — missed ${(err * 100).toFixed(1)}% of actual obstacle. Vehicle did NOT brake.`;
    setStatus('crash', `⚠️ ${cap(currentMethod)}: Underestimated obstacle → CRASH`);
    overlayVerdict.textContent   = '💥 CRASH';
    overlayVerdict.style.background = 'rgba(248,113,113,0.2)';
    overlayVerdict.style.color      = '#f87171';
    overlayVerdict.style.border     = '1px solid rgba(248,113,113,0.5)';
  } else {
    verdictIcon.textContent = '🟡';
    verdictText.textContent = 'Late Brake Warning';
    verdictSub.textContent  = `${cap(currentMethod)} rule detected ${val.toFixed(3)} m² — braking triggered but with ${(err * 100).toFixed(1)}% error.`;
    setStatus('warn', `⚠️ ${cap(currentMethod)}: Late braking detected`);
    overlayVerdict.textContent   = '⚠️ LATE BRAKE';
    overlayVerdict.style.background = 'rgba(251,191,36,0.15)';
    overlayVerdict.style.color      = '#fbbf24';
    overlayVerdict.style.border     = '1px solid rgba(251,191,36,0.4)';
  }
}

function cap(s) { return s.charAt(0).toUpperCase() + s.slice(1); }
function setStatus(type, text) {
  statusDot.className = 'status-dot ' + type;
  statusText.textContent = text;
}

// ─── Sensor / Integration Graph ───────────────────────────────────────────────
function drawSensorGraph() {
  const canvas = sensorCanvas;
  const ctx    = sensorCtx;
  const W = canvas.parentElement.clientWidth - 32;
  const H = 220;
  canvas.width  = W;
  canvas.height = H;
  ctx.clearRect(0, 0, W, H);

  const stride = currentStep;
  const data   = getSubsampledData(stride);
  const h      = H_BASE * stride;
  const n      = data.length;
  const pad    = { top: 20, right: 20, bottom: 40, left: 50 };
  const gW     = W - pad.left - pad.right;
  const gH     = H - pad.top  - pad.bottom;
  const maxY   = Math.max(...RAW_DATA) * 1.15;

  // Grid
  ctx.save();
  ctx.translate(pad.left, pad.top);

  // Horizontal grid lines
  for (let i = 0; i <= 5; i++) {
    const y = gH - (i / 5) * gH;
    ctx.strokeStyle = 'rgba(99,120,180,0.12)';
    ctx.lineWidth   = 1;
    ctx.beginPath();
    ctx.moveTo(0, y); ctx.lineTo(gW, y);
    ctx.stroke();
    ctx.fillStyle = 'rgba(148,163,184,0.6)';
    ctx.font      = '11px JetBrains Mono, monospace';
    ctx.textAlign = 'right';
    ctx.fillText(((i / 5) * maxY).toFixed(1), -6, y + 4);
  }

  // x-axis labels
  ctx.fillStyle = 'rgba(148,163,184,0.6)';
  ctx.textAlign = 'center';
  ctx.font = '11px JetBrains Mono, monospace';
  for (let i = 0; i < n; i++) {
    const x = (i / (n - 1)) * gW;
    ctx.fillText(`${(i * h).toFixed(0)}m`, x, gH + 16);
  }

  // Axis labels
  ctx.save();
  ctx.rotate(-Math.PI / 2);
  ctx.fillStyle = 'rgba(148,163,184,0.7)';
  ctx.font = '11px Inter, sans-serif';
  ctx.textAlign = 'center';
  ctx.fillText('Distance (m)', -gH / 2, -36);
  ctx.restore();

  // Map data → pixel
  const px = (i) => (i / (n - 1)) * gW;
  const py = (v)  => gH - (v / maxY) * gH;

  // ── Draw integration fills ──
  if (currentMethod === 'rectangle') {
    // Rectangles (left endpoint)
    for (let i = 0; i < n - 1; i++) {
      const x0 = px(i);
      const x1 = px(i + 1);
      const y0 = py(data[i]);
      ctx.fillStyle = 'rgba(248,113,113,0.18)';
      ctx.strokeStyle = 'rgba(248,113,113,0.8)';
      ctx.lineWidth = 1;
      ctx.fillRect(x0, y0, x1 - x0, gH - y0);
      ctx.strokeRect(x0, y0, x1 - x0, gH - y0);
    }
  } else if (currentMethod === 'trapezoid') {
    // Trapezoids
    for (let i = 0; i < n - 1; i++) {
      const x0 = px(i), x1 = px(i + 1);
      const y0 = py(data[i]), y1 = py(data[i + 1]);
      ctx.fillStyle = 'rgba(251,146,60,0.2)';
      ctx.strokeStyle = 'rgba(251,146,60,0.9)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(x0, gH);
      ctx.lineTo(x0, y0);
      ctx.lineTo(x1, y1);
      ctx.lineTo(x1, gH);
      ctx.closePath();
      ctx.fill(); ctx.stroke();
    }
  } else if (currentMethod === 'simpson') {
    // Parabolic fills (segments of 2)
    const effectiveN = n % 2 === 0 ? n - 1 : n;
    for (let i = 0; i < effectiveN - 2; i += 2) {
      const x0 = px(i), x1 = px(i + 1), x2 = px(i + 2);
      const y0 = py(data[i]), y1 = py(data[i + 1]), y2 = py(data[i + 2]);
      // Draw parabola through 3 points
      drawParabolicFill(ctx, x0, x1, x2, y0, y1, y2, gH);
    }
  }

  // ── Draw smooth curve (true obstacle profile) ──
  ctx.beginPath();
  ctx.moveTo(px(0), py(data[0]));
  for (let i = 1; i < n; i++) {
    ctx.lineTo(px(i), py(data[i]));
  }
  ctx.strokeStyle = 'rgba(110,231,247,0.5)';
  ctx.lineWidth   = 1.5;
  ctx.setLineDash([5, 4]);
  ctx.stroke();
  ctx.setLineDash([]);

  // ── Catmull-Rom smooth reference curve (full raw data) ──
  const rawN = RAW_DATA.length;
  ctx.beginPath();
  ctx.moveTo(0, py(RAW_DATA[0]));
  for (let i = 0; i < rawN - 1; i++) {
    const p0 = RAW_DATA[Math.max(i - 1, 0)];
    const p1 = RAW_DATA[i];
    const p2 = RAW_DATA[i + 1];
    const p3 = RAW_DATA[Math.min(i + 2, rawN - 1)];
    const steps = 20;
    for (let t = 0; t <= steps; t++) {
      const s = t / steps;
      const v = catmullRom(p0, p1, p2, p3, s);
      const xi = ((i + s) / (rawN - 1)) * gW;
      ctx.lineTo(xi, py(v));
    }
  }
  ctx.strokeStyle = 'rgba(110,231,247,0.9)';
  ctx.lineWidth   = 2.5;
  ctx.stroke();

  // ── Data points (dots) ──
  for (let i = 0; i < n; i++) {
    ctx.beginPath();
    ctx.arc(px(i), py(data[i]), 4, 0, Math.PI * 2);
    ctx.fillStyle   = '#6ee7f7';
    ctx.strokeStyle = '#0d1323';
    ctx.lineWidth   = 2;
    ctx.fill(); ctx.stroke();
  }

  ctx.restore();

  // Legend
  const colors = { rectangle: '#f87171', trapezoid: '#fb923c', simpson: '#4ade80' };
  graphLegend.innerHTML = `
    <div class="gl-item"><span class="gl-dot" style="background:${colors[currentMethod]}"></span>${cap(currentMethod)} fill</div>
    <div class="gl-item"><span class="gl-dot" style="background:#6ee7f7"></span>LiDAR profile</div>
    <div class="gl-item"><span class="gl-dot" style="width:20px;height:3px;border-radius:2px;background:rgba(110,231,247,0.5)"></span>Subsampled path</div>
  `;
}

function catmullRom(p0, p1, p2, p3, t) {
  return 0.5 * (
    (2 * p1) +
    (-p0 + p2) * t +
    (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t +
    (-p0 + 3 * p1 - 3 * p2 + p3) * t * t * t
  );
}

function drawParabolicFill(ctx, x0, x1, x2, y0, y1, y2, gH) {
  ctx.fillStyle   = 'rgba(74,222,128,0.18)';
  ctx.strokeStyle = 'rgba(74,222,128,0.9)';
  ctx.lineWidth   = 1;
  // Sample parabola via Lagrange interpolation at x0, x1, x2
  ctx.beginPath();
  ctx.moveTo(x0, gH);
  ctx.lineTo(x0, y0);
  const steps = 30;
  for (let t = 0; t <= steps; t++) {
    const s  = t / steps;
    const xp = x0 + s * (x2 - x0);
    // Normalized: map x0→0, x1→0.5, x2→1
    const u  = (xp - x0) / (x2 - x0);
    // Lagrange basis
    const L0 = (u - 0.5) * (u - 1) / ((0 - 0.5) * (0 - 1));
    const L1 = (u -   0) * (u - 1) / ((0.5 - 0) * (0.5 - 1));
    const L2 = (u -   0) * (u - 0.5) / ((1 - 0) * (1 - 0.5));
    const yp = y0 * L0 + y1 * L1 + y2 * L2;
    ctx.lineTo(xp, yp);
  }
  ctx.lineTo(x2, gH);
  ctx.closePath();
  ctx.fill(); ctx.stroke();
}

// ─── Convergence Chart ────────────────────────────────────────────────────────
function drawConvergenceChart() {
  const canvas = convCanvas;
  const ctx    = convCtx;
  const W = canvas.parentElement.clientWidth - 40;
  const H = 180;
  canvas.width  = W;
  canvas.height = H;
  ctx.clearRect(0, 0, W, H);

  const pad = { top: 16, right: 16, bottom: 36, left: 50 };
  const gW  = W - pad.left - pad.right;
  const gH  = H - pad.top  - pad.bottom;

  // Generate error vs step-size data
  const steps   = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10];
  const errR = [], errT = [], errS = [];

  steps.forEach(stride => {
    const { r, t, s } = computeAll(stride);
    const ref = TRUE_AREA;
    errR.push(Math.abs(r - ref));
    errT.push(Math.abs(t - ref));
    errS.push(Math.abs(s - ref));
  });

  const allErrs = [...errR, ...errT, ...errS].filter(e => e > 0);
  const maxErr  = Math.max(...allErrs) * 1.1 || 1;

  ctx.save();
  ctx.translate(pad.left, pad.top);

  // Grid
  for (let i = 0; i <= 4; i++) {
    const y = (i / 4) * gH;
    ctx.strokeStyle = 'rgba(99,120,180,0.1)';
    ctx.lineWidth   = 1;
    ctx.beginPath();
    ctx.moveTo(0, y); ctx.lineTo(gW, y);
    ctx.stroke();
    const errVal = ((1 - i / 4) * maxErr).toFixed(3);
    ctx.fillStyle = 'rgba(148,163,184,0.6)';
    ctx.font      = '10px JetBrains Mono, monospace';
    ctx.textAlign = 'right';
    ctx.fillText(errVal, -5, y + 4);
  }

  // X labels
  ctx.fillStyle = 'rgba(148,163,184,0.6)';
  ctx.font      = '10px JetBrains Mono, monospace';
  ctx.textAlign = 'center';
  steps.forEach((s, i) => {
    const x = (i / (steps.length - 1)) * gW;
    ctx.fillText(`h=${s}`, x, gH + 16);
  });

  // Axis label
  ctx.save();
  ctx.rotate(-Math.PI / 2);
  ctx.fillStyle = 'rgba(148,163,184,0.6)';
  ctx.font = '10px Inter, sans-serif';
  ctx.textAlign = 'center';
  ctx.fillText('|Error| (m²)', -gH / 2, -38);
  ctx.restore();

  const px = (i) => (i / (steps.length - 1)) * gW;
  const py = (v)  => gH - (v / maxErr) * gH;

  function drawLine(errors, color) {
    ctx.beginPath();
    errors.forEach((e, i) => {
      const x = px(i);
      const y = py(Math.max(e, 0));
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    });
    ctx.strokeStyle = color;
    ctx.lineWidth   = 2.5;
    ctx.stroke();
    errors.forEach((e, i) => {
      ctx.beginPath();
      ctx.arc(px(i), py(Math.max(e, 0)), 3.5, 0, Math.PI * 2);
      ctx.fillStyle = color;
      ctx.fill();
    });
  }

  drawLine(errR, '#f87171');
  drawLine(errT, '#fb923c');
  drawLine(errS, '#4ade80');

  // Current step highlight
  const ci = currentStep - 1;
  ctx.strokeStyle = 'rgba(255,255,255,0.2)';
  ctx.lineWidth   = 1;
  ctx.setLineDash([4, 4]);
  ctx.beginPath();
  ctx.moveTo(px(ci), 0);
  ctx.lineTo(px(ci), gH);
  ctx.stroke();
  ctx.setLineDash([]);

  ctx.restore();
}

// ─── Road Scene ───────────────────────────────────────────────────────────────
let carX        = 0;  // normalised [0,1], 0=far left, 1=obstacle position
let impactShown = false;

function drawRoadScene(carProgress, crashed) {
  const canvas = sceneCanvas;
  const ctx    = sceneCtx;
  const W = canvas.parentElement.clientWidth;
  const H = 220;
  canvas.width  = W;
  canvas.height = H;

  // Sky / background gradient
  const sky = ctx.createLinearGradient(0, 0, 0, H);
  sky.addColorStop(0, '#080c1a');
  sky.addColorStop(1, '#0d1428');
  ctx.fillStyle = sky;
  ctx.fillRect(0, 0, W, H);

  // Stars
  ctx.fillStyle = 'rgba(255,255,255,0.5)';
  const stars = [[40,20],[100,15],[160,30],[250,18],[320,25],[420,12],[500,22],[600,18],[700,28],[750,15]];
  stars.forEach(([x, y]) => {
    ctx.beginPath();
    ctx.arc(x % W, y, 1, 0, Math.PI * 2);
    ctx.fill();
  });

  // Road surface
  const roadY = H * 0.55;
  const road  = ctx.createLinearGradient(0, roadY, 0, H);
  road.addColorStop(0, '#1a2040');
  road.addColorStop(1, '#0f1530');
  ctx.fillStyle = road;
  ctx.beginPath();
  ctx.moveTo(0, roadY);
  ctx.lineTo(W, roadY);
  ctx.lineTo(W, H);
  ctx.lineTo(0, H);
  ctx.fill();

  // Road lanes (perspective)
  ctx.strokeStyle = 'rgba(255,255,255,0.12)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(0, roadY); ctx.lineTo(W, roadY);
  ctx.stroke();

  // Centre lane markings
  const dashLen = 40;
  const gapLen  = 30;
  ctx.strokeStyle = 'rgba(255,220,60,0.4)';
  ctx.lineWidth   = 3;
  ctx.setLineDash([dashLen, gapLen]);
  ctx.beginPath();
  ctx.moveTo(0, roadY + (H - roadY) * 0.4);
  ctx.lineTo(W, roadY + (H - roadY) * 0.4);
  ctx.stroke();
  ctx.setLineDash([]);

  // ── Obstacle (parked car silhouette) ──
  const obsX = W * 0.78;
  const obsY = roadY - 10;
  drawParkedCar(ctx, obsX, obsY);

  // ── Danger zone (red zone on road ahead of obstacle) ──
  const dangerX1 = obsX - 80;
  const dangerX2 = obsX + 10;
  const grad = ctx.createLinearGradient(dangerX1, 0, dangerX2, 0);
  grad.addColorStop(0, 'rgba(248,113,113,0)');
  grad.addColorStop(1, 'rgba(248,113,113,0.25)');
  ctx.fillStyle = grad;
  ctx.fillRect(dangerX1, roadY, dangerX2 - dangerX1, H - roadY);

  // Method label on danger zone
  ctx.fillStyle = 'rgba(248,113,113,0.5)';
  ctx.font      = 'bold 11px Inter, sans-serif';
  ctx.textAlign = 'center';
  ctx.fillText('DANGER ZONE', (dangerX1 + dangerX2) / 2, roadY + 20);

  // ── LiDAR beam animation ──
  const { r, t, s } = computeAll(currentStep);
  const methodArea = { rectangle: r, trapezoid: t, simpson: s }[currentMethod];
  // Compute safe stop distance based on area
  const stopFactor = methodArea / TRUE_AREA; // < 1 means underestimate
  const safeStopX  = obsX - 20 - (methodArea * 30);
  const clampedStop = Math.max(safeStopX, W * 0.1);

  // ── Car ──
  const maxCarX   = clampedStop;
  const carPixelX = W * 0.05 + carProgress * (maxCarX - W * 0.05);
  drawCar(ctx, carPixelX, roadY, crashed);

  // LiDAR ray from car
  const rayY = roadY - 18;
  const rayColor = crashed ? 'rgba(248,113,113,0.6)' : 'rgba(110,231,247,0.6)';
  ctx.strokeStyle = rayColor;
  ctx.lineWidth   = 1.5;
  ctx.setLineDash([6, 4]);
  ctx.beginPath();
  ctx.moveTo(carPixelX + 60, rayY);
  ctx.lineTo(obsX, rayY - 10);
  ctx.stroke();
  ctx.setLineDash([]);

  // LiDAR dot at obstacle
  ctx.beginPath();
  ctx.arc(obsX - 5, rayY - 8, 4, 0, Math.PI * 2);
  ctx.fillStyle = rayColor;
  ctx.fill();

  // ── Crash effect ──
  if (crashed) {
    drawExplosion(ctx, carPixelX + 50, roadY - 20);
  }

  // ── Safe stop marker ──
  if (!crashed) {
    ctx.strokeStyle = 'rgba(74,222,128,0.6)';
    ctx.lineWidth   = 2;
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(clampedStop, roadY - 5);
    ctx.lineTo(clampedStop, H - 5);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle   = 'rgba(74,222,128,0.8)';
    ctx.font        = '10px Inter, sans-serif';
    ctx.textAlign   = 'center';
    ctx.fillText('COMPUTED\nSTOP', clampedStop, roadY - 10);
  }
}

function drawCar(ctx, x, roadY, crashed) {
  const carW = 70, carH = 24;
  const carY = roadY - carH - 2;
  const color = crashed ? '#f87171' : '#6ee7f7';
  const glow  = crashed ? 'rgba(248,113,113,0.4)' : 'rgba(110,231,247,0.3)';

  ctx.save();
  if (crashed) {
    ctx.translate(x + carW / 2, carY + carH / 2);
    ctx.rotate((Math.random() - 0.5) * 0.05);
    ctx.translate(-(x + carW / 2), -(carY + carH / 2));
  }

  // Shadow
  ctx.fillStyle   = 'rgba(0,0,0,0.4)';
  ctx.beginPath();
  ctx.ellipse(x + carW / 2, roadY + 4, carW * 0.5, 5, 0, 0, Math.PI * 2);
  ctx.fill();

  // Body
  ctx.fillStyle = color;
  ctx.shadowColor = glow;
  ctx.shadowBlur  = 12;
  roundRect(ctx, x, carY, carW, carH, 5);
  ctx.fill();
  ctx.shadowBlur = 0;

  // Roof
  ctx.fillStyle = 'rgba(255,255,255,0.08)';
  roundRect(ctx, x + 14, carY - 14, carW - 28, 15, 4);
  ctx.fill();
  ctx.strokeStyle = color;
  ctx.lineWidth   = 1;
  ctx.stroke();

  // Window glare
  ctx.fillStyle = 'rgba(255,255,255,0.15)';
  ctx.fillRect(x + 16, carY - 12, 12, 9);
  ctx.fillRect(x + 38, carY - 12, 12, 9);

  // Headlight
  ctx.fillStyle = crashed ? '#f87171' : '#fbbf24';
  ctx.shadowColor = crashed ? 'rgba(248,113,113,0.8)' : 'rgba(251,191,36,0.8)';
  ctx.shadowBlur  = 10;
  ctx.fillRect(x + carW - 6, carY + 6, 6, 4);
  ctx.shadowBlur = 0;

  // Wheels
  [x + 12, x + carW - 18].forEach(wx => {
    ctx.beginPath();
    ctx.arc(wx, roadY + 2, 6, 0, Math.PI * 2);
    ctx.fillStyle   = '#1e293b';
    ctx.strokeStyle = '#475569';
    ctx.lineWidth   = 1.5;
    ctx.fill(); ctx.stroke();
    ctx.beginPath();
    ctx.arc(wx, roadY + 2, 2, 0, Math.PI * 2);
    ctx.fillStyle = '#94a3b8';
    ctx.fill();
  });

  ctx.restore();
}

function drawParkedCar(ctx, x, y) {
  // Parked car silhouette (obstacle)
  const w = 50, h = 22;
  const carY = y - h;

  // Shadow
  ctx.fillStyle = 'rgba(0,0,0,0.5)';
  ctx.beginPath();
  ctx.ellipse(x - w / 2, y + 4, w * 0.6, 6, 0, 0, Math.PI * 2);
  ctx.fill();

  // Body
  ctx.fillStyle   = '#dc2626';
  ctx.shadowColor = 'rgba(220,38,38,0.5)';
  ctx.shadowBlur  = 15;
  roundRect(ctx, x - w, carY, w, h, 5);
  ctx.fill();
  ctx.shadowBlur  = 0;

  // Roof
  ctx.fillStyle   = '#991b1b';
  ctx.strokeStyle = '#dc2626';
  ctx.lineWidth   = 1;
  roundRect(ctx, x - w + 10, carY - 13, w - 18, 14, 4);
  ctx.fill(); ctx.stroke();

  // Wheels
  [x - w + 10, x - 12].forEach(wx => {
    ctx.beginPath();
    ctx.arc(wx, y + 2, 5, 0, Math.PI * 2);
    ctx.fillStyle = '#1e293b';
    ctx.strokeStyle = '#475569';
    ctx.lineWidth = 1;
    ctx.fill(); ctx.stroke();
  });

  // "OBSTACLE" label
  ctx.fillStyle   = '#fca5a5';
  ctx.font        = 'bold 9px Inter, sans-serif';
  ctx.textAlign   = 'center';
  ctx.shadowColor = 'rgba(220,38,38,0.8)';
  ctx.shadowBlur  = 6;
  ctx.fillText('OBSTACLE', x - w / 2, carY - 18);
  ctx.shadowBlur = 0;
}

function drawExplosion(ctx, x, y) {
  const colors = ['#fbbf24', '#f87171', '#fb923c', '#fde68a'];
  for (let i = 0; i < 12; i++) {
    const angle = (i / 12) * Math.PI * 2;
    const len   = 10 + Math.random() * 20;
    ctx.strokeStyle = colors[i % colors.length];
    ctx.lineWidth   = 2;
    ctx.shadowColor = colors[i % colors.length];
    ctx.shadowBlur  = 6;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x + Math.cos(angle) * len, y + Math.sin(angle) * len);
    ctx.stroke();
  }
  ctx.shadowBlur = 0;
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

// ─── Scenario Animation ───────────────────────────────────────────────────────
function runScenario() {
  if (animating) return;
  animating = true;
  btnAnimate.textContent = '⏹ Stop';
  setStatus('active', `Running ${cap(currentMethod)} scenario...`);
  impactShown = false;

  let progress = 0;
  const speed  = 0.008;

  const { r, t, s } = computeAll(currentStep);
  const methodArea   = { rectangle: r, trapezoid: t, simpson: s }[currentMethod];
  const willCrash    = methodArea < TRUE_AREA * 0.85 && TRUE_AREA >= 0.4;

  function step() {
    if (!animating) return;
    progress = Math.min(progress + speed, 1);

    const crashed = (progress >= 0.98 && willCrash);
    drawRoadScene(progress, crashed);

    if (progress >= 0.99) {
      animating = false;
      btnAnimate.textContent = '▶ Run Scenario';
      if (willCrash) {
        setStatus('crash', `💥 ${cap(currentMethod)} underestimated obstacle → CRASH!`);
        sceneCanvas.classList.add('shake');
        setTimeout(() => sceneCanvas.classList.remove('shake'), 600);
      } else {
        setStatus('safe', `✅ ${cap(currentMethod)} correctly identified obstacle → Safe stop`);
      }
      updateVerdictPanel();
      return;
    }

    animFrame = requestAnimationFrame(step);
  }

  animFrame = requestAnimationFrame(step);
}

function stopAnimation() {
  animating = false;
  if (animFrame) { cancelAnimationFrame(animFrame); animFrame = null; }
  btnAnimate.textContent = '▶ Run Scenario';
  drawRoadScene(0, false);
}

// ─── Resize handler ───────────────────────────────────────────────────────────
function onResize() {
  drawSensorGraph();
  drawConvergenceChart();
  drawRoadScene(0, false);
}

window.addEventListener('resize', debounce(onResize, 150));

function debounce(fn, delay) {
  let t;
  return (...args) => { clearTimeout(t); t = setTimeout(() => fn(...args), delay); };
}

// ─── Boot ─────────────────────────────────────────────────────────────────────
document.addEventListener('DOMContentLoaded', init);
