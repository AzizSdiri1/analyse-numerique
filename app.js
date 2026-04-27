/**
 * MAGI SYSTEM - BALTHASAR-2
 * MODULE: NUMERICAL INTEGRATION (QUADRATURE)
 * SCENARIO: AUTONOMOUS SAFETY BRAKING
 *
 * PHYSICS MODEL:
 *   The car's sensor reads a discrete obstacle profile f(x).
 *   The "danger score" = integral of f(x) over [0, L].
 *   A higher score → car detects a bigger obstacle → brakes harder.
 *
 *   The EXACT integral gives the true danger score D_exact.
 *   Each method gives D_method (with error).
 *
 *   Required stopping distance: s = v² / (2 * k * D)
 *   where k is a proportionality constant.
 *
 *   If D_method < D_exact  → car underestimates danger → brakes too late → CRASH
 *   If D_method > D_exact  → car overestimates danger → brakes too early → stops far
 *   If D_method ≈ D_exact  → perfect stop
 *
 *   Rectangle (left) underestimates an increasing curve → tends to crash.
 *   Trapeze is close but slightly off.
 *   Simpson is exact for polynomials up to degree 3 → perfect stop.
 */

// ─── STATE ────────────────────────────────────────────────────────────────────
const state = {
  method: 'rectangle',
  h: 1.0,
  speed: 25,
  running: false,
  crashed: false,

  // Physics (all in "world units" = pixels on canvas)
  carX: 0,          // left edge of car
  carVel: 0,        // pixels per frame
  isBraking: false,
  brakeDecel: 0,    // pixels/frame² applied once braking starts

  // Tilt spring
  carTilt: 0,
  carTiltVel: 0,
  reboundSet: false,

  // Integration results (set on Run)
  results: null,    // { rect, trap, simp, exact }
  activeArea: 0,    // the area used by the chosen method
  exactArea: 0,

  dataPoints: [],
};

// ─── CONSTANTS ────────────────────────────────────────────────────────────────
const CAR_W   = 80;
const CAR_H   = 30;
const OBS_X   = 560;   // obstacle left edge (pixels)
const ROAD_Y  = 180;   // road surface y
const START_X = 30;    // car start x

// k: converts danger-score to deceleration (pixels/frame² per unit area)
// Tuned so that Simpson stops the car with ~20px gap at default settings.
const K_BRAKE = 0.0012;

const COLORS = {
  accent: '#ff6600', accent2: '#ff3300',
  green:  '#00ff88', blue: '#0088ff',
  red:    '#ff2200', yellow: '#ffcc00',
  dim:    '#664422', bg2: '#0d0d15',
  text:   '#ffcc99', white: '#ffe8cc',
};

// ─── CANVAS CONTEXTS (initialized in init() after DOM ready) ─────────────────
let simCtx, lidarCtx, errorCtx;

// ─── OBSTACLE PROFILES ────────────────────────────────────────────────────────
const PROFILES = {
  car: {
    // Smooth bell curve — a parked car silhouette
    fn: x => 1.5 * Math.exp(-0.5 * Math.pow((x - 5) / 2, 2)) * 8 + 0.5,
    label: 'Voiture garée',
  },
  wall: {
    // Flat top — a wall (Rectangle is actually decent here, Simpson still wins)
    fn: x => x >= 1 && x <= 9 ? 6.0 : 0.3,
    label: 'Mur béton',
  },
  pedestrian: {
    // Narrow spike — a pedestrian (Rectangle badly misses the peak)
    fn: x => 4 * Math.exp(-Math.pow(x - 5, 2)) + 0.2,
    label: 'Piéton',
  },
};

function getProfile() {
  return PROFILES[document.getElementById('obstacle-select').value] || PROFILES.car;
}

// ─── SENSOR DATA GENERATION ───────────────────────────────────────────────────
function generateSensorData() {
  const h    = state.h;
  const n    = Math.round(10 / h);
  const prof = getProfile();
  const pts  = [];
  for (let i = 0; i <= n; i++) {
    const x     = i * h;
    const noise = (Math.random() - 0.5) * 0.08;
    pts.push({ x, y: Math.max(0, prof.fn(x) + noise) });
  }
  state.dataPoints = pts;
  renderSensorGrid();
}

function renderSensorGrid() {
  const grid = document.getElementById('sensor-data');
  grid.innerHTML = '';
  state.dataPoints.slice(0, 15).forEach(p => {
    const cell = document.createElement('div');
    cell.className = 'sensor-cell' + (p.y > 6 ? ' high' : p.y > 3 ? ' mid' : '');
    cell.textContent = p.y.toFixed(2);
    grid.appendChild(cell);
  });
}

// ─── INTEGRATION METHODS ──────────────────────────────────────────────────────
function integrate() {
  const pts = state.dataPoints;
  const h   = state.h;
  const y   = pts.map(p => p.y);
  const n   = y.length - 1;

  // Left Rectangle
  let rect = 0;
  for (let i = 0; i < n; i++) rect += y[i] * h;

  // Trapeze
  let trap = 0;
  for (let i = 0; i < n; i++) trap += (y[i] + y[i + 1]) / 2 * h;

  // Simpson (composite, handles odd n gracefully)
  let simp = 0;
  if (n >= 2) {
    const m = n % 2 === 0 ? n : n - 1; // largest even sub-interval count
    let s = y[0] + y[m];
    for (let i = 1; i < m; i++) s += (i % 2 === 1 ? 4 : 2) * y[i];
    simp = (h / 3) * s;
    if (n % 2 !== 0) simp += (y[n - 1] + y[n]) / 2 * h; // last odd interval via trapeze
  } else {
    simp = trap;
  }

  // High-resolution "exact" reference (1000 sub-intervals, no noise)
  const prof = getProfile();
  let exact = 0;
  const fine = 1000;
  const fh   = 10 / fine;
  for (let i = 0; i < fine; i++) exact += prof.fn(i * fh + fh / 2) * fh; // midpoint for accuracy

  return { rect, trap, simp, exact };
}

// ─── PHYSICS SETUP ────────────────────────────────────────────────────────────
/**
 * Stopping distance formula (kinematics):
 *   v² = 2 * a * s  →  s = v² / (2a)
 *
 * Braking deceleration is proportional to the danger score:
 *   a = K_BRAKE * D
 *
 * So:  s = v² / (2 * K_BRAKE * D)
 *
 * The car starts braking when it is exactly `s` pixels away from the obstacle.
 * If D_method < D_exact → s_method > s_exact → car starts braking too late → CRASH.
 * If D_method > D_exact → s_method < s_exact → car stops too early.
 */
function computePhysics(results) {
  const vel = state.speed * 0.6; // scale input speed to px/frame

  const areaForMethod = {
    rectangle: results.rect,
    trapeze:   results.trap,
    simpson:   results.simp,
  };

  // For "all" mode we run the animation with Simpson (best) but show all results
  const D = state.method === 'all'
    ? results.simp
    : areaForMethod[state.method];

  const decel        = K_BRAKE * D;          // px/frame²
  const stopDist     = (vel * vel) / (2 * decel); // px needed to stop from vel

  // The car starts braking when its front is `stopDist` away from the obstacle
  const brakeStartX  = OBS_X - stopDist - CAR_W;

  return { vel, decel, brakeStartX, D, stopDist };
}

// ─── UI: RESULTS PANEL ────────────────────────────────────────────────────────
function updateResults(results) {
  const entries = [
    { id: 'res-rectangle', val: results.rect,  key: 'rect',  cls: 'rect' },
    { id: 'res-trapeze',   val: results.trap,  key: 'trap',  cls: 'trap' },
    { id: 'res-simpson',   val: results.simp,  key: 'simp',  cls: 'simp' },
  ];

  entries.forEach(({ id, val, cls }) => {
    const card      = document.getElementById(id);
    const errAbs    = Math.abs(val - results.exact);
    const errPct    = (errAbs / results.exact) * 100;

    card.querySelector('.res-area').textContent  = `${val.toFixed(4)} m²`;
    card.querySelector('.res-error').textContent = `Erreur: ${errPct.toFixed(3)}%`;

    const vEl = card.querySelector('.res-verdict');
    // Compute what stopping distance this method gives
    const vel      = state.speed * 0.6;
    const decel    = K_BRAKE * val;
    const stopDist = (vel * vel) / (2 * decel);
    const gap      = (OBS_X - CAR_W) - (START_X + stopDist); // positive = stops before obstacle

    if (gap < -5) {
      vEl.textContent  = `⚠ COLLISION (${Math.abs(gap).toFixed(0)}px trop loin)`;
      vEl.className    = 'res-verdict verdict-crash';
    } else if (gap < 20) {
      vEl.textContent  = `△ ARRÊT LIMITE (+${gap.toFixed(0)}px)`;
      vEl.className    = 'res-verdict verdict-ok';
    } else {
      vEl.textContent  = `✓ ARRÊT SÛR (+${gap.toFixed(0)}px)`;
      vEl.className    = 'res-verdict verdict-safe';
    }

    const active = state.method === cls.replace('rect','rectangle').replace('trap','trapeze').replace('simp','simpson')
                || state.method === 'all';
    card.className = `result-card${active ? ` ${cls}-active` : ''}`;
  });

  // Formula + degree
  const formulaEl = document.getElementById('formula-display');
  const degreeEl  = document.getElementById('degree-badge');
  const fmap = {
    rectangle: ["∫ f(x)dx ≈ h · Σ f(xᵢ)\n(Rectangle gauche — degré 0)\nErreur ∝ O(h)", "DEGRÉ D'EXACTITUDE: 0"],
    trapeze:   ["∫ f(x)dx ≈ (h/2)[f(x₀)+2Σf(xᵢ)+f(xₙ)]\n(Trapèze — degré 1)\nErreur ∝ O(h²)", "DEGRÉ D'EXACTITUDE: 1"],
    simpson:   ["∫ f(x)dx ≈ (h/3)[f(x₀)+4Σf(x₂ᵢ₋₁)+2Σf(x₂ᵢ)+f(xₙ)]\n(Simpson — degré 3)\nErreur ∝ O(h⁴)", "DEGRÉ D'EXACTITUDE: 3"],
    all:       ["Analyse comparative:\nRect O(h) | Trap O(h²) | Simp O(h⁴)", "COMPARAISON ACTIVE"],
  };
  const [formula, degree] = fmap[state.method] || fmap.all;
  formulaEl.textContent = formula;
  degreeEl.textContent  = degree;
}

// ─── RENDERING: SIMULATION CANVAS ─────────────────────────────────────────────
function drawSimulation() {
  const W = simCtx.canvas.width;
  const H = simCtx.canvas.height;
  simCtx.clearRect(0, 0, W, H);

  // ── Background grid ──
  simCtx.strokeStyle = 'rgba(102,68,34,0.15)';
  simCtx.lineWidth = 1;
  for (let x = 0; x < W; x += 40) {
    simCtx.beginPath(); simCtx.moveTo(x, 0); simCtx.lineTo(x, H); simCtx.stroke();
  }

  // ── Road ──
  simCtx.strokeStyle = COLORS.dim;
  simCtx.lineWidth = 1;
  simCtx.beginPath(); simCtx.moveTo(0, ROAD_Y); simCtx.lineTo(W, ROAD_Y); simCtx.stroke();

  // Dashed center line
  simCtx.setLineDash([20, 10]);
  simCtx.strokeStyle = 'rgba(102,68,34,0.4)';
  simCtx.beginPath(); simCtx.moveTo(0, ROAD_Y - 20); simCtx.lineTo(W, ROAD_Y - 20); simCtx.stroke();
  simCtx.setLineDash([]);

  // ── Brake-start indicator (where the car SHOULD start braking) ──
  if (state.physics) {
    const bx = state.physics.brakeStartX + CAR_W; // front of car at brake point
    simCtx.strokeStyle = 'rgba(255,204,0,0.4)';
    simCtx.lineWidth = 1;
    simCtx.setLineDash([4, 4]);
    simCtx.beginPath(); simCtx.moveTo(bx, 0); simCtx.lineTo(bx, H); simCtx.stroke();
    simCtx.setLineDash([]);
    simCtx.fillStyle = 'rgba(255,204,0,0.6)';
    simCtx.font = '9px Share Tech Mono';
    simCtx.fillText('BRAKE', bx + 3, 12);
  }

  // ── Obstacle (parked car / wall) ──
  const obsColor = state.crashed ? COLORS.red : '#cc3300';
  // Body
  simCtx.fillStyle = 'rgba(204,51,0,0.15)';
  simCtx.fillRect(OBS_X, ROAD_Y - 60, 80, 60);
  simCtx.strokeStyle = obsColor;
  simCtx.lineWidth = 2;
  simCtx.strokeRect(OBS_X, ROAD_Y - 60, 80, 60);
  // Roof
  simCtx.beginPath();
  simCtx.moveTo(OBS_X + 10, ROAD_Y - 60);
  simCtx.lineTo(OBS_X + 20, ROAD_Y - 85);
  simCtx.lineTo(OBS_X + 60, ROAD_Y - 85);
  simCtx.lineTo(OBS_X + 70, ROAD_Y - 60);
  simCtx.strokeStyle = obsColor;
  simCtx.stroke();
  // Wheels
  [OBS_X + 15, OBS_X + 55].forEach(wx => {
    simCtx.beginPath();
    simCtx.arc(wx, ROAD_Y, 8, 0, Math.PI * 2);
    simCtx.fillStyle = '#1a1a1a';
    simCtx.fill();
    simCtx.strokeStyle = obsColor;
    simCtx.lineWidth = 1.5;
    simCtx.stroke();
  });
  // Label
  simCtx.fillStyle = obsColor;
  simCtx.font = '9px Share Tech Mono';
  simCtx.textAlign = 'center';
  simCtx.fillText('TARGET', OBS_X + 40, ROAD_Y - 92);
  simCtx.textAlign = 'left';

  // ── Sensor beam ──
  if (state.running && !state.isBraking) {
    const carFrontX = state.carX + CAR_W;
    const carMidY   = ROAD_Y - CAR_H / 2;
    simCtx.setLineDash([4, 6]);
    simCtx.strokeStyle = COLORS.blue;
    simCtx.lineWidth = 1;
    simCtx.globalAlpha = 0.6;
    simCtx.beginPath();
    simCtx.moveTo(carFrontX, carMidY);
    simCtx.lineTo(OBS_X, ROAD_Y - 30);
    simCtx.stroke();
    simCtx.globalAlpha = 1;
    simCtx.setLineDash([]);
  }

  // ── Car ──
  const cx = state.carX;
  const cy = ROAD_Y - CAR_H;

  // Shadow
  simCtx.fillStyle = 'rgba(0,0,0,0.4)';
  simCtx.fillRect(cx + 4, ROAD_Y - 4, CAR_W - 8, 8);

  simCtx.save();
  simCtx.translate(cx + CAR_W / 2, ROAD_Y);
  simCtx.rotate(state.carTilt);
  simCtx.translate(-(cx + CAR_W / 2), -ROAD_Y);

  const bodyColor = state.crashed ? COLORS.red : COLORS.accent;

  // Car body
  simCtx.fillStyle = 'rgba(255,102,0,0.08)';
  simCtx.fillRect(cx, cy, CAR_W, CAR_H);
  simCtx.strokeStyle = bodyColor;
  simCtx.lineWidth = 2;
  simCtx.strokeRect(cx, cy, CAR_W, CAR_H);

  // Roof
  simCtx.beginPath();
  simCtx.moveTo(cx + 12, cy);
  simCtx.lineTo(cx + 18, cy - 18);
  simCtx.lineTo(cx + 62, cy - 18);
  simCtx.lineTo(cx + 68, cy);
  simCtx.strokeStyle = bodyColor;
  simCtx.lineWidth = 1.5;
  simCtx.stroke();

  // Windshield
  simCtx.fillStyle = 'rgba(0,136,255,0.15)';
  simCtx.beginPath();
  simCtx.moveTo(cx + 19, cy - 17);
  simCtx.lineTo(cx + 61, cy - 17);
  simCtx.lineTo(cx + 67, cy);
  simCtx.lineTo(cx + 13, cy);
  simCtx.fill();

  // Wheels
  [cx + 15, cx + 60].forEach(wx => {
    simCtx.beginPath();
    simCtx.arc(wx, ROAD_Y, 9, 0, Math.PI * 2);
    simCtx.fillStyle = '#111';
    simCtx.fill();
    simCtx.strokeStyle = bodyColor;
    simCtx.lineWidth = 1.5;
    simCtx.stroke();
    // Rim
    simCtx.beginPath();
    simCtx.arc(wx, ROAD_Y, 4, 0, Math.PI * 2);
    simCtx.strokeStyle = COLORS.dim;
    simCtx.stroke();
  });

  // Headlights
  simCtx.fillStyle = COLORS.yellow;
  simCtx.shadowColor = COLORS.yellow;
  simCtx.shadowBlur = 8;
  simCtx.fillRect(cx + CAR_W - 5, cy + 5, 5, 8);
  simCtx.shadowBlur = 0;

  // Brake lights
  if (state.isBraking) {
    simCtx.fillStyle = COLORS.red;
    simCtx.shadowColor = COLORS.red;
    simCtx.shadowBlur = 12;
    simCtx.fillRect(cx, cy + 5, 5, 10);
    simCtx.shadowBlur = 0;
  }

  // Label
  simCtx.fillStyle = COLORS.white;
  simCtx.font = 'bold 11px Share Tech Mono';
  simCtx.textAlign = 'center';
  simCtx.fillText('CAR-01', cx + CAR_W / 2, cy + 20);
  simCtx.textAlign = 'left';

  simCtx.restore();

  // ── Speed HUD ──
  if (state.running || state.carVel > 0) {
    const spd = Math.max(0, state.carVel / 0.6).toFixed(1);
    simCtx.fillStyle = COLORS.green;
    simCtx.font = '10px Share Tech Mono';
    simCtx.fillText(`${spd} m/s`, state.carX, cy - 25);
  }
}

// ─── RENDERING: LIDAR CANVAS ──────────────────────────────────────────────────
function drawLidar() {
  const W = lidarCtx.canvas.width;
  const H = lidarCtx.canvas.height;
  lidarCtx.clearRect(0, 0, W, H);

  const pts = state.dataPoints;
  if (pts.length < 2) return;

  const maxY  = Math.max(...pts.map(p => p.y)) * 1.2 || 10;
  const scaleX = (W - 40) / 10;
  const scaleY = (H - 30) / maxY;
  const ox = 20, oy = H - 20;

  const px = p => ox + p.x * scaleX;
  const py = p => oy - p.y * scaleY;

  // ── Grid ──
  lidarCtx.strokeStyle = 'rgba(102,68,34,0.25)';
  lidarCtx.lineWidth = 1;
  for (let i = 0; i <= 10; i++) {
    const x = ox + i * scaleX;
    lidarCtx.beginPath(); lidarCtx.moveTo(x, 0); lidarCtx.lineTo(x, H); lidarCtx.stroke();
  }
  for (let i = 0; i <= 4; i++) {
    const y = oy - i * (H - 30) / 4;
    lidarCtx.beginPath(); lidarCtx.moveTo(ox, y); lidarCtx.lineTo(W - 20, y); lidarCtx.stroke();
  }

  // ── Exact curve (reference) ──
  const prof = getProfile();
  lidarCtx.strokeStyle = 'rgba(255,255,255,0.15)';
  lidarCtx.lineWidth = 1;
  lidarCtx.setLineDash([3, 5]);
  lidarCtx.beginPath();
  for (let i = 0; i <= 200; i++) {
    const x = i / 20;
    const y = prof.fn(x);
    const cx2 = ox + x * scaleX;
    const cy2 = oy - y * scaleY;
    i === 0 ? lidarCtx.moveTo(cx2, cy2) : lidarCtx.lineTo(cx2, cy2);
  }
  lidarCtx.stroke();
  lidarCtx.setLineDash([]);

  // ── Method-specific fill ──
  const methodsToDraw = state.method === 'all'
    ? ['rectangle', 'trapeze', 'simpson']
    : [state.method];

  const methodStyle = {
    rectangle: { fill: 'rgba(255,102,0,0.18)', stroke: COLORS.accent },
    trapeze:   { fill: 'rgba(0,136,255,0.18)', stroke: COLORS.blue },
    simpson:   { fill: 'rgba(0,255,136,0.18)', stroke: COLORS.green },
  };

  methodsToDraw.forEach(m => {
    const { fill, stroke } = methodStyle[m];

    if (m === 'rectangle') {
      // Draw left-rectangle bars
      lidarCtx.fillStyle = fill;
      lidarCtx.strokeStyle = stroke;
      lidarCtx.lineWidth = 1;
      pts.forEach((p, i) => {
        if (i < pts.length - 1) {
          const bx = px(p);
          const bw = state.h * scaleX;
          const bh = p.y * scaleY;
          lidarCtx.fillRect(bx, oy - bh, bw, bh);
          lidarCtx.strokeRect(bx, oy - bh, bw, bh);
        }
      });
    } else if (m === 'trapeze') {
      lidarCtx.fillStyle = fill;
      lidarCtx.strokeStyle = stroke;
      lidarCtx.lineWidth = 1.5;
      lidarCtx.beginPath();
      lidarCtx.moveTo(px(pts[0]), oy);
      pts.forEach(p => lidarCtx.lineTo(px(p), py(p)));
      lidarCtx.lineTo(px(pts[pts.length - 1]), oy);
      lidarCtx.closePath();
      lidarCtx.fill();
      lidarCtx.stroke();
    } else if (m === 'simpson') {
      // Draw smooth spline through points to show parabolic interpolation
      lidarCtx.fillStyle = fill;
      lidarCtx.strokeStyle = stroke;
      lidarCtx.lineWidth = 2;
      lidarCtx.beginPath();
      lidarCtx.moveTo(px(pts[0]), oy);
      lidarCtx.lineTo(px(pts[0]), py(pts[0]));
      for (let i = 0; i < pts.length - 1; i++) {
        const x0 = px(pts[i]), y0 = py(pts[i]);
        const x1 = px(pts[i + 1]), y1 = py(pts[i + 1]);
        const cpx = (x0 + x1) / 2;
        lidarCtx.bezierCurveTo(cpx, y0, cpx, y1, x1, y1);
      }
      lidarCtx.lineTo(px(pts[pts.length - 1]), oy);
      lidarCtx.closePath();
      lidarCtx.fill();
      lidarCtx.stroke();
    }
  });

  // ── Data points ──
  pts.forEach(p => {
    lidarCtx.beginPath();
    lidarCtx.arc(px(p), py(p), 3, 0, Math.PI * 2);
    lidarCtx.fillStyle = COLORS.accent;
    lidarCtx.shadowColor = COLORS.accent;
    lidarCtx.shadowBlur = 4;
    lidarCtx.fill();
    lidarCtx.shadowBlur = 0;
  });

  // ── Axes labels ──
  lidarCtx.fillStyle = COLORS.dim;
  lidarCtx.font = '9px Share Tech Mono';
  lidarCtx.fillText('0', ox - 8, oy + 10);
  lidarCtx.fillText('10m', ox + 10 * scaleX - 10, oy + 10);
  lidarCtx.fillText('f(x)', ox + 2, 12);
}

// ─── RENDERING: ERROR GRAPH ───────────────────────────────────────────────────
function drawErrorGraph() {
  const W = errorCtx.canvas.width;
  const H = errorCtx.canvas.height;
  errorCtx.clearRect(0, 0, W, H);

  const ox = 28, oy = H - 22, gw = W - ox - 10, gh = oy - 10;

  // Axes
  errorCtx.strokeStyle = COLORS.dim;
  errorCtx.lineWidth = 1;
  errorCtx.beginPath();
  errorCtx.moveTo(ox, 10); errorCtx.lineTo(ox, oy);
  errorCtx.lineTo(ox + gw, oy);
  errorCtx.stroke();

  errorCtx.fillStyle = COLORS.dim;
  errorCtx.font = '8px Share Tech Mono';
  errorCtx.fillText('Erreur', 0, 14);
  errorCtx.fillText('h →', ox + gw - 12, oy + 10);

  // Theoretical error curves: E_rect ∝ h, E_trap ∝ h², E_simp ∝ h⁴
  const curves = [
    { color: COLORS.accent, power: 1, label: 'Rect O(h)' },
    { color: COLORS.blue,   power: 2, label: 'Trap O(h²)' },
    { color: COLORS.green,  power: 4, label: 'Simp O(h⁴)' },
  ];

  curves.forEach(({ color, power, label }, idx) => {
    errorCtx.strokeStyle = color;
    errorCtx.lineWidth = 1.5;
    errorCtx.beginPath();
    for (let i = 0; i <= gw; i++) {
      const t = i / gw;
      const e = Math.pow(t, power) * gh;
      const x = ox + i;
      const y = oy - e;
      i === 0 ? errorCtx.moveTo(x, y) : errorCtx.lineTo(x, y);
    }
    errorCtx.stroke();

    // Legend
    errorCtx.fillStyle = color;
    errorCtx.font = '8px Share Tech Mono';
    errorCtx.fillText(label, ox + gw - 55, 14 + idx * 12);
  });

  // Current h marker
  const hNorm = state.h / 1.0; // h ranges 0.1–1.0, normalized
  const markerX = ox + hNorm * gw;
  errorCtx.strokeStyle = COLORS.yellow;
  errorCtx.lineWidth = 1;
  errorCtx.setLineDash([3, 3]);
  errorCtx.beginPath();
  errorCtx.moveTo(markerX, 10); errorCtx.lineTo(markerX, oy);
  errorCtx.stroke();
  errorCtx.setLineDash([]);
  errorCtx.fillStyle = COLORS.yellow;
  errorCtx.font = '8px Share Tech Mono';
  errorCtx.fillText('h', markerX - 3, oy + 10);
}

// ─── ANIMATION LOOP ───────────────────────────────────────────────────────────
function animate() {
  const phys = state.physics;

  if (state.running) {
    const carFront = state.carX + CAR_W;

    // Decide when to start braking: when car front reaches the computed brake point
    if (!state.isBraking && carFront >= phys.brakeStartX + CAR_W) {
      state.isBraking = true;
      document.getElementById('status-msg').textContent =
        `FREINAGE — D_calculé=${phys.D.toFixed(3)} | D_exact=${state.results.exact.toFixed(3)} | a=${phys.decel.toFixed(4)} px/f²`;
    }

    if (state.isBraking) {
      state.carVel = Math.max(0, state.carVel - phys.decel);
    }

    state.carX += state.carVel;

    // Check stop or crash
    if (state.carVel <= 0) {
      state.running = false;
      finishSimulation(false);
    } else if (carFront >= OBS_X) {
      state.carX    = OBS_X - CAR_W;
      state.carVel  = 0;
      state.running = false;
      state.crashed = true;
      finishSimulation(true);
    }
  }

  // ── Tilt spring ──
  let targetTilt = 0;
  if (state.running) {
    targetTilt = state.isBraking ? 0.12 : -0.02;
  } else if (state.crashed && !state.reboundSet) {
    state.carTiltVel = -0.25;
    state.reboundSet = true;
  }

  const springK = 0.12, dampK = 0.82;
  state.carTiltVel += (targetTilt - state.carTilt) * springK;
  state.carTiltVel *= dampK;
  state.carTilt    += state.carTiltVel;
  if (Math.abs(state.carTilt) < 0.001) state.carTilt = 0;

  drawSimulation();

  if (state.running || Math.abs(state.carTiltVel) > 0.003 || Math.abs(state.carTilt) > 0.003) {
    requestAnimationFrame(animate);
  }
}

function finishSimulation(didCrash) {
  state.isBraking = false;
  const statusEl = document.getElementById('status-msg');

  if (didCrash) {
    document.body.classList.add('warning-active');
    const overrun = Math.abs(state.carX + CAR_W - OBS_X).toFixed(0);
    statusEl.textContent = `⚠ COLLISION — SOUS-ESTIMATION DE ${overrun}px | MÉTHODE: ${state.method.toUpperCase()}`;

    const canvas = document.getElementById('sim-canvas');
    const shake = (dx, dy, r) => { canvas.style.transform = `translate(${dx}px,${dy}px) rotate(${r}deg)`; };
    shake(12, 4, 1.5);
    setTimeout(() => shake(-8, -4, -1), 60);
    setTimeout(() => shake(6, 2, 0.8), 120);
    setTimeout(() => { canvas.style.transform = ''; }, 200);
  } else {
    const gap = OBS_X - (state.carX + CAR_W);
    statusEl.textContent = `✓ ARRÊT RÉUSSI — DISTANCE DE SÉCURITÉ: ${gap.toFixed(1)}px | MÉTHODE: ${state.method.toUpperCase()}`;
  }

  // Redraw lidar with final state
  drawLidar();
}

// ─── INIT ─────────────────────────────────────────────────────────────────────
function init() {
  // Initialize canvas contexts now that DOM is ready
  simCtx   = document.getElementById('sim-canvas').getContext('2d');
  lidarCtx = document.getElementById('lidar-canvas').getContext('2d');
  errorCtx = document.getElementById('error-canvas').getContext('2d');

  // Clock
  setInterval(() => {
    document.getElementById('clock').textContent =
      new Date().toTimeString().split(' ')[0];
  }, 1000);

  // Method buttons
  document.querySelectorAll('.method-btn').forEach(btn => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('.method-btn').forEach(b => b.classList.remove('active'));
      btn.classList.add('active');
      state.method = btn.dataset.method;
      const res = integrate();
      state.results = res;
      updateResults(res);
      drawLidar();
      drawErrorGraph();
    });
  });

  // h slider — left = small h (precise), right = large h (coarse)
  document.getElementById('h-slider').addEventListener('input', e => {
    // slider 1–9: map to h = 0.2 … 1.0
    const t = (parseInt(e.target.value) - 1) / 8;
    state.h = 0.2 + t * 0.8;
    document.getElementById('h-val').textContent = `h = ${state.h.toFixed(2)}`;
    generateSensorData();
    const res = integrate();
    state.results = res;
    updateResults(res);
    drawLidar();
    drawErrorGraph();
  });

  document.getElementById('speed-input').addEventListener('input', e => {
    state.speed = parseFloat(e.target.value) || 25;
    if (state.results) updateResults(state.results);
  });

  document.getElementById('obstacle-select').addEventListener('change', () => {
    generateSensorData();
    const res = integrate();
    state.results = res;
    updateResults(res);
    drawLidar();
  });

  // Run button
  document.getElementById('run-btn').addEventListener('click', () => {
    if (state.running) return;

    generateSensorData();
    const res = integrate();
    state.results = res;
    updateResults(res);

    const phys = computePhysics(res);
    state.physics = phys;

    // Reset car
    state.carX       = START_X;
    state.carVel     = phys.vel;
    state.carTilt    = 0;
    state.carTiltVel = 0;
    state.isBraking  = false;
    state.running    = true;
    state.crashed    = false;
    state.reboundSet = false;

    document.body.classList.remove('warning-active');
    document.getElementById('status-msg').textContent =
      `EN ROUTE — v=${state.speed}m/s | D_exact=${res.exact.toFixed(3)} | freinage à x=${phys.brakeStartX.toFixed(0)}px`;

    animate();
  });

  // Reset button
  document.getElementById('reset-btn').addEventListener('click', () => {
    state.running = false;
    state.carX    = START_X;
    state.carVel  = 0;
    state.carTilt = 0;
    state.crashed = false;
    document.body.classList.remove('warning-active');
    document.getElementById('status-msg').textContent = 'SYSTÈME RÉINITIALISÉ — EN ATTENTE';
    drawSimulation();
  });

  // Initial render
  generateSensorData();
  const res = integrate();
  state.results = res;
  updateResults(res);
  drawSimulation();
  drawLidar();
  drawErrorGraph();
}

window.onload = init;
