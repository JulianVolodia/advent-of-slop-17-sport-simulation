import {
  BOARD_BOTTOM,
  BOARD_TOP,
  BOARD_X,
  HOOP_X,
  RIM_HEIGHT,
  RIM_RADIUS,
  simulate,
  type Shot,
  type Trajectory,
} from './physics';

// Side view of a basketball free throw. Scale: pixels per metre; the court is drawn in metres.
const WORLD = { left: -0.6, right: 5.4, bottom: -0.2, top: 4.4 };

const app = document.querySelector<HTMLElement>('#app');
if (app === null) throw new Error('Missing #app in index.html');

app.innerHTML = `
  <section class="panel">
    <h1>Basketball free throw</h1>
    <p class="intro">Real gravity, air drag and backspin (Magnus effect). Set the release, then shoot.</p>
    <label>Release speed <output id="v-out"></output>
      <input id="speed" type="range" min="5" max="9" step="0.05" value="7"></label>
    <label>Launch angle <output id="a-out"></output>
      <input id="angle" type="range" min="35" max="75" step="0.5" value="52"></label>
    <label>Backspin <output id="s-out"></output>
      <input id="spin" type="range" min="0" max="5" step="0.1" value="3"></label>
    <label>Release height <output id="h-out"></output>
      <input id="height" type="range" min="1.8" max="2.6" step="0.01" value="2.1"></label>
    <label>Bounciness (restitution) <output id="e-out"></output>
      <input id="bounce" type="range" min="0.3" max="0.95" step="0.01" value="0.85"></label>
    <label>Ball weight <output id="m-out"></output>
      <input id="mass" type="range" min="0.5" max="0.7" step="0.001" value="0.624"></label>
    <label>Friction <output id="f-out"></output>
      <input id="friction" type="range" min="0" max="1" step="0.05" value="0.5"></label>
    <div class="buttons">
      <button id="shoot" type="button">Shoot</button>
      <button id="reset" type="button">Reset</button>
    </div>
    <dl class="readout">
      <dt>Result</dt><dd id="result">Ready</dd>
      <dt>Apex</dt><dd id="apex">-</dd>
      <dt>Flight time</dt><dd id="time">-</dd>
      <dt>Distance at rim</dt><dd id="miss">-</dd>
    </dl>
  </section>
  <canvas id="court" aria-label="Side view of the shot"></canvas>
`;

const $ = <T extends HTMLElement>(id: string) => {
  const el = document.getElementById(id);
  if (el === null) throw new Error(`Missing #${id}`);
  return el as T;
};

const speed = $<HTMLInputElement>('speed');
const angle = $<HTMLInputElement>('angle');
const spin = $<HTMLInputElement>('spin');
const height = $<HTMLInputElement>('height');
const bounce = $<HTMLInputElement>('bounce');
const friction = $<HTMLInputElement>('friction');
const mass = $<HTMLInputElement>('mass');
const canvas = $<HTMLCanvasElement>('court');
const ctx = canvas.getContext('2d');
if (ctx === null) throw new Error('Canvas not supported');

function shotFromInputs(): Shot {
  return {
    speed: Number(speed.value),
    angleDeg: Number(angle.value),
    spinRps: Number(spin.value),
    x0: 0,
    y0: Number(height.value),
    restitution: Number(bounce.value),
    friction: Number(friction.value),
    mass: Number(mass.value),
  };
}

function showSettings(): void {
  $('v-out').textContent = `${Number(speed.value).toFixed(2)} m/s`;
  $('a-out').textContent = `${Number(angle.value).toFixed(1)}°`;
  $('s-out').textContent = `${Number(spin.value).toFixed(1)} rev/s`;
  $('h-out').textContent = `${Number(height.value).toFixed(2)} m`;
  $('e-out').textContent = Number(bounce.value).toFixed(2);
  $('f-out').textContent = Number(friction.value).toFixed(2);
  $('m-out').textContent = `${Number(mass.value).toFixed(3)} kg`;
}

// Map world metres to canvas pixels, keeping the aspect ratio and flipping y.
function toScreen(x: number, y: number, w: number, h: number): [number, number] {
  const sx = w / (WORLD.right - WORLD.left);
  const sy = h / (WORLD.top - WORLD.bottom);
  const k = Math.min(sx, sy);
  const offX = (w - k * (WORLD.right - WORLD.left)) / 2;
  const offY = (h - k * (WORLD.top - WORLD.bottom)) / 2;
  return [offX + (x - WORLD.left) * k, h - (offY + (y - WORLD.bottom) * k)];
}

function scale(w: number, h: number): number {
  return Math.min(w / (WORLD.right - WORLD.left), h / (WORLD.top - WORLD.bottom));
}

function drawScene(traj: Trajectory | null, progress: number): void {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  canvas.width = Math.round(w * dpr);
  canvas.height = Math.round(h * dpr);
  ctx!.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx!.clearRect(0, 0, w, h);

  // Floor.
  const [, floorY] = toScreen(0, 0, w, h);
  ctx!.fillStyle = '#e8d3a6';
  ctx!.fillRect(0, floorY, w, h - floorY);

  // Backboard and rim.
  const k = scale(w, h);
  const [bx, byTop] = toScreen(BOARD_X, BOARD_TOP, w, h);
  const [, byBottom] = toScreen(BOARD_X, BOARD_BOTTOM, w, h);
  ctx!.fillStyle = 'rgba(255,255,255,0.85)';
  ctx!.strokeStyle = '#444';
  ctx!.lineWidth = 2;
  ctx!.fillRect(bx, byTop, 0.03 * k, byBottom - byTop);
  ctx!.strokeRect(bx, byTop, 0.03 * k, byBottom - byTop);

  const [rimX, rimY] = toScreen(HOOP_X, RIM_HEIGHT, w, h);
  ctx!.strokeStyle = '#d2481e';
  ctx!.lineWidth = 3;
  ctx!.beginPath();
  ctx!.moveTo(rimX - RIM_RADIUS * k, rimY);
  ctx!.lineTo(rimX + RIM_RADIUS * k, rimY);
  ctx!.stroke();

  // Release point: a dashed outline of the ball where the shot starts.
  const [startX, startY] = toScreen(0, Number(height.value), w, h);
  ctx!.save();
  ctx!.setLineDash([4, 4]);
  ctx!.strokeStyle = '#1d5fa8';
  ctx!.lineWidth = 1.5;
  ctx!.beginPath();
  ctx!.arc(startX, startY, 0.1195 * k, 0, Math.PI * 2);
  ctx!.stroke();
  ctx!.setLineDash([]);
  ctx!.fillStyle = '#1d5fa8';
  ctx!.font = '12px system-ui, sans-serif';
  ctx!.fillText('start', startX + 0.1195 * k + 4, startY + 4);
  ctx!.restore();

  // Trajectory so far.
  if (traj !== null && traj.points.length > 1) {
    const n = Math.max(2, Math.floor(traj.points.length * progress));
    ctx!.strokeStyle = '#1d5fa8';
    ctx!.lineWidth = 2;
    ctx!.beginPath();
    traj.points.slice(0, n).forEach((p, i) => {
      const [sx, sy] = toScreen(p.x, p.y, w, h);
      if (i === 0) ctx!.moveTo(sx, sy);
      else ctx!.lineTo(sx, sy);
    });
    ctx!.stroke();

    // Ball at its current position.
    const last = traj.points[Math.min(n - 1, traj.points.length - 1)];
    if (last !== undefined) {
      const [bxPix, byPix] = toScreen(last.x, last.y, w, h);
      const radius = 0.1195 * k;
      ctx!.fillStyle = '#e0701f';
      ctx!.beginPath();
      ctx!.arc(bxPix, byPix, radius, 0, Math.PI * 2);
      ctx!.fill();
      // Seam and a second stripe, both turning with the ball's rotation angle.
      ctx!.strokeStyle = '#2b1606';
      ctx!.lineWidth = Math.max(1.5, radius * 0.12);
      for (const extra of [0, Math.PI / 2]) {
        const a = last.theta + extra;
        ctx!.beginPath();
        ctx!.moveTo(bxPix + radius * Math.cos(a), byPix - radius * Math.sin(a));
        ctx!.lineTo(bxPix - radius * Math.cos(a), byPix + radius * Math.sin(a));
        ctx!.stroke();
      }
    }
  }
}

function showResult(traj: Trajectory): void {
  $('result').textContent = traj.scored ? 'Made' : 'Missed';
  $('result').className = traj.scored ? 'made' : 'missed';
  $('apex').textContent = `${traj.apex.toFixed(2)} m`;
  $('time').textContent = `${traj.time.toFixed(2)} s`;
  // Height of the ball as it passes the rim's x position.
  const near = traj.points.find((p) => p.x >= HOOP_X);
  $('miss').textContent = near ? `${near.y.toFixed(2)} m high (rim ${RIM_HEIGHT} m)` : 'did not reach the rim';
}

let animation = 0;
let current: Trajectory | null = null;

function shoot(): void {
  cancelAnimationFrame(animation);
  current = simulate(shotFromInputs());
  showResult(current);
  const started = performance.now();
  const duration = Math.max(600, current.time * 1000);
  const frame = (now: number) => {
    const p = Math.min(1, (now - started) / duration);
    drawScene(current, p);
    if (p < 1) animation = requestAnimationFrame(frame);
  };
  animation = requestAnimationFrame(frame);
}

function reset(): void {
  cancelAnimationFrame(animation);
  current = null;
  $('result').textContent = 'Ready';
  $('result').className = '';
  $('apex').textContent = '-';
  $('time').textContent = '-';
  $('miss').textContent = '-';
  drawScene(null, 1);
}

for (const input of [speed, angle, spin, height, bounce, friction, mass]) {
  input.addEventListener('input', () => {
    showSettings();
    if (current === null) drawScene(null, 1); // move the start marker before the first shot
  });
}
$('shoot').addEventListener('click', shoot);
$('reset').addEventListener('click', reset);
window.addEventListener('resize', () => drawScene(current, 1));

showSettings();
drawScene(null, 1);
