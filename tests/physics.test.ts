// Tests for the simulation: every shot parameter, the contacts, the view limits and the scoring.
// Run with: pnpm test  (uses Node's built-in test runner; no extra packages).
import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  simulate,
  step,
  applyContact,
  applyFriction,
  BALL_RADIUS,
  BALL_INERTIA,
  BALL_MASS,
  G,
  HOOP_X,
  RIM_HEIGHT,
  WALL_LEFT,
  WALL_RIGHT,
  WALL_TOP,
  type Shot,
  type State,
} from '../src/physics.ts';

// Shot that misses on the first try: the page's default.
const DEFAULT: Shot = {
  speed: 7.0,
  angleDeg: 52,
  spinRps: 3,
  x0: 0,
  y0: 2.1,
  restitution: 0.85,
  friction: 0.5,
  mass: BALL_MASS,
};

const make = (over: Partial<Shot>): Shot => ({ ...DEFAULT, ...over });

// Rebound height of a ball dropped from rest at height h (centre), no horizontal speed, no spin.
function reboundPeak(h: number, e: number, mass = BALL_MASS): number {
  const r = simulate(
    { speed: 0, angleDeg: 90, spinRps: 0, x0: 0.5, y0: h, restitution: e, friction: 0.5, mass },
    1 / 1000,
    3,
  );
  const first = r.points.findIndex((p) => p.y < h - 0.5); // skip the initial fall start
  const floorIdx = r.points.findIndex((p, i) => i > 0 && p.y <= BALL_RADIUS + 1e-6 && r.points[i - 1]!.y > BALL_RADIUS + 1e-6);
  assert.ok(floorIdx > 0 && first >= 0, 'the ball must reach the floor');
  let peak = 0;
  for (let i = floorIdx; i < r.points.length; i++) peak = Math.max(peak, r.points[i]!.y);
  return peak;
}

// ---------- Basics ----------

test('the page default misses on the first try', () => {
  const r = simulate(DEFAULT);
  assert.equal(r.scored, false);
});

test('simulation is deterministic: same input, same output', () => {
  const a = simulate(DEFAULT);
  const b = simulate(DEFAULT);
  assert.equal(a.points.length, b.points.length);
  assert.deepEqual(a.points[a.points.length - 1], b.points[b.points.length - 1]);
  assert.equal(a.scored, b.scored);
});

test('free fall from rest matches the analytic formula within drag error', () => {
  let s: State = { x: 0, y: 3, vx: 0, vy: 0, omega: 0, theta: 0, mass: BALL_MASS };
  for (let i = 0; i < 500; i++) s = step(s, 1 / 1000);
  const analytic = 3 - 0.5 * G * 0.25;
  assert.ok(Math.abs(s.y - analytic) < 0.02, `y=${s.y} analytic=${analytic}`);
});

// ---------- Release speed and angle ----------

test('release speed: a faster shot at the same angle is farther along after the same time', () => {
  // Both shots leave the view at the right edge eventually, so compare them at 0.5 s (index 500 at 1 ms steps).
  const slow = simulate(make({ speed: 6.0, spinRps: 0 }));
  const fast = simulate(make({ speed: 8.0, spinRps: 0 }));
  const xSlow = slow.points[500]!.x;
  const xFast = fast.points[500]!.x;
  assert.ok(xFast > xSlow, `fast ${xFast} should exceed slow ${xSlow} at 0.5 s`);
});

test('release speed: higher speed gives a higher apex', () => {
  const a = simulate(make({ speed: 6.5, spinRps: 0 }));
  const b = simulate(make({ speed: 8.0, spinRps: 0 }));
  assert.ok(b.apex > a.apex);
});

test('launch angle: a 52 degree shot at 7.5 m/s without spin scores', () => {
  assert.equal(simulate(make({ speed: 7.5, angleDeg: 52, spinRps: 0 })).scored, true);
});

test('launch angle: some shot in the 45 to 60 degree range scores at 7.5 m/s', () => {
  let found = false;
  for (let angle = 45; angle <= 60; angle += 1) {
    if (simulate(make({ speed: 7.5, angleDeg: angle, spinRps: 0 })).scored) found = true;
  }
  assert.ok(found);
});

test('launch angle: a flat shot does not score from the free-throw line', () => {
  assert.equal(simulate(make({ speed: 7.5, angleDeg: 20, spinRps: 0 })).scored, false);
});

// ---------- Spin ----------

test('backspin raises the apex slightly (Magnus lift)', () => {
  const none = simulate(make({ spinRps: 0 }));
  const spun = simulate(make({ spinRps: 5 }));
  assert.ok(spun.apex > none.apex, `spun ${spun.apex} vs none ${none.apex}`);
});

test('backspin: a shot with backspin is not identical to one without', () => {
  const none = simulate(make({ spinRps: 0 }));
  const spun = simulate(make({ spinRps: 5 }));
  assert.notEqual(none.points[100]!.y, spun.points[100]!.y);
});

test('spin changes the rotation angle of the ball over time', () => {
  const r = simulate(make({ spinRps: 3 }));
  const last = r.points[r.points.length - 1]!;
  assert.ok(Math.abs(last.theta) > 0.1, 'the ball should have turned');
});

// ---------- Release height ----------

test('release height: a higher release gives a higher apex', () => {
  const low = simulate(make({ y0: 1.8 }));
  const high = simulate(make({ y0: 2.6 }));
  assert.ok(high.apex > low.apex);
});

// ---------- Restitution ----------

test('restitution: a bounce keeps about e squared of the drop height', () => {
  const h = 1.8;
  for (const e of [0.6, 0.85]) {
    const peak = reboundPeak(h, e);
    const expected = BALL_RADIUS + e * e * (h - BALL_RADIUS);
    // Air drag removes a few percent of the energy, so allow 8 per cent.
    assert.ok(Math.abs(peak - expected) / expected < 0.08, `e=${e} peak=${peak} expected~${expected}`);
  }
});

test('restitution: a bouncier ball rebounds higher', () => {
  assert.ok(reboundPeak(1.8, 0.95) > reboundPeak(1.8, 0.6));
});

test('restitution: zero means no rebound from the floor', () => {
  assert.ok(reboundPeak(1.8, 0) < BALL_RADIUS + 0.02);
});

// ---------- Friction ----------

test('friction: a sliding ball stops sooner on a rougher floor', () => {
  // Start the ball on the floor with horizontal speed and no spin: friction turns the slide into rolling.
  const run = (mu: number) => {
    const r = simulate(
      { speed: 3, angleDeg: 0, spinRps: 0, x0: 0, y0: BALL_RADIUS, restitution: 0.85, friction: mu, mass: BALL_MASS },
      1 / 1000,
      12,
    );
    return r.points[r.points.length - 1]!.x;
  };
  const slippery = run(0.05);
  const rough = run(1.0);
  assert.ok(rough < slippery, `rough ${rough} should stop before slippery ${slippery}`);
});

test('friction: the contact impulse never exceeds mu times the normal impulse', () => {
  const s: State = { x: 0, y: 0, vx: 5, vy: 0, omega: 0, theta: 0, mass: BALL_MASS };
  const jn = 1.0;
  const out = applyFriction(s, 0, 1, jn, 0.3);
  const jt = (out.vx - s.vx) * BALL_MASS; // tangential impulse along +x
  assert.ok(Math.abs(jt) <= 0.3 * jn + 1e-12, `jt=${jt}`);
});

test('friction: a ball with no friction keeps its horizontal speed in a bounce', () => {
  const s: State = { x: 0, y: 0, vx: 4, vy: -3, omega: 0, theta: 0, mass: BALL_MASS };
  const out = applyContact(s, 0, 1, 0.8, 0);
  assert.ok(Math.abs(out.vx - 4) < 1e-12);
});

test('friction: a ball rolling without slipping has omega = -vx / r', () => {
  // Rolling to the right: the contact point is at rest when omega = -vx / r.
  const r = BALL_RADIUS;
  const s: State = { x: 0, y: r, vx: 2, vy: 0, omega: -2 / r, theta: 0, mass: BALL_MASS };
  const out = applyFriction(s, 0, 1, BALL_MASS * G * 0.001, 1.0);
  assert.ok(Math.abs(out.vx + out.omega * r) < 1e-9, 'contact slip should be zero');
});

// ---------- Mass ----------

test('mass: a heavier ball is affected less by air and flies a bit farther', () => {
  const light = simulate(make({ mass: 0.567 }));
  const heavy = simulate(make({ mass: 0.7 }));
  const hLight = light.points.find((p) => p.x >= HOOP_X)!.y;
  const hHeavy = heavy.points.find((p) => p.x >= HOOP_X)!.y;
  assert.ok(hHeavy > hLight, `heavy ${hHeavy} vs light ${hLight} at the hoop`);
});

test('mass: the inertia of the ball follows the hollow sphere formula', () => {
  assert.ok(Math.abs(BALL_INERTIA - (2 / 3) * BALL_MASS * BALL_RADIUS * BALL_RADIUS) < 1e-12);
});

test('mass: a heavier ball gives the same bounce height ratio (restitution does not depend on mass)', () => {
  const h = 1.8;
  const light = reboundPeak(h, 0.85, 0.567) - BALL_RADIUS;
  const heavy = reboundPeak(h, 0.85, 0.7) - BALL_RADIUS;
  assert.ok(Math.abs(light - heavy) / light < 0.1, `light ${light} heavy ${heavy}`);
});

// ---------- Hoop and backboard ----------

test('rim: a centred 7.5 m/s shot goes through the rim and scores', () => {
  const r = simulate(make({ speed: 7.5, angleDeg: 52, spinRps: 0 }));
  assert.equal(r.scored, true);
});

test('backboard: a flat high shot bounces back from the board', () => {
  const r = simulate(make({ speed: 12, angleDeg: 0, spinRps: 0, y0: 4.0 }));
  const xs = r.points.map((p) => p.x);
  const maxX = Math.max(...xs);
  const after = Math.min(...xs.slice(xs.indexOf(maxX)));
  assert.ok(after < maxX - 0.3, `max ${maxX}, after ${after}`);
});

// ---------- Floor and view ----------

test('floor: the ball centre never goes below its radius', () => {
  const r = simulate(DEFAULT);
  for (const p of r.points) assert.ok(p.y >= BALL_RADIUS - 1e-6, `y=${p.y}`);
});

test('view: the ball stays inside the view for strong shots', () => {
  const shots = [
    make({ speed: 9, angleDeg: 80 }),
    make({ speed: 9, angleDeg: 10 }),
    make({ speed: 8.5, angleDeg: 60, spinRps: -4 }),
    make({ speed: 9, angleDeg: 30, restitution: 0.95 }),
  ];
  for (const s of shots) {
    const r = simulate(s);
    // Each point is inside the view, except the last one, which may be the point the ball left through.
    for (const p of r.points.slice(0, -1)) {
      assert.ok(p.x >= WALL_LEFT - 1e-6 && p.x <= WALL_RIGHT + 1e-6 && p.y <= WALL_TOP + 1e-6, `(${p.x}, ${p.y})`);
    }
  }
});

test('view: a shot that leaves the view ends before the time limit', () => {
  const r = simulate(make({ speed: 9, angleDeg: 10 }));
  assert.ok(r.time < 12, 'the simulation should end before the time limit');
});

test('time limit: the simulation never runs longer than maxTime', () => {
  const r = simulate(DEFAULT, 1 / 1000, 2);
  assert.ok(r.time <= 2 + 1e-9);
});

test('the default shot ends before the time limit (it leaves the view or settles)', () => {
  const r = simulate(DEFAULT);
  assert.ok(r.time < 12, `time ${r.time}`);
});

test('bounce count: a shot that hits the floor is counted as a bounce', () => {
  // A 6 m/s shot at 52 degrees lands on the court, so it must count at least one floor bounce.
  const r = simulate(make({ speed: 6.0, spinRps: 0 }));
  assert.ok(r.bounces >= 1, `bounces ${r.bounces}`);
});
