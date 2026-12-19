// Side-view flight of a basketball: gravity, aerodynamic drag and the Magnus force from backspin.
// SI units throughout: metres, seconds, kilograms. x points toward the hoop, y points up.

export const G = 9.81; // m/s^2
export const AIR_DENSITY = 1.225; // kg/m^3, sea level, 15 °C
export const BALL_MASS = 0.624; // kg, official men's ball
export const BALL_RADIUS = 0.1195; // m, official men's ball (circumference 749.7 mm)
export const DRAG_COEFFICIENT = 0.5; // typical value for a basketball at game speeds

// Hoop: rim height 3.048 m, rim inner diameter 0.457 m. The free-throw line is 4.572 m (15 ft) from the
// face of the backboard and the rim centre is 0.381 m (15 in) in front of that face: 4.191 m from the line.
export const RIM_HEIGHT = 3.048;
export const RIM_RADIUS = 0.2286;
export const HOOP_X = 4.191;

export interface State {
  x: number;
  y: number;
  vx: number;
  vy: number;
}

export interface Shot {
  speed: number; // m/s, release speed
  angleDeg: number; // launch angle above horizontal
  spinRps: number; // backspin in revolutions per second (positive = backspin)
  x0: number; // release point, horizontal (m)
  y0: number; // release point, height (m)
}

// Magnus lift coefficient from the spin parameter S = r * omega / v. The linear fit is an empirical
// approximation (Cl ~ 0.2 S for sports balls at moderate spin), capped at a physically plausible value.
export function liftCoefficient(spinParam: number): number {
  return Math.min(0.5, 0.2 * Math.abs(spinParam));
}

// Acceleration of the ball at a state, with spin omega (rad/s, positive = backspin).
export function acceleration(s: State, omega: number): { ax: number; ay: number } {
  const v = Math.hypot(s.vx, s.vy);
  if (v === 0) return { ax: 0, ay: -G };
  const area = Math.PI * BALL_RADIUS * BALL_RADIUS;
  const drag = 0.5 * AIR_DENSITY * DRAG_COEFFICIENT * area * v; // divided by m and multiplied by v below
  const ax = -(drag / BALL_MASS) * s.vx;
  let ay = -G - (drag / BALL_MASS) * s.vy;

  // Magnus: lift perpendicular to velocity. For backspin the lift points to the left of the motion,
  // i.e. the direction (-vy, vx) normalised, which for a ball moving right is straight up.
  const spinParam = (BALL_RADIUS * omega) / v;
  const lift = 0.5 * AIR_DENSITY * area * liftCoefficient(spinParam) * v * v / BALL_MASS;
  const sign = omega >= 0 ? 1 : -1;
  const ax2 = ax + (sign * lift * -s.vy) / v;
  const ay2 = ay + (sign * lift * s.vx) / v;
  return { ax: ax2, ay: ay2 };
}

// One fourth-order Runge-Kutta step.
export function step(s: State, omega: number, dt: number): State {
  const f = (st: State) => {
    const a = acceleration(st, omega);
    return { dx: st.vx, dy: st.vy, dvx: a.ax, dvy: a.ay };
  };
  const k1 = f(s);
  const k2 = f({ x: s.x + 0.5 * dt * k1.dx, y: s.y + 0.5 * dt * k1.dy, vx: s.vx + 0.5 * dt * k1.dvx, vy: s.vy + 0.5 * dt * k1.dvy });
  const k3 = f({ x: s.x + 0.5 * dt * k2.dx, y: s.y + 0.5 * dt * k2.dy, vx: s.vx + 0.5 * dt * k2.dvx, vy: s.vy + 0.5 * dt * k2.dvy });
  const k4 = f({ x: s.x + dt * k3.dx, y: s.y + dt * k3.dy, vx: s.vx + dt * k3.dvx, vy: s.vy + dt * k3.dvy });
  return {
    x: s.x + (dt / 6) * (k1.dx + 2 * k2.dx + 2 * k3.dx + k4.dx),
    y: s.y + (dt / 6) * (k1.dy + 2 * k2.dy + 2 * k3.dy + k4.dy),
    vx: s.vx + (dt / 6) * (k1.dvx + 2 * k2.dvx + 2 * k3.dvx + k4.dvx),
    vy: s.vy + (dt / 6) * (k1.dvy + 2 * k2.dvy + 2 * k3.dvy + k4.dvy),
  };
}

export interface Trajectory {
  points: { x: number; y: number }[];
  scored: boolean; // ball passes down through the rim plane within the rim radius
  apex: number; // highest point (m)
  landingX: number | null; // where the ball first returns to the floor (y = 0), or null
  time: number; // flight time until it lands or leaves the frame (s)
}

// Simulate until the ball hits the floor, goes far beyond the hoop, or time runs out.
export function simulate(shot: Shot, dt = 1 / 1000, maxTime = 6): Trajectory {
  const rad = (shot.angleDeg * Math.PI) / 180;
  let s: State = {
    x: shot.x0,
    y: shot.y0,
    vx: shot.speed * Math.cos(rad),
    vy: shot.speed * Math.sin(rad),
  };
  const omega = 2 * Math.PI * shot.spinRps;
  const points = [{ x: s.x, y: s.y }];
  let apex = s.y;
  let scored = false;
  let landingX: number | null = null;
  let t = 0;
  const hoopX = HOOP_X;

  while (t < maxTime) {
    const next = step(s, omega, dt);
    t += dt;
    // Rim plane crossing, going downward, inside the rim circle: a made basket.
    if (s.y > RIM_HEIGHT && next.y <= RIM_HEIGHT && next.vy < 0) {
      const frac = (s.y - RIM_HEIGHT) / (s.y - next.y);
      const crossX = s.x + frac * (next.x - s.x);
      if (Math.abs(crossX - hoopX) <= RIM_RADIUS) scored = true;
    }
    s = next;
    points.push({ x: s.x, y: s.y });
    apex = Math.max(apex, s.y);
    if (s.y <= 0) {
      landingX = s.x;
      break;
    }
    if (s.x > hoopX + 5) break;
  }
  return { points, scored, apex, landingX, time: t };
}
