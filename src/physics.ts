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

// Contacts. Coefficients of restitution: the fraction of normal speed kept after a bounce.
export const BALL_TO_FLOOR_RESTITUTION = 0.82; // a 1.8 m drop rebounds to about 1.2 m, the usual spec range
export const BALL_TO_BOARD_RESTITUTION = 0.65; // glass and frame backboard
export const BALL_TO_RIM_RESTITUTION = 0.6; // steel rim
export const FLOOR_TANGENTIAL_KEEP = 0.9; // share of horizontal speed kept per floor bounce (friction, approximate)
export const RIM_TUBE_RADIUS = 0.0127; // radius of the steel rim tube, about 1 cm across
// Backboard: its face is 0.381 m (15 in) behind the rim centre, 1.067 m tall, bottom edge 2.90 m above the floor.
export const BOARD_X = HOOP_X + 0.381;
export const BOARD_BOTTOM = 2.9;
export const BOARD_TOP = 3.97;

export interface Trajectory {
  points: { x: number; y: number }[];
  scored: boolean; // ball passes down through the rim plane inside the rim
  apex: number; // highest point (m)
  landingX: number | null; // where the ball first touches the floor, or null
  bounces: number; // floor contacts before the ball comes to rest
  time: number; // time until the ball is at rest, leaves the frame, or the limit is reached (s)
}

// Bounce a ball off a surface with unit normal (nx, ny) when it is moving into it.
function reflect(s: State, nx: number, ny: number, e: number): State {
  const vn = s.vx * nx + s.vy * ny;
  if (vn >= 0) return s;
  return { ...s, vx: s.vx - (1 + e) * vn * nx, vy: s.vy - (1 + e) * vn * ny };
}

// Collisions after one integration step. Returns the new state and whether the ball contacted the floor.
function collide(s: State): { state: State; floorHit: boolean; boardHit: boolean; rimHit: boolean } {
  let st = { ...s };
  let floorHit = false;
  let boardHit = false;
  let rimHit = false;

  // Floor: the ball's centre is BALL_RADIUS above it.
  if (st.y <= BALL_RADIUS && st.vy < 0) {
    st.y = BALL_RADIUS;
    st = reflect(st, 0, 1, BALL_TO_FLOOR_RESTITUTION);
    st.vx *= FLOOR_TANGENTIAL_KEEP;
    floorHit = true;
  }

  // Backboard: a vertical plane; only the part between BOARD_BOTTOM and BOARD_TOP is solid.
  if (st.x + BALL_RADIUS >= BOARD_X && st.vx > 0 && st.y >= BOARD_BOTTOM - BALL_RADIUS && st.y <= BOARD_TOP + BALL_RADIUS) {
    st.x = BOARD_X - BALL_RADIUS;
    st = reflect(st, -1, 0, BALL_TO_BOARD_RESTITUTION);
    boardHit = true;
  }

  // Rim: two contact points at the rim's ends, seen from the side.
  for (const sign of [-1, 1]) {
    const px = HOOP_X + sign * RIM_RADIUS;
    const dx = st.x - px;
    const dy = st.y - RIM_HEIGHT;
    const dist = Math.hypot(dx, dy);
    const contact = BALL_RADIUS + RIM_TUBE_RADIUS;
    if (dist < contact && dist > 0) {
      const nx = dx / dist;
      const ny = dy / dist;
      // Push the ball out to the surface, then bounce it.
      st.x = px + nx * contact;
      st.y = RIM_HEIGHT + ny * contact;
      st = reflect(st, nx, ny, BALL_TO_RIM_RESTITUTION);
      rimHit = true;
    }
  }

  return { state: st, floorHit, boardHit, rimHit };
}

// Simulate the whole shot: flight, rim, backboard and floor bounces, until the ball settles or leaves the frame.
export function simulate(shot: Shot, dt = 1 / 1000, maxTime = 8): Trajectory {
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
  let bounces = 0;
  let t = 0;

  while (t < maxTime) {
    const prevY = s.y;
    const next = step(s, omega, dt);
    t += dt;
    const hit = collide(next);
    s = hit.state;

    // Made basket: the ball moves down through the rim plane inside the rim circle.
    if (prevY > RIM_HEIGHT && s.y <= RIM_HEIGHT && s.vy < 0 && Math.abs(s.x - HOOP_X) < RIM_RADIUS) {
      scored = true;
    }

    if (hit.floorHit) {
      bounces += 1;
      if (landingX === null) landingX = s.x;
    }

    points.push({ x: s.x, y: s.y });
    apex = Math.max(apex, s.y);

    // Settled on the floor: no longer bouncing and rolling slowly.
    if (s.y <= BALL_RADIUS + 1e-6 && Math.abs(s.vy) < 0.3 && Math.abs(s.vx) < 0.3) break;
    if (s.x > HOOP_X + 5 || s.x < -1) break;
  }
  return { points, scored, apex, landingX, bounces, time: t };
}
