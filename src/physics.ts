// Side-view flight of a basketball: gravity, aerodynamic drag, the Magnus force from spin,
// and contacts with the floor, the rim and the backboard, with friction and restitution.
// SI units throughout: metres, seconds, kilograms, radians. x points toward the hoop, y points up.

export const G = 9.81; // m/s^2
export const AIR_DENSITY = 1.225; // kg/m^3, sea level, 15 °C
export const BALL_MASS = 0.624; // kg, official men's ball
export const BALL_RADIUS = 0.1195; // m, official men's ball (circumference 749.7 mm)
export const DRAG_COEFFICIENT = 0.5; // typical value for a basketball at game speeds
// A basketball is a thin hollow shell: moment of inertia (2/3) m r^2.
export const BALL_INERTIA = (2 / 3) * BALL_MASS * BALL_RADIUS * BALL_RADIUS;
// Rolling resistance on the floor, as a deceleration in units of g.
export const ROLLING_RESISTANCE = 0.01;

// Hoop: rim height 3.048 m, rim inner diameter 0.457 m. The free-throw line is 4.572 m (15 ft) from the
// face of the backboard and the rim centre is 0.381 m (15 in) in front of that face: 4.191 m from the line.
export const RIM_HEIGHT = 3.048;
export const RIM_RADIUS = 0.2286;
export const HOOP_X = 4.191;
export const RIM_TUBE_RADIUS = 0.0127; // radius of the steel rim tube, about 1 cm across
// Backboard: its face is 0.381 m (15 in) behind the rim centre, 1.067 m tall, bottom edge 2.90 m above the floor.
export const BOARD_X = HOOP_X + 0.381;
export const BOARD_BOTTOM = 2.9;
export const BOARD_TOP = 3.97;

// How the surfaces change the ball's restitution: the ball's own value is multiplied by these factors.
export const FLOOR_FACTOR = 1.0; // wooden court
// Defaults from FIBA rules (2008 edition): a ball dropped from 1800 mm must rebound to 1200–1400 mm,
// so e = sqrt(h / H) is 0.82–0.88; the page's default 0.85 is the middle of that range.
export const BOARD_FACTOR = 0.8; // glass and frame backboard
export const RIM_FACTOR = 0.73; // steel rim
export const WALL_FACTOR = 0.8; // side walls and ceiling of the court view

// The visible court, in metres: the ball bounces off these walls and never leaves the picture.
export const WALL_LEFT = -0.6;
export const WALL_RIGHT = 5.4;
export const WALL_TOP = 4.4;

export interface State {
  x: number;
  y: number;
  vx: number;
  vy: number;
  omega: number; // angular velocity about the axis through the picture, rad/s, positive = backspin
  theta: number; // rotation angle of the ball, rad, for drawing
  mass: number; // kg, constant for the whole shot
}

export interface Shot {
  speed: number; // m/s, release speed
  angleDeg: number; // launch angle above horizontal
  spinRps: number; // backspin in revolutions per second (positive = backspin)
  x0: number; // release point, horizontal (m)
  y0: number; // release point, height (m)
  restitution: number; // ball's coefficient of restitution against the floor, 0 to 1
  friction: number; // sliding friction coefficient at contacts, 0 to 1
  mass: number; // kg; official men's ball 0.624, women's 0.567
}

// Magnus lift coefficient from the spin parameter S = r * omega / v. The linear fit is an empirical
// approximation (Cl ~ 0.2 S for sports balls at moderate spin), capped at a physically plausible value.
export function liftCoefficient(spinParam: number): number {
  return Math.min(0.5, 0.2 * Math.abs(spinParam));
}

// Acceleration of the ball in flight, with its current spin.
export function acceleration(s: State): { ax: number; ay: number } {
  const v = Math.hypot(s.vx, s.vy);
  if (v === 0) return { ax: 0, ay: -G };
  const area = Math.PI * BALL_RADIUS * BALL_RADIUS;
  const drag = 0.5 * AIR_DENSITY * DRAG_COEFFICIENT * area * v; // divided by the mass and multiplied by v below
  const ax = -(drag / s.mass) * s.vx;
  const ay = -G - (drag / s.mass) * s.vy;

  // Magnus: lift perpendicular to velocity. For backspin the lift points to the left of the motion,
  // i.e. the direction (-vy, vx) normalised, which for a ball moving right is straight up.
  const spinParam = (BALL_RADIUS * s.omega) / v;
  const lift = (0.5 * AIR_DENSITY * area * liftCoefficient(spinParam) * v * v) / s.mass;
  const sign = s.omega >= 0 ? 1 : -1;
  return { ax: ax + (sign * lift * -s.vy) / v, ay: ay + (sign * lift * s.vx) / v };
}

// One fourth-order Runge-Kutta step of the flight (spin is constant in flight), then the rotation angle.
export function step(s: State, dt: number): State {
  const f = (st: State) => {
    const a = acceleration(st);
    return { dx: st.vx, dy: st.vy, dvx: a.ax, dvy: a.ay };
  };
  const k1 = f(s);
  const k2 = f({ ...s, x: s.x + 0.5 * dt * k1.dx, y: s.y + 0.5 * dt * k1.dy, vx: s.vx + 0.5 * dt * k1.dvx, vy: s.vy + 0.5 * dt * k1.dvy });
  const k3 = f({ ...s, x: s.x + 0.5 * dt * k2.dx, y: s.y + 0.5 * dt * k2.dy, vx: s.vx + 0.5 * dt * k2.dvx, vy: s.vy + 0.5 * dt * k2.dvy });
  const k4 = f({ ...s, x: s.x + dt * k3.dx, y: s.y + dt * k3.dy, vx: s.vx + dt * k3.dvx, vy: s.vy + dt * k3.dvy });
  return {
    ...s,
    x: s.x + (dt / 6) * (k1.dx + 2 * k2.dx + 2 * k3.dx + k4.dx),
    y: s.y + (dt / 6) * (k1.dy + 2 * k2.dy + 2 * k3.dy + k4.dy),
    vx: s.vx + (dt / 6) * (k1.dvx + 2 * k2.dvx + 2 * k3.dvx + k4.dvx),
    vy: s.vy + (dt / 6) * (k1.dvy + 2 * k2.dvy + 2 * k3.dvy + k4.dvy),
    theta: s.theta + s.omega * dt,
  };
}

// Impulse at a contact with unit normal (nx, ny), pointing from the surface into the ball.
// The normal part bounces the ball with restitution e. The tangential part is friction: it stops the
// slip at the contact point if it can (rolling without slipping), and is capped at mu times the normal impulse.
// Contact point velocity along the tangent is v.t + omega * r, and the friction impulse changes it by
// jt * (1/m + r^2/I). Torque from the tangential impulse is r * jt, so omega changes by r * jt / I.
export function applyContact(s: State, nx: number, ny: number, e: number, mu: number): State {
  const vn = s.vx * nx + s.vy * ny;
  if (vn >= 0) return s;
  const m = s.mass;
  const jn = -(1 + e) * vn * m; // normal impulse
  const bounced = { ...s, vx: s.vx + (jn / m) * nx, vy: s.vy + (jn / m) * ny };
  return applyFriction(bounced, nx, ny, jn, mu);
}

// Friction at a contact with normal (nx, ny) and normal impulse jn: stops the slip if it can, else slides.
export function applyFriction(s: State, nx: number, ny: number, jn: number, mu: number): State {
  const m = s.mass;
  const r = BALL_RADIUS;
  const I = (2 / 3) * m * r * r; // hollow sphere
  const tx = ny; // tangent, perpendicular to the normal
  const ty = -nx;
  const ut = s.vx * tx + s.vy * ty + s.omega * r; // slip velocity at the contact point along the tangent
  const k = 1 / m + (r * r) / I;
  const jt = Math.max(-mu * jn, Math.min(mu * jn, -ut / k));
  return {
    ...s,
    vx: s.vx + (jt / m) * tx,
    vy: s.vy + (jt / m) * ty,
    omega: s.omega + (r * jt) / I,
  };
}

export interface Trajectory {
  points: { x: number; y: number; theta: number }[];
  scored: boolean; // ball passes down through the rim plane inside the rim
  apex: number; // highest point (m)
  landingX: number | null; // where the ball first touches the floor, or null
  bounces: number; // floor bounces (real bounces, not rolling)
  time: number; // time until the ball is at rest, leaves the frame, or the limit is reached (s)
}

// Simulate the whole shot: flight, rim, backboard and floor contacts, until the ball settles or leaves the frame.
export function simulate(shot: Shot, dt = 1 / 1000, maxTime = 12): Trajectory {
  const rad = (shot.angleDeg * Math.PI) / 180;
  const e = shot.restitution;
  const mu = shot.friction;
  let s: State = {
    x: shot.x0,
    y: shot.y0,
    vx: shot.speed * Math.cos(rad),
    vy: shot.speed * Math.sin(rad),
    omega: 2 * Math.PI * shot.spinRps,
    theta: 0,
    mass: shot.mass,
  };
  const points = [{ x: s.x, y: s.y, theta: s.theta }];
  let apex = s.y;
  let scored = false;
  let landingX: number | null = null;
  let bounces = 0;
  let t = 0;

  while (t < maxTime) {
    const prevY = s.y;
    s = step(s, dt);
    t += dt;

    // Rim: two contact points at the rim's ends, seen from the side.
    for (const sign of [-1, 1]) {
      const px = HOOP_X + sign * RIM_RADIUS;
      const dx = s.x - px;
      const dy = s.y - RIM_HEIGHT;
      const dist = Math.hypot(dx, dy);
      const contact = BALL_RADIUS + RIM_TUBE_RADIUS;
      if (dist < contact && dist > 0) {
        const nx = dx / dist;
        const ny = dy / dist;
        s = { ...s, x: px + nx * contact, y: RIM_HEIGHT + ny * contact };
        s = applyContact(s, nx, ny, e * RIM_FACTOR, mu);
      }
    }

    // Backboard: a vertical plane; only the part between BOARD_BOTTOM and BOARD_TOP is solid.
    if (s.x + BALL_RADIUS >= BOARD_X && s.vx > 0 && s.y >= BOARD_BOTTOM - BALL_RADIUS && s.y <= BOARD_TOP + BALL_RADIUS) {
      s = { ...s, x: BOARD_X - BALL_RADIUS };
      s = applyContact(s, -1, 0, e * BOARD_FACTOR, mu);
    }

    // Side walls and ceiling of the view.
    if (s.x - BALL_RADIUS < WALL_LEFT && s.vx < 0) {
      s = { ...s, x: WALL_LEFT + BALL_RADIUS };
      s = applyContact(s, 1, 0, e * WALL_FACTOR, mu);
    }
    if (s.x + BALL_RADIUS > WALL_RIGHT && s.vx > 0) {
      s = { ...s, x: WALL_RIGHT - BALL_RADIUS };
      s = applyContact(s, -1, 0, e * WALL_FACTOR, mu);
    }
    if (s.y + BALL_RADIUS > WALL_TOP && s.vy > 0) {
      s = { ...s, y: WALL_TOP - BALL_RADIUS };
      s = applyContact(s, 0, -1, e * WALL_FACTOR, mu);
    }

    // Floor: the ball's centre is BALL_RADIUS above it.
    if (s.y <= BALL_RADIUS) {
      s = { ...s, y: BALL_RADIUS };
      if (s.vy < -0.2) {
        // A real bounce.
        bounces += 1;
        if (landingX === null) landingX = s.x;
        s = applyContact(s, 0, 1, e * FLOOR_FACTOR, mu);
      } else {
        // Resting or rolling on the floor: no bounce, friction couples the slip, rolling resistance slows it.
        s = { ...s, vy: 0 };
        s = applyFriction(s, 0, 1, s.mass * G * dt, mu); // the load over this step is m g dt
        s = rollingResistance(s, dt);
        // Nearly still on the floor: stop it, so tiny back-and-forth rolling does not go on for ever.
        if (Math.abs(s.vx) < 0.05 && Math.abs(s.omega * BALL_RADIUS) < 0.05) s = { ...s, vx: 0, omega: 0 };
      }
    }

    // Made basket: the ball moves down through the rim plane inside the rim circle.
    if (prevY > RIM_HEIGHT && s.y <= RIM_HEIGHT && s.vy < 0 && Math.abs(s.x - HOOP_X) < RIM_RADIUS) {
      scored = true;
    }

    points.push({ x: s.x, y: s.y, theta: s.theta });
    apex = Math.max(apex, s.y);

    // Settled: on the floor, not moving, not spinning.
    if (s.y <= BALL_RADIUS + 1e-6 && Math.abs(s.vy) < 1e-3 && Math.abs(s.vx) < 0.02 && Math.abs(s.omega * BALL_RADIUS) < 0.02) break;
  }
  return { points, scored, apex, landingX, bounces, time: t };
}

// Rolling resistance: a small deceleration opposing horizontal motion on the floor.
function rollingResistance(s: State, dt: number): State {
  const a = ROLLING_RESISTANCE * G * dt;
  if (Math.abs(s.vx) <= a) return { ...s, vx: 0 };
  return { ...s, vx: s.vx - Math.sign(s.vx) * a };
}
