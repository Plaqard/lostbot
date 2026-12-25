//! Turns a simulation into light.
//!
//! What is real: every dot of the swarm is one of the filter's particles, and
//! every hit point is a reading from the simulated scanner, bad ones included.
//! What is dressing: dots glide to a new position over a few frames instead of
//! jumping, and the pool of light is an exact view of what the scanner could
//! see, not of the 24 readings it takes.

use crate::canvas::{mix, pack, Canvas, Plane, Rgb};
use crate::canvas::{HALF_H, HALF_W, HEIGHT, QUARTER_H, QUARTER_W, WIDTH};
use crate::geom::{wrap_angle, Pose};
use crate::map::{Map, CELL};
use crate::sim::Sim;
use std::collections::VecDeque;
use std::f32::consts::{FRAC_PI_2, TAU};

/// Pixels per metre: the 12 m by 8 m floor plan fills the frame exactly.
pub const SCALE: f32 = 80.0;

const BACKGROUND: Rgb = [0x0c, 0x0f, 0x12];
const FLOOR: Rgb = [0x15, 0x17, 0x1a];
const WALL: Rgb = [0x5a, 0x5e, 0x64];
const LIGHT: Rgb = [0xec, 0xe8, 0xe1];
const MUTED: Rgb = [0x8f, 0x8a, 0x82];
const ORANGE: Rgb = [0xff, 0x6a, 0x3d];
const CYAN: Rgb = [0x5f, 0xd4, 0xe0];

/// Rays used for the pool of light around the robot.
const RAYS: usize = 720;
/// How long a hit point glows, in frames.
const HIT_LIFE: f32 = 1500.0;
/// How long the robot's own trail lasts, in frames.
const TRAIL_LIFE: f32 = 360.0;
const JUMP_LIFE: f32 = 54.0;
const PULSE_LIFE: f32 = 66.0;
const RETICLE_LOCKED: f32 = 27.0;

/// A particle on screen: where it was last drawn, and how far that is from
/// where the filter has it.
struct Dot {
    x: f32,
    y: f32,
    lag_x: f32,
    lag_y: f32,
}

struct Hit {
    x: f32,
    y: f32,
    age: f32,
}

/// A kidnapping in progress on screen.
struct Jump {
    from: Pose,
    to: Pose,
    age: f32,
}

/// The estimate's marker, eased so that it hunts rather than jumps.
#[derive(Default)]
struct Reticle {
    x: f32,
    y: f32,
    theta: f32,
    /// Offset still to be eased away, as in [`Dot`].
    lag: Pose,
    radius: f32,
    /// 0 while searching, 1 when locked.
    lock: f32,
    spin: f32,
}

pub struct Renderer {
    canvas: Canvas,
    /// How strongly each half-resolution pixel reflects the robot's light.
    reflect: Vec<f32>,
    ranges: Vec<f32>,
    light: Vec<f32>,
    /// Fading wake of the swarm.
    wake: Plane,
    cyan_glow: Plane,
    orange_glow: Plane,
    wide: Plane,
    scratch: Vec<f32>,
    /// Particle light per pixel, and which pixels have any.
    density: Vec<f32>,
    touched: Vec<u32>,
    ramp: Vec<Rgb>,
    /// Where each particle is drawn, in metres.
    shown: Vec<Dot>,
    /// The filter's state was replaced: ease towards it from what is shown.
    rebase: bool,
    hits: VecDeque<Hit>,
    /// Pixel position and age.
    trail: VecDeque<(f32, f32, f32)>,
    last_robot: Option<Pose>,
    reticle: Reticle,
    was_locked: bool,
    pulse: Option<f32>,
    jump: Option<Jump>,
}

impl Renderer {
    pub fn new(map: &Map) -> Self {
        let mut canvas = Canvas::new();
        let reflect = paint_backdrop(&mut canvas, map);
        let quarter = || Plane::new(QUARTER_W, QUARTER_H);
        Renderer {
            canvas,
            reflect,
            ranges: Vec::with_capacity(RAYS + 1),
            light: vec![0.0; HALF_W * HALF_H],
            wake: Plane::new(HALF_W, HALF_H),
            cyan_glow: quarter(),
            orange_glow: quarter(),
            wide: quarter(),
            scratch: Vec::new(),
            density: vec![0.0; WIDTH * HEIGHT],
            touched: Vec::new(),
            ramp: (0..256).map(|i| swarm_colour(i as f32 / 255.0)).collect(),
            shown: Vec::new(),
            rebase: false,
            hits: VecDeque::new(),
            trail: VecDeque::new(),
            last_robot: None,
            reticle: Reticle::default(),
            was_locked: false,
            pulse: None,
            jump: None,
        }
    }

    pub fn pixels(&self) -> &[u8] {
        &self.canvas.pixels
    }

    /// Forget everything animated and show this simulation as it is now.
    pub fn reset(&mut self, sim: &Sim) {
        self.wake.data.fill(0.0);
        self.shown.clear();
        self.hits.clear();
        self.last_robot = None;
        self.was_locked = false;
        self.pulse = None;
        self.jump = None;
        let p = sim.estimated_pose();
        self.reticle = Reticle {
            x: p.x,
            y: p.y,
            theta: p.theta,
            radius: 90.0,
            ..Reticle::default()
        };
        self.draw(sim, false);
    }

    /// The filter was reset: let the swarm fly to its new places.
    pub fn mark_restart(&mut self) {
        self.rebase = true;
    }

    /// Animate the robot being carried off.
    pub fn mark_kidnap(&mut self, from: Pose, to: Pose) {
        self.jump = Some(Jump { from, to, age: 0.0 });
        self.last_robot = None;
    }

    /// Draw one frame. `scanned` says that the filter has just used a new scan.
    pub fn draw(&mut self, sim: &Sim, scanned: bool) {
        self.cyan_glow.data.fill(0.0);
        self.orange_glow.data.fill(0.0);

        let rebase = scanned || std::mem::take(&mut self.rebase);
        self.move_swarm(sim, rebase);
        self.move_reticle(sim, rebase);
        self.age_marks(sim, scanned);
        self.cast_light(sim);
        self.bloom();
        self.mix_soft_light();
        self.canvas.composite();

        self.draw_hits();
        self.draw_trail();
        self.draw_jump();
        self.draw_swarm();
        self.draw_robot(sim.robot());
        self.draw_reticle();
    }

    /// Glide every dot towards its particle and lay down light on the way.
    /// Between filter updates the dots simply follow the odometry.
    fn move_swarm(&mut self, sim: &Sim, rebase: bool) {
        let filter = sim.filter();
        let particles = filter.particles();
        let pending = sim.pending_odometry();
        if self.shown.len() != particles.len() {
            self.shown = particles
                .iter()
                .map(|p| Dot {
                    x: p.x,
                    y: p.y,
                    lag_x: 0.0,
                    lag_y: 0.0,
                })
                .collect();
        }
        for v in &mut self.wake.data {
            // The subtraction stops the tail from decaying forever through
            // denormal numbers, which are very slow.
            *v = (*v * 0.86 - 1e-4).max(0.0);
        }
        let n = particles.len() as f32;
        // The look should not depend on how many particles there are.
        let unit = 5000.0 / n;
        for ((p, &w), at) in particles.iter().zip(filter.weights()).zip(&mut self.shown) {
            let target = p.compose(pending);
            let (x0, y0) = (at.x, at.y);
            if rebase {
                at.lag_x = x0 - target.x;
                at.lag_y = y0 - target.y;
            }
            at.lag_x *= 0.89;
            at.lag_y *= 0.89;
            at.x = target.x + at.lag_x;
            at.y = target.y + at.lag_y;
            let (x, y) = (at.x * SCALE, at.y * SCALE);
            let light = (w * n).min(4.0) * unit;

            // Wake: a stroke from the previous position.
            let (hx, hy) = (x * 0.5, y * 0.5);
            let (dx, dy) = (hx - x0 * SCALE * 0.5, hy - y0 * SCALE * 0.5);
            let steps = (dx.abs().max(dy.abs()) as i32 + 1).min(48);
            let share = light * 0.3 / (steps as f32).sqrt();
            for k in 0..steps {
                let t = k as f32 / steps as f32;
                self.wake.splat(hx - dx * t, hy - dy * t, share);
            }
            self.cyan_glow.splat(x * 0.25, y * 0.25, light);

            // The dot itself, about three pixels wide.
            let (cx, cy) = (x as i32, y as i32);
            if cx < 1 || cy < 1 || cx >= WIDTH as i32 - 1 || cy >= HEIGHT as i32 - 1 {
                continue;
            }
            for py in cy - 1..=cy + 1 {
                for px in cx - 1..=cx + 1 {
                    let (ex, ey) = (px as f32 + 0.5 - x, py as f32 + 0.5 - y);
                    let v = 1.0 - (ex * ex + ey * ey) * 0.42;
                    if v > 0.0 {
                        let i = py as usize * WIDTH + px as usize;
                        if self.density[i] == 0.0 {
                            self.touched.push(i as u32);
                        }
                        self.density[i] += v * light;
                    }
                }
            }
        }
    }

    fn move_reticle(&mut self, sim: &Sim, rebase: bool) {
        let estimate = sim.filter().estimate();
        let locked = estimate.converged();
        let goal = sim.estimated_pose();
        let r = &mut self.reticle;
        let ease = if locked { 0.22 } else { 0.07 };
        if rebase {
            r.lag = Pose::new(r.x - goal.x, r.y - goal.y, wrap_angle(r.theta - goal.theta));
        }
        let keep = 1.0 - ease;
        r.lag = Pose::new(r.lag.x * keep, r.lag.y * keep, r.lag.theta * keep);
        r.x = goal.x + r.lag.x;
        r.y = goal.y + r.lag.y;
        r.theta = wrap_angle(goal.theta + r.lag.theta);
        let radius = if locked {
            RETICLE_LOCKED
        } else {
            38.0 + 62.0 * (1.0 - estimate.mass).clamp(0.0, 1.0)
        };
        r.radius += 0.12 * (radius - r.radius);
        r.lock += 0.10 * (f32::from(u8::from(locked)) - r.lock);
        r.spin = wrap_angle(r.spin + 0.02 * (1.0 - r.lock));

        if locked && !self.was_locked {
            self.pulse = Some(0.0);
        }
        self.was_locked = locked;
    }

    fn age_marks(&mut self, sim: &Sim, scanned: bool) {
        let robot = sim.robot();
        if scanned {
            let scan = sim.scan();
            for (b, &range) in scan.bearings.iter().zip(&scan.ranges) {
                if range < scan.max_range {
                    let (s, c) = (robot.theta + b).sin_cos();
                    self.hits.push_back(Hit {
                        x: (robot.x + c * range) * SCALE,
                        y: (robot.y + s * range) * SCALE,
                        age: 0.0,
                    });
                }
            }
        }
        for hit in &mut self.hits {
            hit.age += 1.0;
            let fresh = hit.fresh();
            if fresh > 0.0 {
                let amount = 1.3 * fresh * fresh * hit.ease();
                self.orange_glow.splat(hit.x * 0.25, hit.y * 0.25, amount);
            }
        }
        while self.hits.front().is_some_and(|h| h.age >= HIT_LIFE) {
            self.hits.pop_front();
        }

        for t in &mut self.trail {
            t.2 += 1.0;
        }
        while self.trail.front().is_some_and(|t| t.2 >= TRAIL_LIFE) {
            self.trail.pop_front();
        }
        if self.last_robot.is_none() {
            // Do not draw a line across a teleport.
            self.trail.clear();
        }
        if self.last_robot.is_none_or(|p| p.distance(robot) > 0.05) {
            self.trail
                .push_back((robot.x * SCALE, robot.y * SCALE, 0.0));
            self.last_robot = Some(robot);
        }

        self.pulse = self.pulse.map(|a| a + 1.0).filter(|&a| a < PULSE_LIFE);
        if let Some(jump) = &mut self.jump {
            jump.age += 1.0;
            if jump.age >= JUMP_LIFE {
                self.jump = None;
            }
        }
    }

    /// Fill `light` with what the scanner can see from the robot, fading with
    /// distance and reaching a little way into the walls to catch their rims.
    fn cast_light(&mut self, sim: &Sim) {
        const REACH: f32 = 6.0;
        let robot = sim.robot();
        self.ranges.clear();
        // Bounds of the visible area, relative to the robot.
        let (mut left, mut right, mut up, mut down) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
        for i in 0..RAYS {
            let angle = i as f32 / RAYS as f32 * TAU;
            let range = sim.map().raycast(robot.x, robot.y, angle, REACH) + 0.09;
            let (s, c) = angle.sin_cos();
            (left, right) = (left.min(c * range), right.max(c * range));
            (up, down) = (up.min(s * range), down.max(s * range));
            self.ranges.push(range);
        }
        self.ranges.push(self.ranges[0]);

        let metres = 2.0 / SCALE;
        // Come up gently after a teleport.
        let level = self.jump.as_ref().map_or(1.0, |j| (j.age / 30.0).min(1.0));
        let pixel = |m: f32, limit: usize| ((m / metres).max(0.0) as usize).min(limit);
        let columns = pixel(robot.x + left, HALF_W)..pixel(robot.x + right + 0.05, HALF_W);
        self.light.fill(0.0);
        for y in pixel(robot.y + up, HALF_H)..pixel(robot.y + down + 0.05, HALF_H) {
            let dy = (y as f32 + 0.5) * metres - robot.y;
            let row = y * HALF_W + columns.start..y * HALF_W + columns.end;
            let lights = self.light[row.clone()].iter_mut().zip(&self.reflect[row]);
            for (x, (light, &reflect)) in columns.clone().zip(lights) {
                let dx = (x as f32 + 0.5) * metres - robot.x;
                let sq = dx * dx + dy * dy;
                if reflect == 0.0 || sq > REACH * REACH {
                    continue;
                }
                let turn = turns(dx, dy) * RAYS as f32;
                let i = (turn as usize).min(RAYS - 1);
                let t = turn - i as f32;
                let d = sq.sqrt();
                let seen = |r: f32| ((r - d) * 28.0).clamp(0.0, 1.0);
                let seen = seen(self.ranges[i]) * (1.0 - t) + seen(self.ranges[i + 1]) * t;
                if seen > 0.0 {
                    let fade = 1.0 - d / REACH;
                    *light = level * seen * reflect * fade * fade / (0.55 + 0.55 * d);
                }
            }
        }
    }

    /// Blur the bright spots twice: a tight halo and a wide haze.
    fn bloom(&mut self) {
        let r = &self.reticle;
        let glow = 0.25 + 0.75 * r.lock;
        let (x, y, radius) = (r.x * SCALE * 0.25, r.y * SCALE * 0.25, r.radius * 0.25);
        circle(&mut self.orange_glow, x, y, radius, 0.5 * glow);
        if let Some(age) = self.pulse {
            let t = age / PULSE_LIFE;
            let amount = 0.7 * (1.0 - t) * (1.0 - t);
            circle(&mut self.orange_glow, x, y, pulse_radius(t) * 0.25, amount);
        }
        for v in &mut self.cyan_glow.data {
            // Compress, or a converged swarm would light up the whole room.
            *v = *v * 9.0 / (9.0 + *v);
        }
        for glow in [&mut self.cyan_glow, &mut self.orange_glow] {
            glow.blur(1, &mut self.scratch);
            glow.blur(2, &mut self.scratch);
        }
        self.wide.data.copy_from_slice(&self.cyan_glow.data);
        self.wide.blur(7, &mut self.scratch);
        self.wide.blur(7, &mut self.scratch);
    }

    fn mix_soft_light(&mut self) {
        let mut cyan = [0.0f32; HALF_W];
        let mut orange = [0.0f32; HALF_W];
        let mut wide = [0.0f32; HALF_W];
        for y in 0..HALF_H {
            self.cyan_glow.upsample_row(y, &mut cyan);
            self.orange_glow.upsample_row(y, &mut orange);
            self.wide.upsample_row(y, &mut wide);
            let start = y * HALF_W;
            let light = &self.light[start..start + HALF_W];
            let wake = &self.wake.data[start..start + HALF_W];
            let reflect = &self.reflect[start..start + HALF_W];
            let out = &mut self.canvas.soft[start..start + HALF_W];
            for (x, out) in out.iter_mut().enumerate() {
                let halo = cyan[x] / (1.0 + 0.3 * cyan[x]);
                // Walls are taller than the swarm, so its haze hardly shows on them.
                let haze = if reflect[x] == 0.0 { 0.35 } else { 1.0 };
                let teal = 0.5 * wake[x] / (1.0 + wake[x]) + 0.15 * halo + haze * wide[x];
                let warm = light[x] + 0.55 * orange[x];
                let level = |v: f32| v.min(4080.0) as u16;
                *out = pack(
                    level(620.0 * teal + 3900.0 * warm),
                    level(2900.0 * teal + 1720.0 * warm),
                    level(3300.0 * teal + 1020.0 * warm),
                    0,
                );
            }
        }
    }

    fn draw_hits(&mut self) {
        for hit in &self.hits {
            let fresh = hit.fresh();
            let old = 1.0 - hit.age / HIT_LIFE;
            let amount = hit.ease() * (0.45 * old + 0.55 * fresh);
            let colour = mix(ORANGE, LIGHT, 0.5 * fresh);
            self.canvas
                .spark(hit.x, hit.y, 1.1 + 1.0 * fresh, colour, amount);
        }
    }

    fn draw_trail(&mut self) {
        let level = |age: f32| 0.42 * (1.0 - age / TRAIL_LIFE).powi(2);
        for i in 1..self.trail.len() {
            let (a, b) = (self.trail[i - 1], self.trail[i]);
            self.canvas
                .line((a.0, a.1), (b.0, b.1), LIGHT, level(a.2), level(b.2));
        }
    }

    /// Both ends of a teleport: the old body scatters outwards, a streak runs
    /// to the new place, and a ring closes in on it.
    fn draw_jump(&mut self) {
        let Some(jump) = &self.jump else { return };
        let t = jump.age / JUMP_LIFE;
        let fade = (1.0 - t) * (1.0 - t);
        let (x0, y0) = (jump.from.x * SCALE, jump.from.y * SCALE);
        let (x1, y1) = (jump.to.x * SCALE, jump.to.y * SCALE);
        for k in 0..40 {
            // Golden-angle spacing looks scattered but is the same every time.
            let (s, c) = (k as f32 * 2.399_963).sin_cos();
            let spread = (k as f32 + 0.5).sqrt() / 6.3;
            let r = 15.0 * spread + 58.0 * (1.0 - fade) * (0.35 + 0.65 * spread);
            self.canvas
                .spark(x0 + c * r, y0 + s * r, 1.7, LIGHT, 0.9 * fade);
        }
        // The streak's tail catches up with its head.
        let head = (t * 2.2).min(1.0);
        let tail = ((t - 0.25) * 1.6).clamp(0.0, 1.0);
        let at = |k: f32| (x0 + (x1 - x0) * k, y0 + (y1 - y0) * k);
        self.canvas
            .line(at(tail), at(head), LIGHT, 0.05 * fade, 0.7 * fade);
        let alpha = 0.7 * (1.0 - t) * (t * 6.0).min(1.0);
        self.canvas
            .ring(x1, y1, 17.0 + 60.0 * fade, 1.6, LIGHT, alpha);
    }

    /// A dark puck with a bright rim and nose. It is slightly see-through, so
    /// that a converged swarm glows inside it without washing it out.
    fn draw_robot(&mut self, p: Pose) {
        let (x, y) = (p.x * SCALE, p.y * SCALE);
        let (s, c) = p.theta.sin_cos();
        let canvas = &mut self.canvas;
        canvas.disc(x, y, 18.5, BACKGROUND, 0.6);
        canvas.disc(x, y, 14.0, mix(BACKGROUND, WALL, 0.35), 0.78);
        // Wheels.
        for side in [-10.0, 10.0] {
            for k in -4..=4 {
                let (wx, wy) = (c * k as f32 - s * side, s * k as f32 + c * side);
                canvas.disc(x + wx, y + wy, 1.7, MUTED, 0.8);
            }
        }
        canvas.ring(x, y, 14.0, 2.4, LIGHT, 1.0);
        // Nose: a wedge from the rim outwards.
        for py in (y - 24.0) as i32..=(y + 24.0) as i32 {
            for px in (x - 24.0) as i32..=(x + 24.0) as i32 {
                let (dx, dy) = (px as f32 + 0.5 - x, py as f32 + 0.5 - y);
                let (forward, side) = (dx * c + dy * s, (dy * c - dx * s).abs());
                let inside = ((22.0 - forward) * 0.62 - side).min(forward - 11.0);
                canvas.blend(px, py, LIGHT, (inside + 0.5).clamp(0.0, 1.0));
            }
        }
    }

    fn draw_swarm(&mut self) {
        for &i in &self.touched {
            let d = std::mem::take(&mut self.density[i as usize]);
            let tone = d / (d + 1.6);
            let colour = self.ramp[(tone * 255.0) as usize];
            self.canvas.add_at(i as usize, colour, 1.0);
        }
        self.touched.clear();
    }

    /// Four arcs that turn and wander while searching, and close up around the
    /// robot at lock. The longest tick shows the estimated heading.
    fn draw_reticle(&mut self) {
        let r = &self.reticle;
        let (x, y) = (r.x * SCALE, r.y * SCALE);
        let alpha = 0.55 + 0.45 * r.lock;
        let half_arc = 0.42 + 0.22 * r.lock;
        let base = r.spin * (1.0 - r.lock) + r.theta;
        let reach = r.radius + 3.0;
        for py in (y - reach) as i32..=(y + reach) as i32 {
            for px in (x - reach) as i32..=(x + reach) as i32 {
                let (dx, dy) = (px as f32 + 0.5 - x, py as f32 + 0.5 - y);
                let sq = dx * dx + dy * dy;
                if sq > reach * reach || sq < (r.radius - 3.0).powi(2) {
                    continue;
                }
                let on = 1.5 - (sq.sqrt() - r.radius).abs();
                // Angle from the middle of the nearest arc.
                let from_mid = (dy.atan2(dx) - base).rem_euclid(FRAC_PI_2) - FRAC_PI_2 * 0.5;
                let end = (half_arc - from_mid.abs()) * r.radius;
                let cover = on.min(end + 0.5).clamp(0.0, 1.0);
                self.canvas.blend(px, py, ORANGE, alpha * cover);
            }
        }
        for k in 0..4 {
            let (s, c) = (base + k as f32 * FRAC_PI_2).sin_cos();
            let length = if k == 0 { 14.0 } else { 6.0 };
            let (a, b) = (r.radius, r.radius + length);
            for side in [-0.5, 0.5] {
                let from = (x + c * a - s * side, y + s * a + c * side);
                let to = (x + c * b - s * side, y + s * b + c * side);
                self.canvas.line(from, to, ORANGE, 0.8 * alpha, 0.8 * alpha);
            }
        }
        if let Some(age) = self.pulse {
            let t = age / PULSE_LIFE;
            let alpha = 0.6 * (1.0 - t) * (1.0 - t);
            self.canvas.ring(x, y, pulse_radius(t), 1.8, ORANGE, alpha);
        }
    }
}

impl Hit {
    /// 1 for a new reading, 0 after two thirds of a second.
    fn fresh(&self) -> f32 {
        (1.0 - self.age / 40.0).max(0.0)
    }

    /// Fade in over a few frames, so that scans do not flicker.
    fn ease(&self) -> f32 {
        (self.age / 6.0).min(1.0)
    }
}

fn pulse_radius(t: f32) -> f32 {
    RETICLE_LOCKED + 75.0 * (1.0 - (1.0 - t) * (1.0 - t))
}

/// Splat a circle of light with `amount` per pixel of its length.
fn circle(plane: &mut Plane, x: f32, y: f32, radius: f32, amount: f32) {
    let n = (radius * TAU).ceil().max(1.0);
    for i in 0..n as i32 {
        let (s, c) = (i as f32 / n * TAU).sin_cos();
        plane.splat(x + c * radius, y + s * radius, amount);
    }
}

/// Direction of a vector as a fraction of a turn in `[0, 1]`: a polynomial
/// stand-in for `atan2`, which is too slow to call for every pixel.
fn turns(dx: f32, dy: f32) -> f32 {
    let (ax, ay) = (dx.abs(), dy.abs());
    let k = ax.min(ay) / ax.max(ay).max(1e-9);
    let k2 = k * k;
    let eighth = k * (0.159_01 + k2 * (-0.051_12 + k2 * (0.023_74 - k2 * 0.006_65)));
    let quarter = if ay > ax { 0.25 - eighth } else { eighth };
    let half = if dx < 0.0 { 0.5 - quarter } else { quarter };
    if dy < 0.0 {
        1.0 - half
    } else {
        half
    }
}

/// Faint teal, then cyan, then white-hot.
fn swarm_colour(t: f32) -> Rgb {
    const TEAL: Rgb = [20, 104, 118];
    const HOT: Rgb = [232, 252, 255];
    if t < 0.35 {
        mix([0; 3], TEAL, t / 0.35)
    } else if t < 0.8 {
        mix(TEAL, CYAN, (t - 0.35) / 0.45)
    } else {
        mix(CYAN, HOT, (t - 0.8) / 0.2)
    }
}

/// Paint the floor plan and work out how each surface takes the light.
/// Returns the reflectance at half resolution.
fn paint_backdrop(canvas: &mut Canvas, map: &Map) -> Vec<f32> {
    let mut reflect = vec![0.0f32; WIDTH * HEIGHT];
    for (i, r) in reflect.iter_mut().enumerate() {
        let (x, y) = ((i % WIDTH) as i32, (i / WIDTH) as i32);
        let (colour, amount) = if solid(map, x, y) {
            wall_pixel(map, x, y)
        } else {
            floor_pixel(map, x, y)
        };
        let [red, green, blue] = colour.map(u16::from);
        canvas.backdrop[i] = pack(red, green, blue, 255);
        *r = amount;
    }
    (0..HALF_W * HALF_H)
        .map(|i| {
            let j = i / HALF_W * 2 * WIDTH + i % HALF_W * 2;
            let four = [j, j + 1, j + WIDTH, j + WIDTH + 1];
            four.iter().map(|&k| reflect[k]).sum::<f32>() * 0.25
        })
        .collect()
}

fn solid(map: &Map, x: i32, y: i32) -> bool {
    let cell = (CELL * SCALE) as i32;
    map.solid_cell(x.div_euclid(cell), y.div_euclid(cell))
}

fn floor_pixel(map: &Map, x: i32, y: i32) -> (Rgb, f32) {
    let d = map.clearance(x as f32 / SCALE, y as f32 / SCALE);
    // Darker where the floor meets a wall, more so just below one.
    let under = (1..=14).find(|&r| solid(map, x, y - r)).unwrap_or(14);
    let shade = (0.25 + d * 2.2).min(1.0) * (0.45 + 0.55 * under as f32 / 14.0);
    let floor = mix([0x08, 0x0a, 0x0c], FLOOR, shade);
    if x % 80 == 0 || y % 80 == 0 {
        (mix(floor, WALL, 0.22), 0.80)
    } else if x % 40 == 0 || y % 40 == 0 {
        (mix(floor, WALL, 0.09), 0.50)
    } else {
        (floor, 0.36)
    }
}

fn wall_pixel(map: &Map, x: i32, y: i32) -> (Rgb, f32) {
    /// Height of the visible front face of a wall, in pixels.
    const FACE: i32 = 8;
    if let Some(r) = (1..=FACE).find(|&r| !solid(map, x, y + r)) {
        return if r == FACE {
            (mix(WALL, LIGHT, 0.45), 1.3)
        } else {
            // Lit from above: brighter towards its top edge.
            let t = r as f32 / FACE as f32;
            (mix(BACKGROUND, WALL, 0.35 + 0.35 * t), 1.5)
        };
    }
    // Bevel: brightest at the rim, settling into the flat top.
    let rim = (1..=6).find(|&r| {
        let around = [-r, 0, r];
        around
            .iter()
            .any(|dy| around.iter().any(|dx| !solid(map, x + dx, y + dy)))
    });
    match rim {
        Some(1) => (mix(WALL, LIGHT, 0.12), 1.8),
        Some(2) => (mix(BACKGROUND, WALL, 0.80), 1.5),
        Some(r) => {
            let t = (r - 2) as f32 / 4.0;
            (mix(BACKGROUND, WALL, 0.50 - 0.24 * t), 0.7 * (1.0 - t))
        }
        None => (mix(BACKGROUND, WALL, 0.26), 0.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn turns_matches_the_true_angle() {
        for i in 0..5000 {
            let a = (i as f32 + 0.5) / 5000.0;
            let (s, c) = (a * TAU).sin_cos();
            assert!((turns(3.0 * c, 3.0 * s) - a).abs() < 5e-4, "{a}");
        }
        assert!(turns(0.0, 0.0).is_finite());
    }
}
