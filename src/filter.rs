//! Augmented Monte Carlo localization.
//!
//! The structure follows Thrun, Burgard and Fox, "Probabilistic Robotics":
//! a sampled odometry motion model, a likelihood-field range model,
//! low-variance resampling, and random particles injected when the short-term
//! measurement likelihood drops below its long-term average.

use crate::geom::{wrap_angle, Pose};
use crate::map::Map;
use crate::rng::Rng;

/// Tuning constants. The defaults suit the built-in map and simulated lidar.
#[derive(Clone, Debug)]
pub struct FilterConfig {
    pub particles: usize,
    /// Width of the likelihood field, in metres. Wider than the real sensor
    /// noise, so that a particle near the right pose still gets credit.
    pub hit_sigma: f32,
    /// Floor on each beam's likelihood, so one bad beam cannot veto a pose.
    pub hit_floor: f32,
    /// Exponent on the scan likelihood. Neighbouring beams see the same wall,
    /// so treating them all as independent would be overconfident. A low value
    /// also keeps rival guesses alive until motion has ruled them out.
    pub beam_weight: f32,
    /// Resample when the effective sample size falls below this fraction.
    pub resample_below: f32,
    /// Smoothing rates of the long- and short-term likelihood averages.
    pub alpha_slow: f32,
    pub alpha_fast: f32,
    /// Upper limit on the fraction of particles replaced in one update.
    pub max_injection: f32,
}

impl Default for FilterConfig {
    fn default() -> Self {
        FilterConfig {
            particles: 5000,
            hit_sigma: 0.2,
            hit_floor: 0.05,
            beam_weight: 0.06,
            resample_below: 0.5,
            alpha_slow: 0.005,
            alpha_fast: 0.3,
            max_injection: 0.1,
        }
    }
}

/// One range scan: bearings relative to the robot, and measured ranges.
#[derive(Clone, Debug, Default)]
pub struct Scan {
    pub bearings: Vec<f32>,
    pub ranges: Vec<f32>,
    /// Readings at or beyond this are treated as "nothing seen".
    pub max_range: f32,
}

/// Odometry noise as variance per unit of motion, so that the result does not
/// depend on how a path is split into steps.
#[derive(Clone, Copy, Debug)]
pub struct MotionNoise {
    /// Position variance per metre driven (m^2/m).
    pub trans_per_m: f32,
    /// Heading variance per metre driven (rad^2/m).
    pub rot_per_m: f32,
    /// Heading variance per radian turned (rad^2/rad).
    pub rot_per_rad: f32,
}

impl MotionNoise {
    /// Default wheel-odometry noise multiplied by `level` (1 = default).
    pub fn level(level: f32) -> Self {
        let v = level * level;
        MotionNoise {
            trans_per_m: 0.0016 * v,
            rot_per_m: 0.0016 * v,
            rot_per_rad: 0.0016 * v,
        }
    }

    /// Perturb a body-frame motion with this noise.
    pub fn sample(&self, d: Pose, rng: &mut Rng) -> Pose {
        let dist = d.x.hypot(d.y);
        let st = (self.trans_per_m * dist).sqrt();
        let sr = (self.rot_per_m * dist + self.rot_per_rad * d.theta.abs()).sqrt();
        Pose {
            x: d.x + st * rng.gaussian(),
            y: d.y + 0.5 * st * rng.gaussian(),
            theta: d.theta + sr * rng.gaussian(),
        }
    }
}

/// The filter's best guess, taken from the heaviest cluster of particles.
#[derive(Clone, Copy, Debug, Default)]
pub struct Estimate {
    pub pose: Pose,
    /// Fraction of all weight that lies in the cluster.
    pub mass: f32,
    /// RMS distance of the cluster from its mean, in metres.
    pub spread: f32,
}

impl Estimate {
    /// Most of the belief sits in one tight cluster. This says the filter is
    /// confident, not that it is right.
    pub fn converged(&self) -> bool {
        self.mass > 0.7 && self.spread < 0.25
    }
}

pub struct Filter {
    pub config: FilterConfig,
    particles: Vec<Pose>,
    weights: Vec<f32>,
    /// Log likelihood of a scan endpoint, per fine map cell.
    log_field: Vec<f32>,
    log_floor: f32,
    slow: f32,
    fast: f32,
    estimate: Estimate,
    injected: usize,
    // Scratch buffers, kept to avoid allocating on every update.
    logs: Vec<f32>,
    copies: Vec<u32>,
    endpoints: Vec<(f32, f32)>,
}

impl Filter {
    /// A filter with no idea where it is: particles spread over all floor.
    pub fn new(map: &Map, config: FilterConfig, rng: &mut Rng) -> Filter {
        let floor = config.hit_floor.clamp(1e-6, 1.0);
        let k = -0.5 / (config.hit_sigma * config.hit_sigma);
        let log_field = map
            .field()
            .iter()
            .map(|d| ((1.0 - floor) * (k * d * d).exp() + floor).ln())
            .collect();
        let mut filter = Filter {
            config,
            particles: Vec::new(),
            weights: Vec::new(),
            log_field,
            log_floor: floor.ln(),
            slow: 0.0,
            fast: 0.0,
            estimate: Estimate::default(),
            injected: 0,
            logs: Vec::new(),
            copies: Vec::new(),
            endpoints: Vec::new(),
        };
        filter.scatter(map, rng);
        filter
    }

    /// Forget everything: uniform particles, equal weights.
    pub fn scatter(&mut self, map: &Map, rng: &mut Rng) {
        let n = self.config.particles.max(1);
        self.particles.clear();
        self.particles.extend((0..n).map(|_| map.random_pose(rng)));
        self.weights.clear();
        self.weights.resize(n, 1.0 / n as f32);
        self.slow = 0.0;
        self.fast = 0.0;
        self.injected = 0;
        self.estimate = cluster(&self.particles, &self.weights, map);
    }

    pub fn particles(&self) -> &[Pose] {
        &self.particles
    }

    pub fn weights(&self) -> &[f32] {
        &self.weights
    }

    pub fn estimate(&self) -> Estimate {
        self.estimate
    }

    /// Random particles added by the most recent update.
    pub fn injected(&self) -> usize {
        self.injected
    }

    /// Motion update: move every particle by the odometry plus its own noise.
    pub fn predict(&mut self, odometry: Pose, noise: &MotionNoise, rng: &mut Rng) {
        for p in &mut self.particles {
            *p = p.compose(noise.sample(odometry, rng));
        }
    }

    /// Measurement update, then resampling if it is needed.
    pub fn correct(&mut self, map: &Map, scan: &Scan, rng: &mut Rng) {
        self.endpoints.clear();
        for (&b, &r) in scan.bearings.iter().zip(&scan.ranges) {
            if r < scan.max_range {
                self.endpoints.push((r * b.cos(), r * b.sin()));
            }
        }
        self.injected = 0;
        if !self.endpoints.is_empty() {
            self.weigh(map);
            let ess = effective_sample_size(&self.weights);
            let n = self.particles.len();
            // How much worse the scans fit lately than they usually do.
            let drop = (1.0 - self.fast / self.slow).clamp(0.0, self.config.max_injection);
            // Small dips are ordinary sensor noise.
            let inject = if drop > 0.03 {
                (drop * n as f32) as usize
            } else {
                0
            };
            if inject > 0 || ess < self.config.resample_below * n as f32 {
                self.resample(map, inject, rng);
            }
        }
        self.estimate = cluster(&self.particles, &self.weights, map);
    }

    /// Multiply weights by the scan likelihood and update the running averages.
    fn weigh(&mut self, map: &Map) {
        let beams = self.endpoints.len() as f32;
        self.logs.clear();
        let mut quality = 0.0;
        for (p, &w) in self.particles.iter().zip(&self.weights) {
            let log = if map.solid_at(p.x, p.y) {
                // A robot cannot be inside a wall.
                2.0 * beams * self.log_floor
            } else {
                let (s, c) = p.theta.sin_cos();
                self.endpoints
                    .iter()
                    .map(|&(ex, ey)| {
                        map.fine_index(p.x + c * ex - s * ey, p.y + s * ex + c * ey)
                            .map_or(self.log_floor, |i| self.log_field[i])
                    })
                    .sum()
            };
            // Per-beam geometric mean likelihood, in (0, 1].
            quality += w * (log / beams).exp();
            self.logs.push(log * self.config.beam_weight);
        }
        reweigh(&mut self.weights, &self.logs);

        if self.slow == 0.0 {
            self.slow = quality;
            self.fast = quality;
        } else {
            self.slow += self.config.alpha_slow * (quality - self.slow);
            self.fast += self.config.alpha_fast * (quality - self.fast);
        }
        // When things go better than usual there is nothing to recover from,
        // so let the long-term average catch up instead of lagging behind.
        self.slow = self.slow.max(self.fast);
    }

    /// Survivors stay in their slot; extra copies and injected particles take
    /// over the slots of those that died. The set is what plain resampling
    /// would give, and a viewer can follow each slot from frame to frame.
    fn resample(&mut self, map: &Map, inject: usize, rng: &mut Rng) {
        let n = self.particles.len();
        let inject = inject.min(n);
        self.copies.clear();
        self.copies.resize(n, 0);
        let copies = &mut self.copies;
        low_variance_resample(&self.weights, n - inject, rng.uniform(), |i| copies[i] += 1);

        let mut free: Vec<usize> = (0..n).filter(|&i| self.copies[i] == 0).collect();
        for parent in 0..n {
            for _ in 1..self.copies[parent] {
                if let Some(slot) = free.pop() {
                    self.particles[slot] = self.particles[parent];
                }
            }
        }
        // Exactly `inject` slots are left over.
        for slot in free {
            self.particles[slot] = map.random_pose(rng);
        }
        self.weights.fill(1.0 / n as f32);
        self.injected = inject;
    }
}

/// Scale weights so they sum to one. If they are all zero, or not finite,
/// they carry no information and become uniform.
pub fn normalize(weights: &mut [f32]) {
    let total: f64 = weights.iter().map(|&w| f64::from(w)).sum();
    if total.is_finite() && total > 0.0 && weights.iter().all(|&w| w >= 0.0) {
        for w in weights.iter_mut() {
            *w = (f64::from(*w) / total) as f32;
        }
    } else if !weights.is_empty() {
        let n = weights.len() as f32;
        weights.fill(1.0 / n);
    }
}

/// Multiply weights by `exp(logs)` and normalise. Subtracting the largest log
/// first keeps the best particle from underflowing.
pub fn reweigh(weights: &mut [f32], logs: &[f32]) {
    let best = logs.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    for (w, &l) in weights.iter_mut().zip(logs) {
        *w *= (l - best).exp();
    }
    normalize(weights);
}

/// `1 / sum(w^2)`: N for equal weights, 1 when one particle has everything.
pub fn effective_sample_size(weights: &[f32]) -> f32 {
    let sum: f32 = weights.iter().map(|w| w * w).sum();
    if sum > 0.0 {
        1.0 / sum
    } else {
        0.0
    }
}

/// Low-variance (systematic) resampling. One random number `start` in `[0, 1)`
/// places `count` evenly spaced pointers over the cumulative weights, so a
/// particle with weight `w` is picked `floor(w * count)` or one more times.
pub fn low_variance_resample(
    weights: &[f32],
    count: usize,
    start: f32,
    mut pick: impl FnMut(usize),
) {
    if weights.is_empty() || count == 0 {
        return;
    }
    let total: f64 = weights.iter().map(|&w| f64::from(w)).sum();
    let step = total / count as f64;
    let mut i = 0;
    let mut cumulative = f64::from(weights[0]);
    for m in 0..count {
        let target = (m as f64 + f64::from(start)) * step;
        while cumulative <= target && i + 1 < weights.len() {
            i += 1;
            cumulative += f64::from(weights[i]);
        }
        pick(i);
    }
}

/// Find the heaviest cluster: histogram the particles into coarse pose bins,
/// then average everything close to the heaviest bin. A plain weighted mean
/// would land between hypotheses, often inside a wall.
fn cluster(particles: &[Pose], weights: &[f32], map: &Map) -> Estimate {
    const BIN: f32 = 0.5;
    const TURNS: usize = 8;
    const RADIUS: f32 = 0.6;
    let cols = (map.cols() as f32 * crate::map::CELL / BIN).ceil() as usize + 1;
    let rows = (map.rows() as f32 * crate::map::CELL / BIN).ceil() as usize + 1;
    let bin = |p: &Pose| {
        let x = ((p.x / BIN).max(0.0) as usize).min(cols - 1);
        let y = ((p.y / BIN).max(0.0) as usize).min(rows - 1);
        let turn = (p.theta / std::f32::consts::TAU + 0.5) * TURNS as f32;
        ((y * cols + x) * TURNS) + (turn.max(0.0) as usize).min(TURNS - 1)
    };
    let mut bins = vec![0.0f32; cols * rows * TURNS];
    for (p, &w) in particles.iter().zip(weights) {
        bins[bin(p)] += w;
    }
    let top = (0..bins.len()).fold(0, |a, b| if bins[b] > bins[a] { b } else { a });

    // Seed with the heaviest bin's own mean, then widen to its neighbourhood.
    let mut pose = mean_where(particles, weights, |p| bin(p) == top).0;
    let mut mass = 0.0;
    for _ in 0..2 {
        let near = |p: &Pose| p.distance(pose) < RADIUS && p.heading_error(pose) < 0.8;
        (pose, mass) = mean_where(particles, weights, near);
    }
    let (mut sum, mut total) = (0.0, 0.0);
    for (p, &w) in particles.iter().zip(weights) {
        if p.distance(pose) < RADIUS && p.heading_error(pose) < 0.8 {
            sum += w * p.distance(pose).powi(2);
            total += w;
        }
    }
    let spread = if total > 0.0 {
        (sum / total).sqrt()
    } else {
        f32::INFINITY
    };
    Estimate { pose, mass, spread }
}

fn mean_where(particles: &[Pose], weights: &[f32], keep: impl Fn(&Pose) -> bool) -> (Pose, f32) {
    let (mut x, mut y, mut s, mut c, mut total) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for (p, &w) in particles.iter().zip(weights) {
        if keep(p) {
            let (ps, pc) = p.theta.sin_cos();
            x += w * p.x;
            y += w * p.y;
            s += w * ps;
            c += w * pc;
            total += w;
        }
    }
    if total <= 0.0 {
        return (particles.first().copied().unwrap_or_default(), 0.0);
    }
    let pose = Pose::new(x / total, y / total, wrap_angle(s.atan2(c)));
    (pose, total)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resampling_preserves_expected_counts() {
        let weights = [0.1, 0.0, 0.25, 0.05, 0.6];
        let (count, trials) = (37, 4000);
        let mut rng = Rng::new(11);
        let mut totals = [0usize; 5];
        for _ in 0..trials {
            let mut counts = [0usize; 5];
            low_variance_resample(&weights, count, rng.uniform(), |i| counts[i] += 1);
            assert_eq!(counts.iter().sum::<usize>(), count);
            for i in 0..5 {
                let expected = weights[i] * count as f32;
                assert!((counts[i] as f32 - expected).abs() < 1.0 + 1e-3);
                totals[i] += counts[i];
            }
        }
        for i in 0..5 {
            let mean = totals[i] as f32 / trials as f32;
            assert!(
                (mean - weights[i] * count as f32).abs() < 0.05,
                "{i}: {mean}"
            );
        }
        assert_eq!(totals[1], 0);
    }

    #[test]
    fn equal_weights_resample_to_themselves() {
        let weights = vec![1.0 / 1000.0; 1000];
        let mut picked = Vec::new();
        low_variance_resample(&weights, 1000, 0.5, |i| picked.push(i));
        assert_eq!(picked, (0..1000).collect::<Vec<_>>());
    }

    #[test]
    fn weights_normalise_and_survive_degenerate_input() {
        let sum = |w: &[f32]| w.iter().sum::<f32>();
        let mut w = vec![3.0, 1.0, 0.0];
        normalize(&mut w);
        assert_eq!(w, [0.75, 0.25, 0.0]);
        for bad in [0.0, f32::NAN, f32::INFINITY, -1.0] {
            let mut w = vec![bad; 4];
            normalize(&mut w);
            assert_eq!(w, [0.25; 4]);
        }
        // Likelihoods far below the smallest f32 still rank correctly.
        let mut w = vec![0.5, 0.5];
        reweigh(&mut w, &[-5000.0, -5001.0]);
        assert!((sum(&w) - 1.0).abs() < 1e-6 && w[0] > w[1]);
        // Truly zero likelihood everywhere falls back to uniform.
        let mut w = vec![0.9, 0.1];
        reweigh(&mut w, &[f32::NEG_INFINITY; 2]);
        assert_eq!(w, [0.5; 2]);
        normalize(&mut []);
    }

    #[test]
    fn effective_sample_size_extremes() {
        assert!((effective_sample_size(&[0.25; 4]) - 4.0).abs() < 1e-5);
        assert!((effective_sample_size(&[1.0, 0.0, 0.0]) - 1.0).abs() < 1e-5);
        assert_eq!(effective_sample_size(&[0.0; 3]), 0.0);
    }

    #[test]
    fn hopeless_scans_do_not_break_the_filter() {
        let map = Map::floor_plan();
        let mut rng = Rng::new(2);
        let config = FilterConfig {
            particles: 200,
            ..FilterConfig::default()
        };
        let mut filter = Filter::new(&map, config, &mut rng);
        for ranges in [vec![0.0; 4], vec![1e9; 4], vec![f32::NAN; 4], vec![]] {
            let scan = Scan {
                bearings: vec![0.0, 1.0, 2.0, 3.0],
                ranges,
                max_range: f32::INFINITY,
            };
            for _ in 0..20 {
                filter.correct(&map, &scan, &mut rng);
                let sum: f32 = filter.weights().iter().sum();
                assert!((sum - 1.0).abs() < 1e-3);
                assert_eq!(filter.particles().len(), 200);
            }
        }
    }

    #[test]
    fn motion_noise_is_unbiased_with_the_stated_spread() {
        let noise = MotionNoise::level(1.0);
        let mut rng = Rng::new(4);
        let step = Pose::new(1.0, 0.0, 0.5);
        let n = 20_000;
        let (mut mx, mut mt, mut vx) = (0.0f64, 0.0f64, 0.0f64);
        for _ in 0..n {
            let s = noise.sample(step, &mut rng);
            mx += f64::from(s.x) / f64::from(n);
            mt += f64::from(s.theta) / f64::from(n);
            vx += f64::from((s.x - 1.0).powi(2)) / f64::from(n);
        }
        assert!((mx - 1.0).abs() < 2e-3 && (mt - 0.5).abs() < 2e-3);
        assert!((vx - f64::from(noise.trans_per_m)).abs() < 1e-4);
        let still = noise.sample(Pose::default(), &mut rng);
        assert_eq!(still, Pose::default());
    }
}
