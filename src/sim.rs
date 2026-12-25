//! The simulated world: a true robot, its noisy sensors and the filter.

use crate::autopilot::{Autopilot, SAFE_CLEARANCE};
use crate::filter::{Filter, FilterConfig, MotionNoise, Scan};
use crate::geom::{wrap_angle, Pose};
use crate::map::Map;
use crate::rng::Rng;
use std::f32::consts::{PI, TAU};

/// Simulation frames per second.
pub const FRAME_RATE: u32 = 60;
/// The filter runs once every this many frames (6 Hz).
pub const FRAMES_PER_UPDATE: u32 = 10;

#[derive(Clone, Debug)]
pub struct SimConfig {
    pub seed: u64,
    pub filter: FilterConfig,
    pub beams: usize,
    /// Standard deviation of the range readings, in metres.
    pub scan_sigma: f32,
    /// Probability that a reading is garbage (uniform up to maximum range).
    pub outliers: f32,
    /// Odometry noise multiplier; 1 is the default level.
    pub odometry_noise: f32,
    pub max_range: f32,
}

impl Default for SimConfig {
    fn default() -> Self {
        SimConfig {
            seed: 1,
            filter: FilterConfig::default(),
            beams: 24,
            scan_sigma: 0.05,
            outliers: 0.03,
            odometry_noise: 1.0,
            max_range: 6.0,
        }
    }
}

pub struct Sim {
    config: SimConfig,
    map: Map,
    rng: Rng,
    robot: Pose,
    autopilot: Autopilot,
    filter: Filter,
    /// Noisy odometry since the filter last ran.
    odometry: Pose,
    scan: Scan,
    frame: u32,
}

impl Sim {
    pub fn new(config: SimConfig) -> Sim {
        let map = Map::floor_plan();
        let mut rng = Rng::new(config.seed);
        let robot = free_pose(&map, &mut rng);
        let filter = Filter::new(&map, config.filter.clone(), &mut rng);
        let autopilot = Autopilot::new(&map);
        let bearings = (0..config.beams)
            .map(|i| i as f32 / config.beams as f32 * TAU)
            .collect();
        let scan = Scan {
            bearings,
            ranges: Vec::new(),
            max_range: config.max_range,
        };
        let mut sim = Sim {
            config,
            map,
            rng,
            robot,
            autopilot,
            filter,
            odometry: Pose::default(),
            scan,
            frame: 0,
        };
        sim.sense();
        sim
    }

    pub fn map(&self) -> &Map {
        &self.map
    }

    pub fn robot(&self) -> Pose {
        self.robot
    }

    pub fn filter(&self) -> &Filter {
        &self.filter
    }

    pub fn scan(&self) -> &Scan {
        &self.scan
    }

    /// Odometry the filter has not seen yet. Used to draw particles and the
    /// estimate smoothly between filter updates.
    pub fn pending_odometry(&self) -> Pose {
        self.odometry
    }

    /// The estimate, carried forward by the odometry since the last update.
    pub fn estimated_pose(&self) -> Pose {
        self.filter.estimate().pose.compose(self.odometry)
    }

    pub fn position_error(&self) -> f32 {
        self.estimated_pose().distance(self.robot)
    }

    pub fn heading_error(&self) -> f32 {
        self.estimated_pose().heading_error(self.robot)
    }

    /// Advance one 60 Hz frame. Returns true if the filter ran.
    pub fn tick(&mut self) -> bool {
        let dt = 1.0 / FRAME_RATE as f32;
        let step = self
            .autopilot
            .drive(&self.map, self.robot, dt, &mut self.rng);
        self.robot = self.robot.compose(step);
        let measured = MotionNoise::level(self.config.odometry_noise).sample(step, &mut self.rng);
        self.odometry = self.odometry.compose(measured);

        self.frame = self.frame.wrapping_add(1);
        if !self.frame.is_multiple_of(FRAMES_PER_UPDATE) {
            return false;
        }
        // The filter assumes rather more noise than there is: a cloud that is
        // too tight cannot correct itself.
        let assumed = MotionNoise::level(2.0 * self.config.odometry_noise.max(0.5));
        self.filter.predict(self.odometry, &assumed, &mut self.rng);
        self.odometry = Pose::default();
        self.sense();
        self.filter.correct(&self.map, &self.scan, &mut self.rng);
        true
    }

    /// Run frames until the filter has updated once.
    pub fn step(&mut self) {
        while !self.tick() {}
    }

    /// Teleport the robot without telling the filter. Returns false, and does
    /// nothing, if there is no room for the robot within 0.4 m of the point.
    pub fn kidnap_to(&mut self, x: f32, y: f32) -> bool {
        if !(x.is_finite() && y.is_finite()) || self.map.solid_at(x, y) {
            return false;
        }
        // Rings of growing radius, starting with the point itself.
        for ring in 0..=8 {
            for k in 0..16 {
                let (s, c) = (k as f32 / 16.0 * TAU).sin_cos();
                let r = ring as f32 * 0.05;
                let (nx, ny) = (x + c * r, y + s * r);
                if self.map.clearance(nx, ny) >= SAFE_CLEARANCE {
                    let theta = self.rng.range(-PI, PI);
                    self.place(Pose::new(nx, ny, theta));
                    return true;
                }
            }
        }
        false
    }

    /// Teleport the robot to a random spot at least 3 m away.
    pub fn kidnap(&mut self) {
        let mut pose = free_pose(&self.map, &mut self.rng);
        for _ in 0..50 {
            if pose.distance(self.robot) >= 3.0 {
                break;
            }
            pose = free_pose(&self.map, &mut self.rng);
        }
        self.place(pose);
    }

    /// Throw away the filter's belief and start from a uniform one.
    pub fn restart_lost(&mut self) {
        self.filter.scatter(&self.map, &mut self.rng);
    }

    fn place(&mut self, pose: Pose) {
        self.robot = pose;
        self.robot.theta = wrap_angle(pose.theta);
        self.autopilot.forget();
    }

    fn sense(&mut self) {
        let Sim {
            scan,
            map,
            robot,
            rng,
            config,
            ..
        } = self;
        scan.ranges.clear();
        for b in &scan.bearings {
            let truth = map.raycast(robot.x, robot.y, robot.theta + b, config.max_range);
            let reading = if rng.uniform() < config.outliers {
                rng.range(0.0, config.max_range)
            } else if truth < config.max_range {
                truth + config.scan_sigma * rng.gaussian()
            } else {
                truth
            };
            scan.ranges.push(reading.clamp(0.0, config.max_range));
        }
    }
}

/// A random pose with room for the robot's body.
fn free_pose(map: &Map, rng: &mut Rng) -> Pose {
    loop {
        let p = map.random_pose(rng);
        if map.clearance(p.x, p.y) >= SAFE_CLEARANCE {
            return p;
        }
    }
}
