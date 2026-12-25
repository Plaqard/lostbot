//! Drives the robot between random goals without touching the walls.
//!
//! The autopilot uses the true pose. It exists to give the filter motion and
//! changing views; localization is the only thing being tested here.

use crate::geom::{wrap_angle, Pose};
use crate::map::{Map, CELL};
use crate::rng::Rng;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// Robot body radius in metres.
pub const ROBOT_RADIUS: f32 = 0.16;
/// The robot never moves to where a wall would be closer than this. The
/// margin over the body radius covers the distance field's rounding.
pub const SAFE_CLEARANCE: f32 = 0.21;
/// Paths stay at least this far from walls.
const PLAN_CLEARANCE: f32 = 0.29;
const MAX_SPEED: f32 = 1.0;
const MAX_TURN: f32 = 2.4;
const MAX_ACCEL: f32 = 2.5;

const UNREACHED: u32 = u32::MAX;

pub struct Autopilot {
    /// Travel cost to the goal from every map cell.
    cost: Vec<u32>,
    goal: usize,
    speed: f32,
    blocked: u32,
}

impl Autopilot {
    pub fn new(map: &Map) -> Self {
        Autopilot {
            cost: vec![UNREACHED; map.cols() * map.rows()],
            goal: 0,
            speed: 0.0,
            blocked: 0,
        }
    }

    /// Drop the current goal, for example after the robot was moved by hand.
    pub fn forget(&mut self) {
        self.cost.fill(UNREACHED);
        self.speed = 0.0;
        self.blocked = 0;
    }

    /// One control step. Returns the motion made, in the robot's own frame.
    pub fn drive(&mut self, map: &Map, pose: Pose, dt: f32, rng: &mut Rng) -> Pose {
        let here = cell_of(map, pose.x, pose.y);
        let start = self.nearest_reached(map, pose, here);
        let arrived = centre(map, self.goal).distance(pose) < 0.35;
        if arrived || self.blocked > 60 || start.is_none() {
            self.choose_goal(map, pose, rng);
        }
        let Some(start) = self.nearest_reached(map, pose, here) else {
            return Pose::default();
        };

        let target = self.look_ahead(map, pose, start);
        let bearing = (target.y - pose.y).atan2(target.x - pose.x);
        let error = wrap_angle(bearing - pose.theta);
        let turn = (4.0 * error).clamp(-MAX_TURN, MAX_TURN);
        let wanted = if error.abs() < 1.0 {
            MAX_SPEED * error.cos().powi(3)
        } else {
            0.0
        };
        self.speed += (wanted - self.speed).clamp(-3.0 * MAX_ACCEL * dt, MAX_ACCEL * dt);

        let step = Pose::new(self.speed * dt, 0.0, turn * dt);
        let next = pose.compose(step);
        let clearance = map.clearance(next.x, next.y);
        if clearance >= SAFE_CLEARANCE || clearance > map.clearance(pose.x, pose.y) {
            self.blocked = 0;
            step
        } else {
            self.blocked += 1;
            self.speed = 0.0;
            Pose::new(0.0, 0.0, turn * dt)
        }
    }

    /// The robot's own cell if the plan covers it, else the closest that is.
    fn nearest_reached(&self, map: &Map, pose: Pose, here: usize) -> Option<usize> {
        if self.cost[here] != UNREACHED {
            return Some(here);
        }
        (0..self.cost.len())
            .filter(|&i| self.cost[i] != UNREACHED)
            .map(|i| (centre(map, i).distance(pose), i))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .filter(|&(d, _)| d < 1.0)
            .map(|(_, i)| i)
    }

    /// Walk down the cost field and return the furthest point that can be
    /// reached in a straight, clear line.
    fn look_ahead(&self, map: &Map, pose: Pose, start: usize) -> Pose {
        let mut target = centre(map, start);
        let mut cell = start;
        for _ in 0..7 {
            let Some((next, _)) = neighbours(map, cell).min_by_key(|&(n, _)| self.cost[n]) else {
                break;
            };
            if self.cost[next] >= self.cost[cell] {
                break;
            }
            cell = next;
            let c = centre(map, cell);
            if !clear_line(map, pose, c) {
                break;
            }
            target = c;
        }
        target
    }

    fn choose_goal(&mut self, map: &Map, pose: Pose, rng: &mut Rng) {
        self.blocked = 0;
        // Prefer a goal a few metres away; settle for less if unlucky.
        for attempt in 0..60 {
            let p = map.random_pose(rng);
            let cell = cell_of(map, p.x, p.y);
            let far_enough = p.distance(pose) > if attempt < 40 { 3.0 } else { 0.6 };
            if far_enough && plannable(map, cell) {
                self.goal = cell;
                self.plan(map);
                let here = cell_of(map, pose.x, pose.y);
                if self.nearest_reached(map, pose, here).is_some() {
                    return;
                }
            }
        }
        self.cost.fill(UNREACHED);
    }

    /// Dijkstra outwards from the goal. Cells near walls cost more, so paths
    /// keep to the middle of doors and corridors.
    fn plan(&mut self, map: &Map) {
        self.cost.fill(UNREACHED);
        self.cost[self.goal] = 0;
        let mut queue = BinaryHeap::from([Reverse((0u32, self.goal))]);
        while let Some(Reverse((cost, cell))) = queue.pop() {
            if cost > self.cost[cell] {
                continue;
            }
            for (next, length) in neighbours(map, cell) {
                if !plannable(map, next) {
                    continue;
                }
                let c = centre(map, next);
                let crowding = (0.7 - map.clearance(c.x, c.y)).max(0.0) * 4.0;
                let total = cost + (length * (1.0 + crowding)) as u32;
                if total < self.cost[next] {
                    self.cost[next] = total;
                    queue.push(Reverse((total, next)));
                }
            }
        }
    }
}

fn cell_of(map: &Map, x: f32, y: f32) -> usize {
    let cx = ((x / CELL).max(0.0) as usize).min(map.cols() - 1);
    let cy = ((y / CELL).max(0.0) as usize).min(map.rows() - 1);
    cy * map.cols() + cx
}

fn centre(map: &Map, cell: usize) -> Pose {
    let (x, y) = (cell % map.cols(), cell / map.cols());
    Pose::new((x as f32 + 0.5) * CELL, (y as f32 + 0.5) * CELL, 0.0)
}

fn plannable(map: &Map, cell: usize) -> bool {
    let c = centre(map, cell);
    map.clearance(c.x, c.y) >= PLAN_CLEARANCE
}

fn neighbours(map: &Map, cell: usize) -> impl Iterator<Item = (usize, f32)> {
    let (cols, rows) = (map.cols() as i32, map.rows() as i32);
    let (x, y) = (cell as i32 % cols, cell as i32 / cols);
    (0..9).filter(|&k| k != 4).filter_map(move |k| {
        let (dx, dy) = (k % 3 - 1, k / 3 - 1);
        let (nx, ny) = (x + dx, y + dy);
        let inside = nx >= 0 && ny >= 0 && nx < cols && ny < rows;
        let length = if dx != 0 && dy != 0 { 141.0 } else { 100.0 };
        inside.then_some(((ny * cols + nx) as usize, length))
    })
}

fn clear_line(map: &Map, a: Pose, b: Pose) -> bool {
    let steps = (a.distance(b) / 0.05).ceil().max(1.0);
    (1..=steps as i32).all(|i| {
        let t = i as f32 / steps;
        map.clearance(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t) >= SAFE_CLEARANCE + 0.03
    })
}
