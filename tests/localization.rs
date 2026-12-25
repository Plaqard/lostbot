//! End-to-end checks of the simulated robot and its filter.

use lostbot::autopilot::{ROBOT_RADIUS, SAFE_CLEARANCE};
use lostbot::map::CELL;
use lostbot::sim::{Sim, SimConfig};

const SEEDS: u64 = 20;
/// 15 simulated seconds.
const STEPS: u32 = 90;

fn sim(seed: u64) -> Sim {
    Sim::new(SimConfig {
        seed,
        ..SimConfig::default()
    })
}

fn located(sim: &Sim) -> bool {
    sim.position_error() < 0.3 && sim.heading_error() < 0.35
}

/// Exact distance from the robot's centre to the nearest wall cell.
fn wall_distance(sim: &Sim) -> f32 {
    let (map, p) = (sim.map(), sim.robot());
    let mut best = f32::INFINITY;
    for cy in 0..map.rows() {
        for cx in 0..map.cols() {
            if map.solid_cell(cx as i32, cy as i32) {
                let (x0, y0) = (cx as f32 * CELL, cy as f32 * CELL);
                let dx = (x0 - p.x).max(p.x - x0 - CELL).max(0.0);
                let dy = (y0 - p.y).max(p.y - y0 - CELL).max(0.0);
                best = best.min(dx.hypot(dy));
            }
        }
    }
    best
}

#[test]
fn finds_itself_and_recovers_from_kidnapping() {
    let (mut found, mut recovered) = (0, 0);
    for seed in 0..SEEDS {
        let mut s = sim(seed);
        assert!(
            !s.filter().estimate().converged(),
            "seed {seed} starts lost"
        );
        for _ in 0..STEPS {
            s.step();
        }
        found += u64::from(located(&s));

        let before = s.robot();
        s.kidnap();
        assert!(before.distance(s.robot()) >= 3.0);
        assert!(!located(&s), "the filter must not be told");
        for _ in 0..STEPS {
            s.step();
        }
        recovered += u64::from(located(&s));
    }
    println!("found {found}/{SEEDS}, recovered {recovered}/{SEEDS}");
    assert!(found * 10 >= SEEDS * 9, "found only {found}/{SEEDS}");
    assert!(
        recovered * 10 >= SEEDS * 9,
        "recovered only {recovered}/{SEEDS}"
    );
}

/// Guards against the filter secretly depending on the true pose: with range
/// readings that are pure noise it must not be able to find the robot.
#[test]
fn useless_scans_do_not_localize() {
    let mut found = 0;
    for seed in 0..SEEDS {
        let mut s = Sim::new(SimConfig {
            seed,
            outliers: 1.0,
            ..SimConfig::default()
        });
        for _ in 0..STEPS {
            s.step();
        }
        found += u64::from(located(&s));
    }
    assert!(found <= 3, "located {found}/{SEEDS} without information");
}

#[test]
fn same_seed_gives_the_same_run() {
    let (mut a, mut b, mut c) = (sim(42), sim(42), sim(43));
    for i in 0..200 {
        if i == 100 {
            a.kidnap();
            b.kidnap();
        }
        a.step();
        b.step();
        c.step();
    }
    assert_eq!(a.robot(), b.robot());
    assert_eq!(a.filter().particles(), b.filter().particles());
    assert_ne!(a.robot(), c.robot());
}

#[test]
fn robot_keeps_moving_and_never_touches_a_wall() {
    for seed in 0..4 {
        let mut s = Sim::new(SimConfig {
            seed,
            filter: lostbot::filter::FilterConfig {
                particles: 1,
                ..Default::default()
            },
            ..SimConfig::default()
        });
        let mut travelled = 0.0;
        let mut idle = 0;
        for frame in 1..=20_000 {
            if frame % 2_500 == 0 {
                s.kidnap();
            }
            let before = s.robot();
            s.tick();
            let moved = before.distance(s.robot());
            travelled += moved;
            idle = if moved < 1e-4 { idle + 1 } else { 0 };
            assert!(idle < 240, "seed {seed} stuck at {:?}", s.robot());
            let gap = wall_distance(&s);
            assert!(gap > ROBOT_RADIUS, "seed {seed} frame {frame}: {gap} m");
        }
        assert!(travelled > 150.0, "seed {seed} drove only {travelled} m");
    }
}

#[test]
fn kidnapping_needs_free_floor() {
    let mut s = sim(1);
    let before = s.robot();
    for (x, y) in [(0.1, 0.1), (-5.0, 2.0), (99.0, 99.0), (f32::NAN, 1.0)] {
        assert!(!s.kidnap_to(x, y));
    }
    assert_eq!(s.robot(), before);
    // Right beside a wall it is nudged to where the body fits.
    assert!(s.kidnap_to(0.25, 3.8));
    assert!(s.map().clearance(s.robot().x, s.robot().y) >= SAFE_CLEARANCE);
}
