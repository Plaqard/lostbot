//! A text view of the map, for the terminal.

use crate::geom::Pose;
use crate::map::CELL;
use crate::sim::Sim;
use std::f32::consts::TAU;

/// Draw the map with one character per map column and per two map rows.
///
/// `█▀▄` are walls, `·∘●` particles (few to many), an arrow is the true robot
/// and `◎` the estimate. The arrow wins if both fall on the same character.
pub fn text_map(sim: &Sim) -> String {
    let map = sim.map();
    let (cols, rows) = (map.cols(), map.rows().div_ceil(2));
    let at = |p: Pose| {
        let (x, y) = (p.x / CELL, p.y / (2.0 * CELL));
        let inside = x >= 0.0 && y >= 0.0 && x < cols as f32 && y < rows as f32;
        inside.then_some(y as usize * cols + x as usize)
    };

    let mut counts = vec![0usize; cols * rows];
    for &p in sim.filter().particles() {
        if let Some(i) = at(p) {
            counts[i] += 1;
        }
    }
    let average = sim.filter().particles().len() as f32 / counts.len() as f32;
    let mut cells: Vec<char> = (0..cols * rows)
        .map(|i| {
            let (x, y) = ((i % cols) as i32, (i / cols) as i32 * 2);
            match (map.solid_cell(x, y), map.solid_cell(x, y + 1)) {
                (true, true) => '█',
                (true, false) => '▀',
                (false, true) => '▄',
                _ if counts[i] == 0 => ' ',
                _ if (counts[i] as f32) < 4.0 * average => '·',
                _ if (counts[i] as f32) < 16.0 * average => '∘',
                _ => '●',
            }
        })
        .collect();
    if let Some(i) = at(sim.estimated_pose()) {
        cells[i] = '◎';
    }
    if let Some(i) = at(sim.robot()) {
        const ARROWS: [char; 8] = ['→', '↘', '↓', '↙', '←', '↖', '↑', '↗'];
        let turn = (sim.robot().theta / TAU * 8.0).round() as i32;
        cells[i] = ARROWS[turn.rem_euclid(8) as usize];
    }
    let mut text = String::new();
    for row in cells.chunks(cols) {
        text.extend(row);
        text.push('\n');
    }
    text
}
