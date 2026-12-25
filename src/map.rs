//! The floor plan: occupancy, exact raycasts and a distance field.

use crate::geom::Pose;
use crate::rng::Rng;

/// Side of one map character, in metres.
pub const CELL: f32 = 0.2;
/// The distance field is stored on a grid this many times finer.
const SUB: usize = 4;
const FINE: f32 = CELL / SUB as f32;

const FLOOR_PLAN: &str = include_str!("floorplan.txt");

pub struct Map {
    cols: usize,
    rows: usize,
    solid: Vec<bool>,
    fine_cols: usize,
    fine_rows: usize,
    /// Distance from each fine cell centre to the nearest wall surface.
    dist: Vec<f32>,
    free_cells: Vec<usize>,
}

impl Map {
    /// The built-in 12 m by 8 m floor plan.
    pub fn floor_plan() -> Map {
        Map::parse(FLOOR_PLAN).expect("the built-in floor plan is valid")
    }

    /// Parse a map drawn with `#` for walls and `.` for floor. The border
    /// must be solid so that every ray hits something.
    pub fn parse(text: &str) -> Result<Map, String> {
        let lines: Vec<&[u8]> = text.lines().map(str::as_bytes).collect();
        let rows = lines.len();
        let cols = lines.first().map_or(0, |l| l.len());
        if rows < 3 || cols < 3 {
            return Err("map must be at least 3x3".into());
        }
        let mut solid = Vec::with_capacity(rows * cols);
        for (y, line) in lines.iter().enumerate() {
            if line.len() != cols {
                return Err(format!("map row {} has a different width", y + 1));
            }
            for (x, &c) in line.iter().enumerate() {
                let wall = match c {
                    b'#' => true,
                    b'.' => false,
                    _ => return Err(format!("unexpected map character at {x},{y}")),
                };
                let border = x == 0 || y == 0 || x + 1 == cols || y + 1 == rows;
                if border && !wall {
                    return Err(format!("map border is open at {x},{y}"));
                }
                solid.push(wall);
            }
        }
        let free_cells: Vec<usize> = (0..solid.len()).filter(|&i| !solid[i]).collect();
        if free_cells.is_empty() {
            return Err("map has no floor".into());
        }
        let dist = distance_field(&solid, cols, rows);
        Ok(Map {
            cols,
            rows,
            solid,
            fine_cols: cols * SUB,
            fine_rows: rows * SUB,
            dist,
            free_cells,
        })
    }

    pub fn cols(&self) -> usize {
        self.cols
    }

    pub fn rows(&self) -> usize {
        self.rows
    }

    /// Wall test by cell; everything outside the map counts as wall.
    pub fn solid_cell(&self, x: i32, y: i32) -> bool {
        x < 0
            || y < 0
            || x as usize >= self.cols
            || y as usize >= self.rows
            || self.solid[y as usize * self.cols + x as usize]
    }

    pub fn solid_at(&self, x: f32, y: f32) -> bool {
        self.solid_cell((x / CELL).floor() as i32, (y / CELL).floor() as i32)
    }

    /// Index into the fine grid used by [`Map::field`], or `None` outside.
    #[inline]
    pub fn fine_index(&self, x: f32, y: f32) -> Option<usize> {
        let (fx, fy) = (x * (1.0 / FINE), y * (1.0 / FINE));
        // Written so that NaN also falls through to `None`.
        if fx >= 0.0 && fy >= 0.0 && fx < self.fine_cols as f32 && fy < self.fine_rows as f32 {
            Some(fy as usize * self.fine_cols + fx as usize)
        } else {
            None
        }
    }

    pub fn field(&self) -> &[f32] {
        &self.dist
    }

    /// Distance to the nearest wall, zero inside walls and off the map.
    /// Accurate to roughly half a fine cell (2.5 cm).
    pub fn clearance(&self, x: f32, y: f32) -> f32 {
        if self.solid_at(x, y) {
            return 0.0;
        }
        // Bilinear, so that it changes smoothly as the robot moves.
        let (fx, fy) = ((x / FINE - 0.5).max(0.0), (y / FINE - 0.5).max(0.0));
        let (ix, iy) = (fx as usize, fy as usize);
        let (tx, ty) = (fx - ix as f32, fy - iy as f32);
        let at = |x: usize, y: usize| {
            let (x, y) = (x.min(self.fine_cols - 1), y.min(self.fine_rows - 1));
            self.dist[y * self.fine_cols + x]
        };
        let top = at(ix, iy) * (1.0 - tx) + at(ix + 1, iy) * tx;
        let bottom = at(ix, iy + 1) * (1.0 - tx) + at(ix + 1, iy + 1) * tx;
        top * (1.0 - ty) + bottom * ty
    }

    /// Exact distance along a ray to the first wall, capped at `max`.
    /// Steps from cell edge to cell edge (Amanatides and Woo).
    pub fn raycast(&self, x: f32, y: f32, angle: f32, max: f32) -> f32 {
        if self.solid_at(x, y) {
            return 0.0;
        }
        let (dy, dx) = angle.sin_cos();
        let (mut cx, mut cy) = ((x / CELL).floor() as i32, (y / CELL).floor() as i32);
        let axis = |pos: f32, dir: f32, cell: i32| -> (i32, f32, f32) {
            if dir > 0.0 {
                (1, ((cell + 1) as f32 * CELL - pos) / dir, CELL / dir)
            } else if dir < 0.0 {
                (-1, (cell as f32 * CELL - pos) / dir, -CELL / dir)
            } else {
                (0, f32::INFINITY, f32::INFINITY)
            }
        };
        let (step_x, mut next_x, delta_x) = axis(x, dx, cx);
        let (step_y, mut next_y, delta_y) = axis(y, dy, cy);
        loop {
            let t = if next_x < next_y {
                cx += step_x;
                next_x += delta_x;
                next_x - delta_x
            } else {
                cy += step_y;
                next_y += delta_y;
                next_y - delta_y
            };
            if t >= max {
                return max;
            }
            if self.solid_cell(cx, cy) {
                return t.max(0.0);
            }
        }
    }

    /// A uniformly random pose on the floor (not necessarily one the robot's
    /// body would fit in; the filter does not need that).
    pub fn random_pose(&self, rng: &mut Rng) -> Pose {
        let i = self.free_cells[rng.index(self.free_cells.len())];
        let x = ((i % self.cols) as f32 + rng.uniform()) * CELL;
        let y = ((i / self.cols) as f32 + rng.uniform()) * CELL;
        let theta = rng.range(-std::f32::consts::PI, std::f32::consts::PI);
        Pose::new(x, y, theta)
    }
}

/// Euclidean distance to the nearest wall surface, for every fine cell.
///
/// Only wall cells that touch floor act as sources, so distances also grow
/// towards the middle of thick walls. That way a scan point that lands deep
/// inside furniture scores as badly as one hanging in open space.
fn distance_field(solid: &[bool], cols: usize, rows: usize) -> Vec<f32> {
    let (w, h) = (cols * SUB, rows * SUB);
    let is_solid = |x: i32, y: i32| {
        x < 0
            || y < 0
            || x >= w as i32
            || y >= h as i32
            || solid[y as usize / SUB * cols + x as usize / SUB]
    };
    let mut sq = vec![f32::INFINITY; w * h];
    for y in 0..h as i32 {
        for x in 0..w as i32 {
            let edge =
                is_solid(x, y) && (-1..=1).any(|dy| (-1..=1).any(|dx| !is_solid(x + dx, y + dy)));
            if edge {
                sq[y as usize * w + x as usize] = 0.0;
            }
        }
    }
    let mut line = vec![0.0; w.max(h)];
    let mut out = vec![0.0; w.max(h)];
    for x in 0..w {
        for y in 0..h {
            line[y] = sq[y * w + x];
        }
        squared_distance_1d(&line[..h], &mut out[..h]);
        for y in 0..h {
            sq[y * w + x] = out[y];
        }
    }
    for row in sq.chunks_exact_mut(w) {
        line[..w].copy_from_slice(row);
        squared_distance_1d(&line[..w], row);
    }
    // Cell centres are half a cell from the surface they represent.
    sq.iter()
        .map(|d| ((d.sqrt() - 0.5) * FINE).max(0.0))
        .collect()
}

/// Lower envelope of parabolas (Felzenszwalb and Huttenlocher, 2012).
fn squared_distance_1d(f: &[f32], out: &mut [f32]) {
    let mut hull: Vec<(usize, f32)> = Vec::with_capacity(f.len());
    for (q, &fq) in f.iter().enumerate() {
        if !fq.is_finite() {
            continue;
        }
        let mut start = f32::NEG_INFINITY;
        while let Some(&(v, from)) = hull.last() {
            let (qf, vf) = (q as f32, v as f32);
            let s = ((fq + qf * qf) - (f[v] + vf * vf)) / (2.0 * (qf - vf));
            if s > from {
                start = s;
                break;
            }
            hull.pop();
        }
        hull.push((q, start));
    }
    if hull.is_empty() {
        out.fill(f32::INFINITY);
        return;
    }
    let mut k = 0;
    for (q, o) in out.iter_mut().enumerate() {
        while k + 1 < hull.len() && hull[k + 1].1 < q as f32 {
            k += 1;
        }
        let v = hull[k].0;
        let d = q as f32 - v as f32;
        *o = d * d + f[v];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI};

    /// A 10 x 6 cell box: the interior spans 0.2..1.8 by 0.2..1.0 metres.
    fn boxed() -> Map {
        let mut text = String::from("##########\n");
        for _ in 0..4 {
            text.push_str("#........#\n");
        }
        text.push_str("##########\n");
        Map::parse(&text).unwrap()
    }

    #[test]
    fn raycast_matches_known_box() {
        let m = boxed();
        let near = |a: f32, b: f32| assert!((a - b).abs() < 1e-4, "{a} vs {b}");
        near(m.raycast(0.5, 0.5, 0.0, 10.0), 1.3);
        near(m.raycast(0.5, 0.5, PI, 10.0), 0.3);
        near(m.raycast(0.5, 0.5, FRAC_PI_2, 10.0), 0.5);
        near(m.raycast(0.5, 0.5, -FRAC_PI_2, 10.0), 0.3);
        near(
            m.raycast(0.5, 0.5, FRAC_PI_4, 10.0),
            0.5 * std::f32::consts::SQRT_2,
        );
        near(m.raycast(0.5, 0.5, 0.0, 1.0), 1.0);
        near(m.raycast(0.1, 0.1, 0.0, 1.0), 0.0);
    }

    #[test]
    fn raycast_agrees_with_fine_marching() {
        let m = Map::floor_plan();
        let mut rng = Rng::new(5);
        for _ in 0..500 {
            let p = m.random_pose(&mut rng);
            let r = m.raycast(p.x, p.y, p.theta, 20.0);
            let (s, c) = p.theta.sin_cos();
            // Everything before the hit is floor, just past it is wall.
            let steps = (r / 0.01) as i32;
            for i in 0..steps {
                let t = i as f32 * 0.01;
                assert!(!m.solid_at(p.x + c * t, p.y + s * t) || r - t < 2e-3);
            }
            let hits = [
                (0.0, 0.0),
                (1e-3, 0.0),
                (-1e-3, 0.0),
                (0.0, 1e-3),
                (0.0, -1e-3),
            ];
            assert!(hits
                .iter()
                .any(|(ex, ey)| m.solid_at(p.x + c * r + ex, p.y + s * r + ey)));
        }
    }

    #[test]
    fn distance_field_matches_brute_force() {
        let m = Map::floor_plan();
        let mut rng = Rng::new(9);
        for _ in 0..300 {
            let p = m.random_pose(&mut rng);
            let mut best = f32::INFINITY;
            for cy in 0..m.rows() {
                for cx in 0..m.cols() {
                    if m.solid_cell(cx as i32, cy as i32) {
                        let (x0, y0) = (cx as f32 * CELL, cy as f32 * CELL);
                        let dx = (x0 - p.x).max(p.x - x0 - CELL).max(0.0);
                        let dy = (y0 - p.y).max(p.y - y0 - CELL).max(0.0);
                        best = best.min(dx.hypot(dy));
                    }
                }
            }
            let got = m.clearance(p.x, p.y);
            assert!((got - best).abs() < 0.06, "{got} vs {best}");
        }
    }

    #[test]
    fn bad_maps_are_errors() {
        for bad in [
            "",
            "###\n#.#",
            "###\n#.\n###",
            "###\n#x#\n###",
            "###\n..#\n###",
            "###\n###\n###",
        ] {
            assert!(Map::parse(bad).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn outside_is_solid() {
        let m = boxed();
        assert!(m.solid_at(-1.0, 0.5) && m.solid_at(0.5, 99.0));
        assert_eq!(m.clearance(-1.0, f32::NAN), 0.0);
    }
}
