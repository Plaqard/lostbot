//! Pixel-level drawing: a crisp RGBA layer, soft light at lower resolution,
//! and the blur that turns bright spots into bloom.

pub const WIDTH: usize = 960;
pub const HEIGHT: usize = 640;
/// Soft light is computed at half resolution, bloom at a quarter.
pub const HALF_W: usize = WIDTH / 2;
pub const HALF_H: usize = HEIGHT / 2;
pub const QUARTER_W: usize = WIDTH / 4;
pub const QUARTER_H: usize = HEIGHT / 4;

pub type Rgb = [u8; 3];

pub struct Canvas {
    pub pixels: Vec<u8>,
    /// The empty floor plan, copied under everything else.
    /// One packed colour per pixel; see [`pack`].
    pub backdrop: Vec<u64>,
    /// Half-resolution light to add, packed, in 1/16 of an 8-bit level.
    pub soft: Vec<u64>,
}

impl Canvas {
    pub fn new() -> Self {
        Canvas {
            pixels: vec![255; WIDTH * HEIGHT * 4],
            backdrop: vec![pack(0, 0, 0, 255); WIDTH * HEIGHT],
            soft: vec![0; HALF_W * HALF_H],
        }
    }

    /// `pixels = backdrop + soft`, with the soft layer scaled up bilinearly.
    /// The interpolation keeps 8 fractional bits, which an ordered dither
    /// turns into smooth gradients instead of visible bands.
    ///
    /// This touches every pixel of every frame, so it handles a whole pixel at
    /// a time as four 16-bit lanes in a `u64`. No lane can overflow: the
    /// largest is 16 * 4080 + 240.
    pub fn composite(&mut self) {
        const ONES: u64 = 0x0001_0001_0001_0001;
        const DITHER: [[u64; 4]; 4] = [
            [0, 128, 32, 160],
            [192, 64, 224, 96],
            [48, 176, 16, 144],
            [240, 112, 208, 80],
        ];
        let shade = |base: u64, light: u64, dither: u64| {
            let sum = base + (((light + dither * ONES) >> 8) & (0xff * ONES));
            // A lane above 255 has bit 8 set: turn that into 255.
            let over = sum & (0x100 * ONES);
            let lanes = (sum | (over - (over >> 8))) & (0xff * ONES);
            let pairs = (lanes | (lanes >> 8)) & 0x0000_ffff_0000_ffff;
            ((pairs | (pairs >> 16)) as u32).to_le_bytes()
        };
        let mut blended = [0u64; HALF_W];
        let rows = self.pixels.chunks_exact_mut(WIDTH * 4);
        for (y, (out, base)) in rows.zip(self.backdrop.chunks_exact(WIDTH)).enumerate() {
            let near = y / 2;
            let far = if y.is_multiple_of(2) {
                near.saturating_sub(1)
            } else {
                (near + 1).min(HALF_H - 1)
            };
            let a = &self.soft[near * HALF_W..][..HALF_W];
            let b = &self.soft[far * HALF_W..][..HALF_W];
            for ((m, a), b) in blended.iter_mut().zip(a).zip(b) {
                *m = 3 * a + b;
            }
            let dither = DITHER[y % 4];
            let mut left = blended[0];
            let pairs = out.chunks_exact_mut(8).zip(base.chunks_exact(2));
            for (x, (out, base)) in pairs.enumerate() {
                let here = 3 * blended[x];
                let right = blended[(x + 1).min(HALF_W - 1)];
                let k = x % 2 * 2;
                out[..4].copy_from_slice(&shade(base[0], here + left, dither[k]));
                out[4..].copy_from_slice(&shade(base[1], here + right, dither[k + 1]));
                left = blended[x];
            }
        }
    }

    pub fn blend(&mut self, x: i32, y: i32, colour: Rgb, alpha: f32) {
        if alpha > 0.0 {
            if let Some(i) = index(x, y) {
                for (p, c) in self.pixels[i * 4..i * 4 + 3].iter_mut().zip(colour) {
                    *p = lerp(*p, c, alpha);
                }
            }
        }
    }

    /// Add light to a pixel.
    pub fn add(&mut self, x: i32, y: i32, colour: Rgb, amount: f32) {
        if amount > 0.0 {
            if let Some(i) = index(x, y) {
                self.add_at(i, colour, amount);
            }
        }
    }

    /// Add light to a pixel by index. Bright pixels saturate.
    pub fn add_at(&mut self, i: usize, colour: Rgb, amount: f32) {
        for (p, c) in self.pixels[i * 4..i * 4 + 3].iter_mut().zip(colour) {
            *p = (f32::from(*p) + f32::from(c) * amount) as u8;
        }
    }

    pub fn disc(&mut self, x: f32, y: f32, radius: f32, colour: Rgb, alpha: f32) {
        self.shape(x, y, radius, |c, px, py, d| {
            c.blend(px, py, colour, alpha * coverage(radius - d));
        });
    }

    pub fn ring(&mut self, x: f32, y: f32, radius: f32, width: f32, colour: Rgb, alpha: f32) {
        let half = width * 0.5;
        self.shape(x, y, radius + half, |c, px, py, d| {
            c.blend(px, py, colour, alpha * coverage(half - (d - radius).abs()));
        });
    }

    /// A small additive dot with soft edges.
    pub fn spark(&mut self, x: f32, y: f32, radius: f32, colour: Rgb, amount: f32) {
        self.shape(x, y, radius, |c, px, py, d| {
            c.add(px, py, colour, amount * coverage(radius - d));
        });
    }

    /// Visit the pixels around a point with their distance from it.
    fn shape(
        &mut self,
        x: f32,
        y: f32,
        reach: f32,
        mut visit: impl FnMut(&mut Self, i32, i32, f32),
    ) {
        let reach = reach + 1.0;
        for py in (y - reach) as i32..=(y + reach) as i32 {
            for px in (x - reach) as i32..=(x + reach) as i32 {
                let (dx, dy) = (px as f32 + 0.5 - x, py as f32 + 0.5 - y);
                let d = (dx * dx + dy * dy).sqrt();
                if d < reach {
                    visit(self, px, py, d);
                }
            }
        }
    }

    /// Additive anti-aliased line whose brightness runs from `from` to `to`.
    pub fn line(&mut self, a: (f32, f32), b: (f32, f32), colour: Rgb, from: f32, to: f32) {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let steps = dx.abs().max(dy.abs()).ceil().max(1.0);
        let steep = dy.abs() > dx.abs();
        for i in 0..steps as i32 {
            let t = i as f32 / steps;
            let (x, y) = (a.0 + dx * t - 0.5, a.1 + dy * t - 0.5);
            let amount = from + (to - from) * t;
            let (along, across) = if steep { (y, x) } else { (x, y) };
            let (along, low) = (along.round() as i32, across.floor());
            for (k, share) in [(0, 1.0 - across + low), (1, across - low)] {
                let side = low as i32 + k;
                let (px, py) = if steep { (side, along) } else { (along, side) };
                self.add(px, py, colour, amount * share);
            }
        }
    }
}

/// Four 16-bit channels in one word, red in the lowest bits.
pub fn pack(r: u16, g: u16, b: u16, a: u16) -> u64 {
    u64::from(r) | u64::from(g) << 16 | u64::from(b) << 32 | u64::from(a) << 48
}

fn coverage(inside: f32) -> f32 {
    (inside + 0.5).clamp(0.0, 1.0)
}

fn index(x: i32, y: i32) -> Option<usize> {
    let inside = x >= 0 && y >= 0 && (x as usize) < WIDTH && (y as usize) < HEIGHT;
    inside.then(|| y as usize * WIDTH + x as usize)
}

pub fn lerp(a: u8, b: u8, t: f32) -> u8 {
    (f32::from(a) + (f32::from(b) - f32::from(a)) * t.clamp(0.0, 1.0) + 0.5) as u8
}

pub fn mix(a: Rgb, b: Rgb, t: f32) -> Rgb {
    std::array::from_fn(|i| lerp(a[i], b[i], t))
}

/// A single-channel image of light, in arbitrary linear units.
pub struct Plane {
    pub w: usize,
    pub h: usize,
    pub data: Vec<f32>,
}

impl Plane {
    pub fn new(w: usize, h: usize) -> Self {
        Plane {
            w,
            h,
            data: vec![0.0; w * h],
        }
    }

    /// Add light at a point, shared between the four nearest pixels.
    #[inline]
    pub fn splat(&mut self, x: f32, y: f32, amount: f32) {
        let (x, y) = (x - 0.5, y - 0.5);
        if x >= 0.0 && y >= 0.0 && x < (self.w - 1) as f32 && y < (self.h - 1) as f32 {
            let (ix, iy) = (x as usize, y as usize);
            let (fx, fy) = (x - ix as f32, y - iy as f32);
            let i = iy * self.w + ix;
            self.data[i] += amount * (1.0 - fx) * (1.0 - fy);
            self.data[i + 1] += amount * fx * (1.0 - fy);
            self.data[i + self.w] += amount * (1.0 - fx) * fy;
            self.data[i + self.w + 1] += amount * fx * fy;
        }
    }

    /// Box blur of the given radius in both directions. Running sums make the
    /// cost independent of the radius. Light spills off the edges.
    pub fn blur(&mut self, radius: usize, scratch: &mut Vec<f32>) {
        let (w, h, r) = (self.w, self.h, radius);
        let scale = 1.0 / (2 * r + 1) as f32;
        scratch.clear();
        scratch.resize(w * h, 0.0);
        let rows = self.data.chunks_exact(w);
        for (src, dst) in rows.zip(scratch.chunks_exact_mut(w)) {
            let mut sum: f32 = src[..r].iter().sum();
            for x in 0..w {
                if x + r < w {
                    sum += src[x + r];
                }
                if x > r {
                    sum -= src[x - r - 1];
                }
                dst[x] = sum.max(0.0) * scale;
            }
        }
        let mut sums = vec![0.0f32; w];
        let add = |sums: &mut [f32], y: usize, sign: f32| {
            for (s, v) in sums.iter_mut().zip(&scratch[y * w..][..w]) {
                *s += sign * v;
            }
        };
        for y in 0..r {
            add(&mut sums, y, 1.0);
        }
        for y in 0..h {
            if y + r < h {
                add(&mut sums, y + r, 1.0);
            }
            if y > r {
                add(&mut sums, y - r - 1, -1.0);
            }
            for (d, s) in self.data[y * w..][..w].iter_mut().zip(&sums) {
                *d = s.max(0.0) * scale;
            }
        }
    }

    /// Write row `y` of this plane, scaled up two times, into `out`.
    pub fn upsample_row(&self, y: usize, out: &mut [f32]) {
        let near = y / 2;
        let far = if y.is_multiple_of(2) {
            near.saturating_sub(1)
        } else {
            (near + 1).min(self.h - 1)
        };
        let a = &self.data[near * self.w..][..self.w];
        let b = &self.data[far * self.w..][..self.w];
        let at = |x: usize| 0.75 * a[x] + 0.25 * b[x];
        let (mut left, mut here) = (at(0), at(0));
        for (x, pair) in out.chunks_exact_mut(2).enumerate().take(self.w) {
            let right = at((x + 1).min(self.w - 1));
            pair[0] = 0.75 * here + 0.25 * left;
            pair[1] = 0.75 * here + 0.25 * right;
            (left, here) = (here, right);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blur_conserves_light_away_from_edges() {
        let mut p = Plane::new(40, 30);
        p.splat(20.3, 15.8, 7.0);
        p.blur(3, &mut Vec::new());
        p.blur(2, &mut Vec::new());
        assert!((p.data.iter().sum::<f32>() - 7.0).abs() < 1e-3);
        assert!(p.data.iter().all(|v| *v >= 0.0 && *v < 1.0));
    }

    #[test]
    fn drawing_off_canvas_is_ignored() {
        let mut c = Canvas::new();
        let before = c.pixels.clone();
        c.disc(-100.0, 50.0, 5.0, [1, 2, 3], 1.0);
        c.line((-50.0, -50.0), (-5.0, -9.0), [9, 9, 9], 1.0, 1.0);
        let mut p = Plane::new(8, 8);
        for v in [-1.0, 8.0, 1e30, f32::NAN] {
            p.splat(v, 4.0, 1.0);
        }
        assert!(before == c.pixels && p.data.iter().all(|v| *v == 0.0));
    }

    #[test]
    fn composite_adds_flat_light_to_the_backdrop() {
        let mut c = Canvas::new();
        c.backdrop.fill(pack(10, 20, 250, 255));
        c.soft.fill(pack(16 * 5, 0, 16 * 9, 0));
        c.composite();
        assert!(c.pixels.chunks(4).all(|p| p == [15, 20, 255, 255]));
    }

    #[test]
    fn full_light_saturates_without_wrapping() {
        let mut c = Canvas::new();
        c.soft.fill(pack(4080, 4080, 4080, 0));
        c.composite();
        assert!(c.pixels.iter().all(|&p| p == 255));
    }
}
