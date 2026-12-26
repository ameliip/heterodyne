//! Waterfall memory: spectrum rows converted to BGRA pixels.
//!
//! No UI dependency: this only decides which bytes end up in the image.

/// Circular buffer of colored rows. The newest row is at the top.
pub struct Waterfall {
    width: usize,
    height: usize,
    /// Rows in circular order; `head` is the index of the newest one.
    rows: Vec<u8>,
    head: usize,
    min_db: f32,
    max_db: f32,
    lut: [[u8; 4]; 256],
}

impl Waterfall {
    pub fn new(width: usize, height: usize, min_db: f32, max_db: f32) -> Self {
        assert!(width > 0 && height > 0 && max_db > min_db);
        let mut rows = vec![0u8; width * height * 4];
        let floor = colormap(0.0);
        rows.as_chunks_mut::<4>()
            .0
            .iter_mut()
            .for_each(|p| p.copy_from_slice(&floor));
        let mut lut = [[0u8; 4]; 256];
        for (i, entry) in lut.iter_mut().enumerate() {
            *entry = colormap(i as f32 / 255.0);
        }
        Waterfall {
            width,
            height,
            rows,
            head: 0,
            min_db,
            max_db,
            lut,
        }
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    /// Adds a row of `width` values in dB at the top.
    pub fn push_row(&mut self, db: &[f32]) {
        assert_eq!(db.len(), self.width);
        self.head = (self.head + self.height - 1) % self.height;
        let scale = 255.0 / (self.max_db - self.min_db);
        let row = &mut self.rows[self.head * self.width * 4..(self.head + 1) * self.width * 4];
        for (pixel, value) in row.as_chunks_mut::<4>().0.iter_mut().zip(db) {
            let index = ((value - self.min_db) * scale).clamp(0.0, 255.0) as usize;
            pixel.copy_from_slice(&self.lut[index]);
        }
    }

    /// Copies the whole image, from the newest row to the oldest, in BGRA format.
    pub fn to_bgra(&self) -> Vec<u8> {
        let split = self.head * self.width * 4;
        let mut out = Vec::with_capacity(self.rows.len());
        out.extend_from_slice(&self.rows[split..]);
        out.extend_from_slice(&self.rows[..split]);
        out
    }
}

/// Colormap of increasing brightness: dark blue, blue, teal, yellow, white.
/// Input in [0, 1], output opaque BGRA.
fn colormap(t: f32) -> [u8; 4] {
    const STOPS: [(f32, [f32; 3]); 5] = [
        (0.00, [0.02, 0.02, 0.10]),
        (0.25, [0.10, 0.15, 0.55]),
        (0.50, [0.10, 0.60, 0.65]),
        (0.75, [0.90, 0.80, 0.25]),
        (1.00, [1.00, 1.00, 1.00]),
    ];
    let t = t.clamp(0.0, 1.0);
    let upper = STOPS
        .iter()
        .position(|(pos, _)| t <= *pos)
        .unwrap_or(STOPS.len() - 1)
        .max(1);
    let (p0, c0) = STOPS[upper - 1];
    let (p1, c1) = STOPS[upper];
    let k = (t - p0) / (p1 - p0);
    let channel = |i: usize| ((c0[i] + (c1[i] - c0[i]) * k) * 255.0).round() as u8;
    [channel(2), channel(1), channel(0), 255]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn newest_row_is_on_top_and_oldest_falls_off() {
        let mut wf = Waterfall::new(2, 3, -100.0, 0.0);
        let floor = colormap(0.0);
        let top = colormap(1.0);
        for level in [-100.0, -50.0, 0.0] {
            wf.push_row(&[level, level]);
        }
        let img = wf.to_bgra();
        assert_eq!(img.len(), 2 * 3 * 4);
        assert_eq!(&img[..4], &top, "newest row at the top");
        assert_eq!(&img[16..20], &floor, "oldest row at the bottom");

        wf.push_row(&[0.0, -100.0]);
        let img = wf.to_bgra();
        assert_eq!(&img[..4], &top);
        assert_eq!(&img[4..8], &floor, "bin order preserved");
        assert_ne!(
            &img[16..20],
            &floor,
            "the -100 dB row has fallen off the bottom"
        );
    }

    #[test]
    fn colormap_is_opaque_monotonic_in_brightness_and_clamped() {
        let luma = |c: [u8; 4]| c[0] as u32 + c[1] as u32 + c[2] as u32;
        let mut last = 0;
        for i in 0..=20 {
            let c = colormap(i as f32 / 20.0);
            assert_eq!(c[3], 255);
            assert!(luma(c) >= last, "brightness not decreasing at {i}");
            last = luma(c);
        }
        assert_eq!(colormap(-3.0), colormap(0.0));
        assert_eq!(colormap(7.0), colormap(1.0));
    }
}
