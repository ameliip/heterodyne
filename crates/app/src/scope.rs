//! View geometry: which slice of the band is visible and how it maps onto the screen.
//!
//! All frequencies are offsets in Hz from the band center, unless stated otherwise.

/// Maximum zoom relative to the whole band.
const MAX_ZOOM: f64 = 128.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ViewRange {
    /// Left edge of the view.
    pub start_hz: f64,
    /// Width of the view.
    pub span_hz: f64,
    sample_rate: f64,
}

impl ViewRange {
    /// View of the whole sampled band.
    pub fn full(sample_rate: f64) -> Self {
        ViewRange {
            start_hz: -sample_rate / 2.0,
            span_hz: sample_rate,
            sample_rate,
        }
    }

    #[cfg(test)]
    pub fn is_full(&self) -> bool {
        self.span_hz >= self.sample_rate
    }

    pub fn zoom_factor(&self) -> f64 {
        self.sample_rate / self.span_hz
    }

    /// Frequency at horizontal position `frac` (0 = left edge, 1 = right edge).
    pub fn freq_at(&self, frac: f64) -> f64 {
        self.start_hz + frac * self.span_hz
    }

    /// Horizontal position (0..1 when visible) of frequency `hz`.
    pub fn frac_of(&self, hz: f64) -> f64 {
        (hz - self.start_hz) / self.span_hz
    }

    /// Multiplies the width by `factor` while keeping the frequency under `anchor_frac` fixed.
    pub fn zoom(&mut self, factor: f64, anchor_frac: f64) {
        let anchor = self.freq_at(anchor_frac);
        self.span_hz = (self.span_hz * factor).clamp(self.sample_rate / MAX_ZOOM, self.sample_rate);
        self.start_hz = anchor - anchor_frac * self.span_hz;
        self.clamp();
    }

    /// Pans the view by `delta_frac` widths (positive = towards higher frequencies).
    pub fn pan(&mut self, delta_frac: f64) {
        self.start_hz += delta_frac * self.span_hz;
        self.clamp();
    }

    fn clamp(&mut self) {
        let lowest = -self.sample_rate / 2.0;
        let highest = self.sample_rate / 2.0 - self.span_hz;
        self.start_hz = self.start_hz.clamp(lowest, highest.max(lowest));
    }
}

/// "Round" ticks (1, 2 or 5 times a power of ten) falling in `[start_hz, start_hz + span_hz]`.
/// Returns the step and the tick frequencies.
pub fn ticks(start_hz: f64, span_hz: f64, max_ticks: usize) -> (f64, Vec<f64>) {
    let raw = span_hz / max_ticks.max(1) as f64;
    let magnitude = 10f64.powf(raw.log10().floor());
    let step = [1.0, 2.0, 5.0, 10.0]
        .iter()
        .map(|m| m * magnitude)
        .find(|s| *s >= raw)
        .unwrap_or(10.0 * magnitude);
    let first = (start_hz / step).ceil() as i64;
    let last = ((start_hz + span_hz) / step).floor() as i64;
    (step, (first..=last).map(|k| k as f64 * step).collect())
}

/// Absolute frequency in MHz with the decimals needed to tell ticks `step_hz` apart.
pub fn format_mhz(hz: f64, step_hz: f64) -> String {
    let decimals = (6.0 - step_hz.max(1.0).log10().floor()).clamp(0.0, 6.0) as usize;
    format!("{:.*}", decimals, hz / 1e6)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mapping_is_consistent_in_both_directions() {
        let mut v = ViewRange::full(250_000.0);
        assert!(v.is_full());
        assert_eq!(v.freq_at(0.0), -125_000.0);
        assert_eq!(v.freq_at(0.5), 0.0);
        v.zoom(0.25, 0.8);
        for frac in [0.0, 0.3, 1.0] {
            assert!((v.frac_of(v.freq_at(frac)) - frac).abs() < 1e-12);
        }
    }

    #[test]
    fn zoom_keeps_the_anchor_frequency_under_the_cursor() {
        let mut v = ViewRange::full(250_000.0);
        let anchor = v.freq_at(0.7);
        v.zoom(0.5, 0.7);
        assert_eq!(v.span_hz, 125_000.0);
        assert!((v.freq_at(0.7) - anchor).abs() < 1e-6);
        assert_eq!(v.zoom_factor(), 2.0);
    }

    #[test]
    fn view_never_leaves_the_band_and_zoom_is_limited() {
        let mut v = ViewRange::full(250_000.0);
        v.zoom(4.0, 0.5);
        assert!(v.is_full(), "cannot widen beyond the band");
        v.zoom(0.1, 0.0);
        v.pan(-10.0);
        assert_eq!(v.start_hz, -125_000.0);
        v.pan(100.0);
        assert!((v.start_hz + v.span_hz - 125_000.0).abs() < 1e-6);
        for _ in 0..100 {
            v.zoom(0.5, 0.5);
        }
        assert!((v.zoom_factor() - MAX_ZOOM).abs() < 1e-9);
    }

    #[test]
    fn ticks_are_round_and_inside_the_view() {
        let (step, t) = ticks(145_375_000.0, 250_000.0, 10);
        assert_eq!(step, 50_000.0);
        assert_eq!(t.first().copied(), Some(145_400_000.0));
        assert_eq!(t.last().copied(), Some(145_600_000.0));
        assert_eq!(t.len(), 5);

        let (step, t) = ticks(145_420_000.0, 10_000.0, 8);
        assert_eq!(step, 2_000.0);
        assert!(
            t.iter()
                .all(|f| (145_420_000.0..=145_430_000.0).contains(f))
        );
    }

    #[test]
    fn labels_have_enough_decimals_for_the_step() {
        assert_eq!(format_mhz(145_400_000.0, 50_000.0), "145.40");
        assert_eq!(format_mhz(145_422_000.0, 2_000.0), "145.422");
        assert_eq!(format_mhz(145_425_100.0, 100.0), "145.4251");
        assert_eq!(format_mhz(100_000_000.0, 1_000_000.0), "100");
    }
}
