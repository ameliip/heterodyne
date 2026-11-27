//! Realignment between the clock of the audio producer (the receiver) and that of the audio
//! device. Logic only, no dependency on the audio system.
//!
//! The two clocks differ by a few tens of parts per million: without correction the queue
//! between them underruns or overflows every few minutes, with a click. Here the queue fill
//! is observed and the resampling ratio is nudged by a tiny amount so that it stays around a
//! fixed value.

/// Queue fill to aim for, measured right after an enqueue.
pub const TARGET_SECONDS: f64 = 0.2;
/// Maximum rate correction: half a percent is not audible as detuning.
const MAX_CORRECTION: f64 = 0.005;
/// Time constant of the fill average, which oscillates on every block.
const SMOOTHING_SECONDS: f64 = 1.0;
/// Correction per second of excess in the queue: 50 ms of excess is 0.5%.
const PROPORTIONAL: f64 = 0.1;
/// Time in which the integral part learns the constant offset between the two clocks.
const INTEGRAL_SECONDS: f64 = 20.0;

/// Proportional-integral controller on the queue fill.
pub struct RateControl {
    /// Average fill, in seconds; absent until there is a measurement.
    smoothed: Option<f64>,
    integral: f64,
    correction: f64,
}

impl RateControl {
    pub fn new() -> Self {
        RateControl {
            smoothed: None,
            integral: 0.0,
            correction: 0.0,
        }
    }

    /// Correction in force: fraction by which the output is shortened (positive) or lengthened
    /// (negative). At steady state it is the offset between the two clocks.
    pub fn correction(&self) -> f64 {
        self.correction
    }

    /// Offset between the two clocks learned so far: the slow part of the correction, without
    /// the swings with which the controller chases the instantaneous fill (one millisecond of
    /// queue more or less is worth 100 parts per million of correction).
    pub fn learned_offset(&self) -> f64 {
        self.integral
    }

    /// Restarts from the next measurement, keeping the offset already learned. Call it when the
    /// queue has underrun or overflowed: the fill jumped for a reason that is not clock
    /// drift.
    pub fn restart(&mut self) {
        self.smoothed = None;
        self.correction = self.integral;
    }

    /// Updates with the queue fill (`fill_s`, in seconds) observed after queueing `elapsed_s`
    /// seconds of audio. Returns the new correction.
    pub fn update(&mut self, fill_s: f64, elapsed_s: f64) -> f64 {
        let smoothed = match self.smoothed {
            Some(previous) => {
                let weight = (elapsed_s / SMOOTHING_SECONDS).min(1.0);
                previous + (fill_s - previous) * weight
            }
            None => fill_s,
        };
        self.smoothed = Some(smoothed);
        let error = smoothed - TARGET_SECONDS;
        self.integral = (self.integral + PROPORTIONAL / INTEGRAL_SECONDS * error * elapsed_s)
            .clamp(-MAX_CORRECTION, MAX_CORRECTION);
        self.correction =
            (PROPORTIONAL * error + self.integral).clamp(-MAX_CORRECTION, MAX_CORRECTION);
        self.correction
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Simulates producer and consumer with different clocks. Returns the minimum and maximum
    /// fill of the last quarter of the run and the final correction.
    fn simulate(source_error: f64, minutes: f64, start_fill: f64) -> (f64, f64, f64) {
        let mut control = RateControl::new();
        let block = 0.025; // the engine delivers 40 blocks per second
        let callback = 0.010; // the device asks for 100
        let mut fill = start_fill;
        let (mut min, mut max) = (f64::MAX, f64::MIN);
        let steps = (minutes * 60.0 / block) as usize;
        let mut consumed_until = 0.0;
        for step in 0..steps {
            // In one block the receiver, faster by `source_error`, delivers more audio than
            // the device plays; the correction shortens it.
            fill += block * (1.0 + source_error) * (1.0 - control.correction());
            control.update(fill, block);
            if step >= steps * 3 / 4 {
                min = min.min(fill);
                max = max.max(fill);
            }
            let now = (step + 1) as f64 * block;
            while consumed_until + callback <= now {
                consumed_until += callback;
                fill -= callback;
            }
            assert!(
                fill > 0.0 && fill < 0.5,
                "queue at {fill} s after {now:.1} s: a click would have been heard"
            );
        }
        (min, max, control.correction())
    }

    #[test]
    fn holds_the_queue_against_a_fast_receiver() {
        // 100 ppm: without correction the queue would grow by 6 ms per minute.
        let (min, max, correction) = simulate(100e-6, 10.0, 0.14);
        assert!(
            (correction - 100e-6).abs() < 10e-6,
            "correction {correction}"
        );
        assert!(
            min > TARGET_SECONDS - 0.02 && max < TARGET_SECONDS + 0.02,
            "{min}..{max}"
        );
    }

    #[test]
    fn holds_the_queue_against_a_slow_receiver() {
        let (min, max, correction) = simulate(-150e-6, 10.0, 0.14);
        assert!(
            (correction + 150e-6).abs() < 10e-6,
            "correction {correction}"
        );
        assert!(
            min > TARGET_SECONDS - 0.02 && max < TARGET_SECONDS + 0.02,
            "{min}..{max}"
        );
    }

    #[test]
    fn recovers_from_a_queue_far_from_the_target() {
        // Starting with an almost full queue: it settles without underrunning or overflowing.
        let (min, max, _) = simulate(30e-6, 5.0, 0.40);
        assert!(
            min > TARGET_SECONDS - 0.02 && max < TARGET_SECONDS + 0.02,
            "{min}..{max}"
        );
    }

    #[test]
    fn correction_never_exceeds_the_limit() {
        let mut control = RateControl::new();
        for _ in 0..10_000 {
            assert!(control.update(0.49, 0.025) <= MAX_CORRECTION);
        }
        for _ in 0..100_000 {
            assert!(control.update(0.0, 0.025) >= -MAX_CORRECTION);
        }
    }

    #[test]
    fn restart_keeps_the_learned_offset() {
        let mut control = RateControl::new();
        let mut fill = 0.15;
        for _ in 0..40 * 600 {
            fill += 0.025 * 80e-6 - 0.025 * control.correction();
            control.update(fill, 0.025);
        }
        let learned = control.correction();
        assert!((learned - 80e-6).abs() < 10e-6);
        assert!((control.learned_offset() - 80e-6).abs() < 10e-6);
        control.restart();
        assert!((control.correction() - learned).abs() < 5e-6);
    }
}
