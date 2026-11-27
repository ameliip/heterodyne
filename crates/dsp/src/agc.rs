//! Automatic gain control and squelch.

/// Audio AGC: brings the signal peak to a fixed level, with fast attack and slow release.
pub struct Agc {
    target: f32,
    envelope: f32,
    attack: f32,
    decay: f32,
    max_gain: f32,
}

impl Agc {
    pub fn new(sample_rate: f64) -> Self {
        let coef = |seconds: f64| (1.0 - (-1.0 / (seconds * sample_rate)).exp()) as f32;
        Agc {
            target: 0.5,
            envelope: 0.0,
            attack: coef(0.002),
            decay: coef(0.5),
            max_gain: 1e4,
        }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let mag = x.abs();
        let k = if mag > self.envelope {
            self.attack
        } else {
            self.decay
        };
        self.envelope += (mag - self.envelope) * k;
        x * (self.target / self.envelope.max(1e-9)).min(self.max_gain)
    }
}

/// Power-threshold squelch with 3 dB hysteresis.
pub struct Squelch {
    threshold_db: Option<f64>,
    power: f64,
    coef: f64,
    open: bool,
}

impl Squelch {
    /// Missing `threshold_dbfs` = always open (the level is still measured).
    pub fn new(sample_rate: f64, threshold_dbfs: Option<f64>) -> Self {
        Squelch {
            threshold_db: threshold_dbfs,
            power: 0.0,
            coef: 1.0 - (-1.0 / (0.005 * sample_rate)).exp(),
            open: threshold_dbfs.is_none(),
        }
    }

    /// Updates the measurement with the instantaneous power of one channel sample.
    /// Returns `true` if the audio must pass.
    #[inline]
    pub fn update(&mut self, power: f32) -> bool {
        self.power += (power as f64 - self.power) * self.coef;
        if let Some(thr) = self.threshold_db {
            let level = self.level_dbfs();
            if self.open {
                self.open = level > thr - 3.0;
            } else {
                self.open = level > thr;
            }
        }
        self.open
    }

    /// Changes the threshold keeping the measured level: the new threshold applies from the
    /// next sample, without the settling of a new squelch.
    pub fn set_threshold(&mut self, threshold_dbfs: Option<f64>) {
        self.threshold_db = threshold_dbfs;
        self.open = threshold_dbfs.is_none_or(|thr| self.level_dbfs() > thr);
    }

    pub fn is_open(&self) -> bool {
        self.open
    }

    /// Mean channel power in dBFS.
    pub fn level_dbfs(&self) -> f64 {
        10.0 * self.power.max(1e-20).log10()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn agc_levels_signals_of_very_different_amplitude() {
        for amp in [0.001f32, 0.05, 2.0] {
            let mut agc = Agc::new(48_000.0);
            let y: Vec<f32> = (0..48_000)
                .map(|n| agc.process(amp * (n as f32 * 0.13).sin()))
                .collect();
            let peak = y[24_000..].iter().fold(0f32, |a, v| a.max(v.abs()));
            assert!((peak - 0.5).abs() < 0.05, "amplitude {amp}: peak {peak}");
        }
    }

    #[test]
    fn squelch_threshold_changes_keep_the_measured_level() {
        let mut sq = Squelch::new(50_000.0, None);
        let p = 10f64.powf(-30.0 / 10.0) as f32;
        (0..5000).for_each(|_| {
            sq.update(p);
        });
        sq.set_threshold(Some(-20.0));
        assert!(!sq.is_open());
        assert!((sq.level_dbfs() + 30.0).abs() < 0.1);
        sq.set_threshold(Some(-40.0));
        assert!(sq.is_open());
        sq.set_threshold(None);
        assert!(sq.is_open());
    }

    #[test]
    fn squelch_opens_and_closes_with_hysteresis() {
        let fs = 50_000.0;
        let mut sq = Squelch::new(fs, Some(-40.0));
        let feed = |sq: &mut Squelch, db: f64| {
            let p = 10f64.powf(db / 10.0) as f32;
            (0..5000).map(|_| sq.update(p)).last().unwrap()
        };
        assert!(!feed(&mut sq, -60.0));
        assert!(feed(&mut sq, -30.0));
        assert!((sq.level_dbfs() + 30.0).abs() < 0.1);
        assert!(feed(&mut sq, -42.0), "inside the hysteresis it stays open");
        assert!(!feed(&mut sq, -45.0));
        assert!(
            !feed(&mut sq, -41.0),
            "inside the hysteresis it stays closed"
        );
        assert!(Squelch::new(fs, None).update(0.0));
    }
}
