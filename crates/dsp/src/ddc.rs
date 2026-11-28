//! Digital down-converter: extracts a narrow channel from a wideband signal.

use heterodyne_core::Cf32;

use crate::fir::{DecimatingFir, Fir, lowpass_auto};
use crate::nco::Nco;

/// Translation to zero frequency, integer decimation and channel filter.
///
/// Two stages: the first decimates protecting the channel from aliasing with a short
/// filter, the second sets the selectivity working already at the reduced sample rate.
pub struct Ddc {
    sample_rate: f64,
    nco: Nco,
    decimator: Option<DecimatingFir<Cf32>>,
    channel: Fir<Cf32>,
    out_rate: f64,
    /// Group delay of the two filters, in output samples.
    delay: f64,
    decim: usize,
}

impl Ddc {
    /// * `offset_hz`: channel center relative to the band center.
    /// * `bandwidth_hz`: channel bandwidth (-6 dB point of the filter).
    /// * `min_out_rate`: minimum desired sample rate at the output.
    pub fn new(sample_rate: f64, offset_hz: f64, bandwidth_hz: f64, min_out_rate: f64) -> Self {
        assert!(bandwidth_hz > 0.0 && bandwidth_hz < sample_rate);
        let min_out_rate = min_out_rate.max(1.5 * bandwidth_hz);
        let decim = ((sample_rate / min_out_rate).floor() as usize).max(1);
        let out_rate = sample_rate / decim as f64;
        let half = bandwidth_hz / 2.0;

        let mut delay = 0.0;
        let decimator = (decim > 1).then(|| {
            // Everything that would fold into the channel is attenuated by 80 dB.
            let taps = lowpass_auto(half / sample_rate, (out_rate - half) / sample_rate, 80.0);
            delay += (taps.len() - 1) as f64 / 2.0 / decim as f64;
            DecimatingFir::new(&taps, decim)
        });
        // Transition equal to 20% of the channel bandwidth, centered on the edge.
        let taps = lowpass_auto(
            0.8 * half / out_rate,
            (1.2 * half / out_rate).min(0.5),
            70.0,
        );
        delay += (taps.len() - 1) as f64 / 2.0;
        Ddc {
            sample_rate,
            nco: Nco::new(-offset_hz, sample_rate),
            decimator,
            channel: Fir::new(&taps),
            out_rate,
            delay,
            decim,
        }
    }

    /// Sample rate of the output samples.
    pub fn out_rate(&self) -> f64 {
        self.out_rate
    }

    /// Group delay (linear-phase filters) in output samples.
    pub fn delay_samples(&self) -> f64 {
        self.delay
    }

    /// Decimation factor.
    pub fn decimation(&self) -> usize {
        self.decim
    }

    /// Instant, in input samples from the start of the stream, that corresponds to
    /// position `j` (possibly fractional) in the output samples: it accounts for the filter
    /// delay and for output `j` being born with input `(j + 1)·decimation − 1`.
    pub fn input_position(&self, j: f64) -> f64 {
        let d = self.decim as f64;
        d * (j - self.delay) + d - 1.0
    }

    /// Retunes without phase discontinuity.
    pub fn set_offset(&mut self, offset_hz: f64) {
        self.nco.set_freq(-offset_hz, self.sample_rate);
    }

    /// Processes a block and queues the channel samples to `out`.
    pub fn process(&mut self, input: &[Cf32], out: &mut Vec<Cf32>) {
        self.process_with(input, out, |x| x);
    }

    /// Like [`Ddc::process`], passing every sample through `between` after the decimation
    /// and before the channel filter, where the band is still wider than the channel and a
    /// short impulse has not yet been stretched by the selective filter.
    pub fn process_with(
        &mut self,
        input: &[Cf32],
        out: &mut Vec<Cf32>,
        mut between: impl FnMut(Cf32) -> Cf32,
    ) {
        match &mut self.decimator {
            Some(dec) => {
                for x in input {
                    if let Some(y) = dec.push(*x * self.nco.next()) {
                        out.push(self.channel.push(between(y)));
                    }
                }
            }
            None => {
                for x in input {
                    out.push(self.channel.push(between(*x * self.nco.next())));
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    fn tone(freq: f64, fs: f64, n: usize) -> Vec<Cf32> {
        (0..n)
            .map(|i| Cf32::from_polar(1.0, (TAU * freq * i as f64 / fs % TAU) as f32))
            .collect()
    }

    fn power_db(x: &[Cf32]) -> f64 {
        10.0 * (x.iter().map(|s| s.norm_sqr() as f64).sum::<f64>() / x.len() as f64).log10()
    }

    fn run(ddc: &mut Ddc, x: &[Cf32]) -> Vec<Cf32> {
        let mut out = Vec::new();
        for chunk in x.chunks(777) {
            ddc.process(chunk, &mut out);
        }
        out
    }

    #[test]
    fn selects_the_channel_and_rejects_neighbours() {
        let fs = 250_000.0;
        let mut ddc = Ddc::new(fs, 50_000.0, 12_500.0, 48_000.0);
        assert_eq!(ddc.out_rate(), 50_000.0);
        let skip = 1000;

        // Inside the channel: passes unchanged and ends up at 1 kHz in baseband.
        let y = run(&mut ddc, &tone(51_000.0, fs, 100_000));
        assert!(power_db(&y[skip..]).abs() < 0.05);
        let f: f64 = y[skip..]
            .windows(2)
            .map(|w| (w[1] * w[0].conj()).arg() as f64)
            .sum::<f64>()
            / (y.len() - skip - 1) as f64
            * 50_000.0
            / TAU;
        assert!((f - 1000.0).abs() < 0.5, "baseband frequency {f}");

        // Adjacent channel at 12.5 kHz and signals that would fold onto it: suppressed.
        for f in [62_500.0, 37_500.0, 100_000.0, 0.0, -50_000.0, 100_500.0] {
            let mut ddc = Ddc::new(fs, 50_000.0, 12_500.0, 48_000.0);
            let y = run(&mut ddc, &tone(f, fs, 100_000));
            assert!(
                power_db(&y[skip..]) < -65.0,
                "{f} Hz: {} dB",
                power_db(&y[skip..])
            );
        }
    }

    #[test]
    fn works_without_decimation() {
        let fs = 48_000.0;
        let mut ddc = Ddc::new(fs, -5_000.0, 10_000.0, 48_000.0);
        assert_eq!(ddc.out_rate(), fs);
        let y = run(&mut ddc, &tone(-5_000.0, fs, 20_000));
        assert!(power_db(&y[500..]).abs() < 0.05);
    }
}
