//! Checks that generated signals really have the declared frequency, level and modulation.

use std::f64::consts::TAU;

use heterodyne_core::Cf32;
use heterodyne_core::sigmf::{DataType, Reader};
use heterodyne_core::units::power_to_db;
use heterodyne_sim::{
    ImpulseNoise, Modulation, Scenario, ScenarioError, Signal, Truth, bits_to_hex, generate,
    hex_to_bits, preset, write_recording,
};

const FS: f64 = 100_000.0;

fn scenario(signals: Vec<Signal>, noise_dbfs: Option<f64>) -> Scenario {
    Scenario {
        name: "t".into(),
        description: None,
        sample_rate: FS,
        center_freq: 100e6,
        duration_s: 1.0,
        seed: 42,
        noise_dbfs,
        datatype: DataType::Cf32Le,
        impulse_noise: None,
        signals,
    }
}

fn signal(offset_hz: f64, level_dbfs: f64, modulation: Modulation) -> Signal {
    Signal {
        label: "s".into(),
        offset_hz,
        level_dbfs,
        start_s: 0.0,
        duration_s: None,
        modulation,
    }
}

fn render(sc: &Scenario) -> Vec<Cf32> {
    let mut out = Vec::new();
    generate(sc, |b| {
        out.extend_from_slice(b);
        Ok::<(), ScenarioError>(())
    })
    .unwrap();
    out
}

fn mean_power_db(x: &[Cf32]) -> f64 {
    power_to_db(x.iter().map(|s| s.norm_sqr() as f64).sum::<f64>() / x.len() as f64)
}

/// Power in dB of the component at `freq_hz` (correlation with a phasor).
fn tone_power_db(x: &[Cf32], freq_hz: f64) -> f64 {
    let (mut re, mut im) = (0.0, 0.0);
    for (n, s) in x.iter().enumerate() {
        let (sin, cos) = (-TAU * freq_hz * n as f64 / FS).sin_cos();
        re += s.re as f64 * cos - s.im as f64 * sin;
        im += s.re as f64 * sin + s.im as f64 * cos;
    }
    let n = x.len() as f64;
    power_to_db((re * re + im * im) / (n * n))
}

/// Instantaneous frequency in Hz via a quadrature discriminator.
fn inst_freq(x: &[Cf32]) -> Vec<f64> {
    x.windows(2)
        .map(|w| (w[1] * w[0].conj()).arg() as f64 * FS / TAU)
        .collect()
}

#[test]
fn carrier_has_declared_frequency_and_level() {
    let x = render(&scenario(
        vec![signal(12_345.0, -12.0, Modulation::Carrier)],
        None,
    ));
    assert_eq!(x.len(), FS as usize);
    assert!((mean_power_db(&x) + 12.0).abs() < 0.01);
    assert!((tone_power_db(&x, 12_345.0) + 12.0).abs() < 0.01);
    assert!(tone_power_db(&x, -12_345.0) < -80.0, "no mirror image");
}

#[test]
fn noise_has_declared_total_power() {
    let x = render(&scenario(vec![], Some(-30.0)));
    assert!((mean_power_db(&x) + 30.0).abs() < 0.1);
    let mean = x.iter().sum::<Cf32>() / x.len() as f32;
    assert!(mean.norm() < 1e-3, "zero-mean noise");
}

#[test]
fn nfm_has_declared_offset_and_deviation_at_constant_envelope() {
    let m = Modulation::Nfm {
        deviation_hz: 2500.0,
        tones_hz: vec![1000.0],
        ctcss_hz: None,
        ctcss_level: None,
        keying_s: None,
    };
    let x = render(&scenario(vec![signal(-20_000.0, -6.0, m)], None));
    assert!((mean_power_db(&x) + 6.0).abs() < 0.01, "constant envelope");
    let f = inst_freq(&x);
    let mean = f.iter().sum::<f64>() / f.len() as f64;
    let (min, max) = f
        .iter()
        .fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(*v), b.max(*v)));
    assert!((mean + 20_000.0).abs() < 1.0, "mean offset {mean}");
    assert!(
        (max + 20_000.0 - 2500.0).abs() < 10.0,
        "positive deviation {max}"
    );
    assert!(
        (min + 20_000.0 + 2500.0).abs() < 10.0,
        "negative deviation {min}"
    );
    // The modulating tone shows up in the instantaneous frequency with amplitude equal to
    // the deviation.
    let demod: Vec<Cf32> = f
        .iter()
        .map(|v| Cf32::new((v + 20_000.0) as f32, 0.0))
        .collect();
    let tone_amp = 2.0 * 10f64.powf(tone_power_db(&demod, 1000.0) / 20.0);
    assert!(
        (tone_amp - 2500.0).abs() < 10.0,
        "demodulated tone amplitude {tone_amp}"
    );
}

#[test]
fn am_carrier_and_sidebands_match_theory() {
    let m = Modulation::Am {
        depth: 0.5,
        tones_hz: vec![1000.0],
        keying_s: None,
    };
    let x = render(&scenario(vec![signal(10_000.0, -10.0, m)], None));
    assert!((tone_power_db(&x, 10_000.0) + 10.0).abs() < 0.01, "carrier");
    // Each sideband: (m/2)^2 relative to the carrier = -12.04 dB for m = 0.5.
    for side in [9_000.0, 11_000.0] {
        assert!(
            (tone_power_db(&x, side) + 22.04).abs() < 0.02,
            "sideband at {side}"
        );
    }
}

#[test]
fn burst_is_silent_outside_its_window() {
    let mut s = signal(5_000.0, -10.0, Modulation::Carrier);
    s.start_s = 0.25;
    s.duration_s = Some(0.5);
    let x = render(&scenario(vec![s], None));
    assert!(x[..25_000].iter().all(|v| v.norm() == 0.0));
    assert!(x[75_000..].iter().all(|v| v.norm() == 0.0));
    assert!((mean_power_db(&x[30_000..70_000]) + 10.0).abs() < 0.01);
    assert!(x[25_000].norm() < 0.01, "gradual attack");
}

#[test]
fn same_seed_same_samples_and_block_boundaries_are_seamless() {
    let mut sc = preset("three-nfm").unwrap();
    sc.duration_s = 0.6; // more than one 65536-sample block at 250 kS/s
    sc.signals.pop(); // the burst starts at 2 s, beyond the reduced duration
    let a = render(&sc);
    assert_eq!(a, render(&sc));
    sc.seed += 1;
    assert_ne!(a, render(&sc));

    // No phase jump at the boundary between blocks.
    let mut clean = scenario(vec![signal(1_000.0, 0.0, Modulation::Carrier)], None);
    clean.duration_s = 1.5;
    let f = inst_freq(&render(&clean));
    assert!(f.iter().all(|v| (v - 1000.0).abs() < 1.0));
}

#[test]
fn rejects_signals_outside_the_band() {
    let m = Modulation::Nfm {
        deviation_hz: 5000.0,
        tones_hz: vec![3000.0],
        ctcss_hz: None,
        ctcss_level: None,
        keying_s: None,
    };
    let sc = scenario(vec![signal(45_000.0, -10.0, m)], None);
    let err = generate(&sc, |_| Ok::<(), ScenarioError>(())).unwrap_err();
    assert!(matches!(err, ScenarioError::Invalid(_)));
    assert!(
        Scenario::from_toml("name='x'\nsample_rate=1.0\ncenter_freq=0.0\nduration_s=1.0\nbogus=1")
            .is_err()
    );
}

#[test]
fn three_nfm_recording_matches_its_ground_truth() {
    let dir = tempfile::tempdir().unwrap();
    let mut sc = preset("three-nfm").unwrap();
    sc.duration_s = 4.0;
    let out = write_recording(&sc, dir.path()).unwrap();

    let truth = Truth::load(&out.truth_file).unwrap();
    assert_eq!(truth, out.truth);
    assert_eq!(truth.signals.len(), 3);
    assert_eq!(truth.clipped_samples, 0);

    let mut reader = Reader::open(&out.meta).unwrap();
    assert_eq!(reader.total_samples(), truth.total_samples);
    assert_eq!(reader.total_samples(), 1_000_000);
    assert_eq!(reader.meta().annotations.len(), 3);
    assert_eq!(reader.meta().center_freq(), Some(145.5e6));

    let burst = &truth.signals[2];
    assert_eq!((burst.sample_start, burst.sample_count), (500_000, 500_000));
    assert_eq!(burst.frequency_hz, 145_587_500.0);
    assert!((truth.signals[0].snr_db.unwrap() - 45.53).abs() < 0.1);

    // The strongest signal dominates the total power of the file.
    let x = reader.read_all().unwrap();
    assert!((mean_power_db(&x) + 20.0).abs() < 0.5);
}

/// Mean frequency in Hz over a stretch of samples.
fn mean_freq(x: &[Cf32]) -> f64 {
    let turn: f64 = x
        .windows(2)
        .map(|w| (w[1] * w[0].conj()).arg() as f64)
        .sum();
    turn / (x.len() - 1) as f64 * FS / TAU
}

fn fsk(data_hex: &str, invert: bool) -> Modulation {
    Modulation::Fsk {
        deviation_hz: 4500.0,
        baud: 1000.0,
        data_hex: data_hex.into(),
        invert,
    }
}

#[test]
fn fsk_puts_each_bit_on_its_frequency_and_lasts_as_long_as_the_data() {
    // 1100 1010 at 1000 baud: 100 samples per bit, 8 ms in all.
    for invert in [false, true] {
        let mut s = signal(10_000.0, -10.0, fsk("CA", invert));
        s.start_s = 0.1;
        let sc = scenario(vec![s], None);
        let x = render(&sc);
        let start = 10_000;
        for (i, bit) in [true, true, false, false, true, false, true, false]
            .into_iter()
            .enumerate()
        {
            // Far from the bit edges and the burst ramps.
            let from = start + i * 100 + 25;
            let shift = if bit != invert { 4500.0 } else { -4500.0 };
            let f = mean_freq(&x[from..from + 50]);
            assert!((f - (10_000.0 + shift)).abs() < 1.0, "bit {i}: {f} Hz");
        }
        assert!(x[..start].iter().all(|s| s.norm() == 0.0));
        assert!(x[start + 800..].iter().all(|s| s.norm() == 0.0));
        // The phase is continuous: no jump between one bit and the next.
        let jump = x[start + 20..start + 780]
            .windows(2)
            .map(|w| (w[1] * w[0].conj()).arg().abs())
            .fold(0f32, f32::max);
        assert!(f64::from(jump) < TAU * 14_600.0 / FS, "jump of {jump} rad");

        let truth = Truth::new(&sc, 0.0, 0);
        assert_eq!(truth.signals[0].modulation, "fsk");
        assert_eq!(truth.signals[0].sample_count, 800);
        assert_eq!(truth.signals[0].occupied_bw_hz, 10_000.0);
    }
}

#[test]
fn hex_and_bits_convert_both_ways() {
    let bits = hex_to_bits("7c D2_15\nd8").unwrap();
    assert_eq!(bits.len(), 32);
    assert_eq!(bits_to_hex(&bits), "7CD215D8");
    assert_eq!(bits_to_hex(&[true, false, true]), "A");
    assert!(hex_to_bits("12G4").is_none());
}

#[test]
fn rejects_invalid_fsk_signals() {
    let bad = |m: Modulation| {
        scenario(vec![signal(0.0, -10.0, m)], None)
            .validate()
            .is_err()
    };
    assert!(bad(fsk("", false)));
    assert!(bad(fsk("xyz", false)));
    assert!(bad(Modulation::Fsk {
        deviation_hz: 4500.0,
        baud: 30_000.0,
        data_hex: "AA".into(),
        invert: false,
    }));
    assert!(bad(Modulation::Fsk {
        deviation_hz: 0.0,
        baud: 1200.0,
        data_hex: "AA".into(),
        invert: false,
    }));
    assert!(!bad(fsk("AA55", false)));
}

#[test]
fn pocsag_is_fsk_with_the_standard_polarity_and_validates_its_messages() {
    use heterodyne_sim::{POCSAG_SYNC, PocsagMessage};
    let msg = |address, numeric: Option<&str>, alpha: Option<&str>| PocsagMessage {
        address,
        function: 0,
        numeric: numeric.map(Into::into),
        alpha: alpha.map(Into::into),
    };
    let pocsag = |messages| Modulation::Pocsag {
        baud: 1200.0,
        deviation_hz: 4500.0,
        preamble_bits: 32,
        messages,
    };
    let m = pocsag(vec![msg(9, Some("123"), None)]);
    let p = m.fsk_params().unwrap();
    assert!(p.invert);
    assert_eq!(p.baud, 1200.0);
    let bits = m.bits();
    // Preamble, sync and a batch of 16 words.
    assert_eq!(bits.len(), 32 + 17 * 32);
    let sync = bits[32..64]
        .iter()
        .fold(0u32, |acc, b| acc << 1 | u32::from(*b));
    assert_eq!(sync, POCSAG_SYNC);
    assert_eq!(m.data_duration_s(), Some(bits.len() as f64 / 1200.0));
    assert_eq!(m.kind(), "pocsag");

    let bad = |m: Modulation| {
        scenario(vec![signal(0.0, -10.0, m)], None)
            .validate()
            .is_err()
    };
    assert!(!bad(pocsag(vec![msg(9, Some("123"), None)])));
    assert!(bad(pocsag(vec![msg(1 << 21, None, None)])));
    assert!(bad(pocsag(vec![msg(9, Some("12A"), None)])));
    assert!(bad(pocsag(vec![msg(9, None, Some("è"))])));
    assert!(bad(pocsag(vec![msg(9, Some("1"), Some("a"))])));
}

#[test]
fn nfm_ctcss_adds_a_sub_audio_tone_at_15_percent_of_the_deviation() {
    let m = Modulation::Nfm {
        deviation_hz: 2500.0,
        tones_hz: vec![1000.0],
        ctcss_hz: Some(88.5),
        ctcss_level: None,
        keying_s: None,
    };
    assert_eq!(m.occupied_bw_hz(), 2.0 * (2500.0 * 1.15 + 1000.0));
    let x = render(&scenario(vec![signal(-20_000.0, -6.0, m)], None));
    let demod: Vec<Cf32> = inst_freq(&x)
        .iter()
        .map(|v| Cf32::new((v + 20_000.0) as f32, 0.0))
        .collect();
    let amp = |f: f64| 2.0 * 10f64.powf(tone_power_db(&demod, f) / 20.0);
    assert!((amp(1000.0) - 2500.0).abs() < 10.0, "voice {}", amp(1000.0));
    assert!((amp(88.5) - 375.0).abs() < 5.0, "CTCSS {}", amp(88.5));

    // Out-of-range values are refused.
    for (hz, level) in [(Some(400.0), None), (Some(88.5), Some(1.5))] {
        let m = Modulation::Nfm {
            deviation_hz: 2500.0,
            tones_hz: vec![1000.0],
            ctcss_hz: hz,
            ctcss_level: level,
            keying_s: None,
        };
        let sc = scenario(vec![signal(0.0, -6.0, m)], None);
        assert!(sc.validate().is_err());
    }
}

#[test]
fn impulse_noise_has_the_declared_rate_level_and_width() {
    let mut sc = scenario(vec![], None);
    sc.duration_s = 4.0;
    sc.impulse_noise = Some(ImpulseNoise {
        rate_hz: 50.0,
        level_dbfs: -10.0,
        width_us: 100.0,
    });
    let x = render(&sc);
    // Runs of non-zero samples: 100 µs = 10 samples at 100 kS/s each.
    let mut runs = Vec::new();
    let mut len = 0;
    for v in &x {
        if v.norm() > 0.0 {
            len += 1;
        } else if len > 0 {
            runs.push(len);
            len = 0;
        }
    }
    let count = runs.len() as f64;
    assert!((count - 200.0).abs() < 45.0, "{count} impulses in 4 s");
    // Two impulses can be adjacent; most are exactly one width long.
    let single = runs.iter().filter(|r| **r == 10).count() as f64;
    assert!(single / count > 0.95, "{single} of {count}");
    let level = x.iter().map(|v| v.norm()).fold(0f32, f32::max);
    assert!((20.0 * level.log10() + 10.0).abs() < 0.01, "level {level}");

    // Same seed, same impulses; the Gaussian noise of the scenario does not change.
    assert_eq!(x, render(&sc));
    let mut noisy = sc.clone();
    noisy.noise_dbfs = Some(-40.0);
    let mut plain = noisy.clone();
    plain.impulse_noise = None;
    let (a, b) = (render(&noisy), render(&plain));
    let same = a.iter().zip(&b).filter(|(p, q)| p == q).count();
    assert!(same as f64 > 0.97 * a.len() as f64);

    sc.impulse_noise = Some(ImpulseNoise {
        rate_hz: 0.0,
        level_dbfs: -10.0,
        width_us: 100.0,
    });
    assert!(sc.validate().is_err());
}

#[test]
fn keyed_tones_pause_while_the_carrier_stays() {
    // Tones 300 ms on, 200 ms off: deviation only while on, constant envelope always.
    let m = Modulation::Nfm {
        deviation_hz: 2500.0,
        tones_hz: vec![1000.0],
        ctcss_hz: None,
        ctcss_level: None,
        keying_s: Some([0.3, 0.2]),
    };
    let sc = scenario(vec![signal(0.0, -6.0, m)], None);
    let x = render(&sc);
    assert!((mean_power_db(&x) + 6.0).abs() < 0.01, "constant envelope");
    let f = inst_freq(&x);
    let fs = sc.sample_rate;
    let peak = |from: f64, to: f64| {
        f[(from * fs) as usize..(to * fs) as usize]
            .iter()
            .fold(0.0f64, |m, v| m.max(v.abs()))
    };
    assert!(peak(0.05, 0.25) > 2400.0, "on: {}", peak(0.05, 0.25));
    assert!(peak(0.31, 0.49) < 1.0, "off: {}", peak(0.31, 0.49));
    assert!(peak(0.55, 0.75) > 2400.0, "on again");

    let bad = Modulation::Am {
        depth: 0.5,
        tones_hz: vec![800.0],
        keying_s: Some([0.01, 0.2]),
    };
    assert!(
        scenario(vec![signal(0.0, -6.0, bad)], None)
            .validate()
            .is_err()
    );
}
