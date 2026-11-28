//! Voice filters of `demod` (block FA1): CTCSS removal, noise blanker, no clipping.

use std::path::Path;
use std::process::Command;

use heterodyne_core::wav::read_wav;
use heterodyne_dsp::measure::tone_fit;

fn heterodyne(args: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_heterodyne"))
        .args(args)
        .output()
        .unwrap()
}

fn ok(args: &[&str]) -> String {
    let out = heterodyne(args);
    assert!(
        out.status.success(),
        "{args:?}\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    String::from_utf8_lossy(&out.stdout).into_owned()
}

/// Audio after the first second (filter, AGC and squelch settling).
fn audio(wav: &Path) -> Vec<f32> {
    let (rate, audio) = read_wav(wav).unwrap();
    assert_eq!(rate, 48_000);
    audio[48_000..].to_vec()
}

fn sim(dir: &Path, preset: &str, seconds: &str) -> String {
    ok(&[
        "sim",
        "--preset",
        preset,
        "--duration",
        seconds,
        "--out",
        dir.to_str().unwrap(),
    ]);
    dir.join(preset).to_str().unwrap().to_string()
}

#[test]
fn voice_filters_remove_the_ctcss_and_the_noise_blanker_removes_impulses() {
    let dir = tempfile::tempdir().unwrap();
    let rec = sim(dir.path(), "voice-filters", "4");
    let (plain, filtered, blanked) = (
        dir.path().join("plain"),
        dir.path().join("filtered"),
        dir.path().join("blanked"),
    );
    let vfos = [
        "--vfo",
        "144.95M:nfm",
        "--vfo",
        "145.025M:am",
        "--deviation",
        "2500",
    ];
    let mut args = vec!["demod", rec.as_str()];
    args.extend(vfos);
    let with = |out: &Path, extra: &[&str]| {
        let mut a = args.clone();
        a.extend(["--out", out.to_str().unwrap()]);
        a.extend(extra);
        ok(&a)
    };
    let stdout = with(&plain, &["--no-voice-filter"]);
    assert_eq!(stdout.matches("voice: off").count(), 2, "{stdout}");
    let stdout = with(&filtered, &[]);
    assert!(
        stdout.contains("voice: high-pass 300 Hz, low-pass 3000 Hz, de-emphasis 750 us"),
        "{stdout}"
    );
    assert!(stdout.contains("voice: high-pass 100 Hz, low-pass 4500 Hz"));
    assert!(!stdout.contains("clipped"), "{stdout}");
    let stdout = with(&blanked, &["--nb", "10"]);
    assert!(stdout.contains("noise blanker 10 dB 50 us"), "{stdout}");
    assert!(stdout.contains("% of the samples blanked"), "{stdout}");

    // CTCSS at 88.5 Hz against the 1 kHz voice tone.
    let nfm = "voice-filters_144950000_nfm.wav";
    let ctcss_db = |dir: &Path| {
        let fit = tone_fit(&audio(&dir.join(nfm)), 48_000.0, &[1000.0, 88.5]);
        10.0 * (fit.tone_power[1] / fit.tone_power[0]).log10()
    };
    let (before, after) = (ctcss_db(&plain), ctcss_db(&filtered));
    assert!(before > -20.0, "CTCSS without the filter at {before:.1} dB");
    assert!(after < before - 25.0, "CTCSS {before:.1} -> {after:.1} dB");

    // AM with impulses: the noise blanker improves the SINAD.
    let am = "voice-filters_145025000_am.wav";
    let sinad = |dir: &Path| tone_fit(&audio(&dir.join(am)), 48_000.0, &[800.0]).sinad_db();
    let (without, with_nb) = (sinad(&filtered), sinad(&blanked));
    assert!(
        with_nb > without + 6.0,
        "AM SINAD {without:.1} -> {with_nb:.1} dB with --nb"
    );
}

#[test]
fn recommended_settings_no_longer_clip() {
    // Review item C17: three-nfm with --deviation 2500 (the 5 kHz burst) and the AM of
    // mixed-analog clipped with the plain demodulator output.
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    let three = sim(dir.path(), "three-nfm", "4");
    let mixed = sim(dir.path(), "mixed-analog", "2");
    let nfm = [
        "demod",
        three.as_str(),
        "--vfo",
        "145.425M:nfm",
        "--vfo",
        "145.5875M:nfm",
        "--deviation",
        "2500",
        "--out",
        d,
    ];
    let am = [
        "demod",
        mixed.as_str(),
        "--vfo",
        "120.975M:am",
        "--squelch",
        "-60",
        "--out",
        d,
    ];
    for args in [&nfm[..], &am[..]] {
        let stdout = ok(args);
        assert!(!stdout.contains("clipped"), "{stdout}");
        let mut plain = args.to_vec();
        plain.push("--no-voice-filter");
        assert!(ok(&plain).contains("audio samples clipped"));
    }
}

#[test]
fn voice_options_are_parsed_and_documented() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    let rec = sim(dir.path(), "mixed-analog", "1.5");
    let stdout = ok(&[
        "demod",
        &rec,
        "--vfo",
        "121.05M:nfm",
        "--hpf",
        "off",
        "--lpf",
        "2500",
        "--deemph",
        "off",
        "--out",
        d,
    ]);
    assert!(stdout.contains("voice: low-pass 2500 Hz, AGC"), "{stdout}");
    // Wrong values and contradictory options are refused.
    assert!(
        !heterodyne(&["demod", &rec, "--vfo", "121.05M:nfm", "--hpf", "x"])
            .status
            .success()
    );
    assert!(
        !heterodyne(&[
            "demod",
            &rec,
            "--vfo",
            "121.05M:nfm",
            "--nb",
            "10",
            "--no-voice-filter"
        ])
        .status
        .success()
    );
    let help = ok(&["demod", "--help"]);
    for text in [
        "--hpf",
        "default: 300 in nfm",
        "--lpf",
        "default: 3000 in nfm",
        "--deemph",
        "default: 750 in nfm",
        "--nb ",
        "default: off",
        "--nb-width",
        "default: 50",
        "--no-voice-filter",
    ] {
        assert!(help.contains(text), "missing {text:?} in\n{help}");
    }
}
