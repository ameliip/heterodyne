//! M1 acceptance test: from the simulated file to the audio, through the executable.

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

fn sinad(wav: &Path, tones: &[f64]) -> f64 {
    let (rate, audio) = read_wav(wav).unwrap();
    assert_eq!(rate, 48_000);
    assert!(
        (audio.len() as i64 - 4 * 48_000).abs() < 100,
        "duration {}",
        audio.len()
    );
    tone_fit(&audio[14_400..], 48_000.0, tones).sinad_db()
}

#[test]
fn two_nfm_channels_are_extracted_simultaneously_into_wav() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&[
        "sim",
        "--preset",
        "three-nfm",
        "--duration",
        "4",
        "--out",
        d,
    ]);
    let rec = dir.path().join("three-nfm");
    let stdout = ok(&[
        "demod",
        rec.to_str().unwrap(),
        "--vfo",
        "145.425M:nfm",
        "--vfo",
        "145.5125M:nfm",
        "--deviation",
        "2500",
        "--out",
        d,
    ]);
    assert!(stdout.contains("2 channels"));

    let strong = sinad(&dir.path().join("three-nfm_145425000_nfm.wav"), &[1000.0]);
    let medium = sinad(
        &dir.path().join("three-nfm_145512500_nfm.wav"),
        &[700.0, 1900.0],
    );
    assert!(strong > 40.0, "strong channel: SINAD {strong:.1} dB");
    assert!(medium > 30.0, "medium channel: SINAD {medium:.1} dB");
    assert!(
        strong > medium + 5.0,
        "the stronger channel must come out cleaner"
    );

    // A VFO on an empty frequency must not contain any of the tones.
    ok(&[
        "demod",
        rec.to_str().unwrap(),
        "--vfo",
        "145.46M:nfm",
        "--out",
        d,
    ]);
    assert!(
        sinad(
            &dir.path().join("three-nfm_145460000_nfm.wav"),
            &[1000.0, 700.0, 1900.0]
        ) < 1.0
    );
}

#[test]
fn check_measures_every_signal_against_the_ground_truth() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    for preset in ["three-nfm", "mixed-analog"] {
        ok(&["sim", "--preset", preset, "--out", d]);
        let rec = dir.path().join(preset);
        let stdout = ok(&["check", rec.to_str().unwrap(), "--min-sinad", "25"]);
        assert_eq!(stdout.matches(" ok").count(), 3, "{stdout}");
        // An unreachable threshold makes the command fail.
        assert!(
            !heterodyne(&["check", rec.to_str().unwrap(), "--min-sinad", "90"])
                .status
                .success()
        );
    }
}

#[test]
fn rejects_channels_outside_the_recorded_band() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&[
        "sim",
        "--preset",
        "mixed-analog",
        "--duration",
        "1.5",
        "--out",
        d,
    ]);
    let rec = dir.path().join("mixed-analog");
    let out = heterodyne(&[
        "demod",
        rec.to_str().unwrap(),
        "--vfo",
        "122M:am",
        "--out",
        d,
    ]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("falls outside the"));
}
