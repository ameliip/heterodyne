//! Noise reduction of the voice (block FA3): `demod --nr`, `nr-compare`, keyed tones in
//! `check`.

use std::path::Path;
use std::process::Command;

use heterodyne_core::wav::read_wav;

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

/// Numbers of the `nr-compare` row of a method, after the line of the signal.
fn row(stdout: &str, signal: &str, method: &str) -> Vec<f64> {
    let mut lines = stdout.lines().skip_while(|l| !l.starts_with(signal));
    let line = lines
        .find(|l| l.split_whitespace().any(|w| w == method))
        .unwrap_or_else(|| panic!("no {method} row for {signal} in\n{stdout}"));
    line.split_whitespace()
        .filter_map(|w| w.trim_start_matches('+').parse::<f64>().ok())
        .collect()
}

#[test]
fn nr_compare_measures_keyed_voice_and_writes_the_ab_files() {
    let dir = tempfile::tempdir().unwrap();
    let rec = sim(dir.path(), "voice-nr", "6");
    let out = dir.path().join("ab");
    let stdout = ok(&["nr-compare", &rec, "--out", out.to_str().unwrap()]);

    for signal in ["nfm-sillabe", "nfm-sillabe-debole", "am-sillabe"] {
        let off = row(&stdout, signal, "off");
        let spectral = row(&stdout, signal, "spectral");
        let rnnoise = row(&stdout, signal, "rnnoise");
        // off: SINAD only; the others: SINAD, tones, noise, level.
        assert_eq!(
            (off.len(), spectral.len(), rnnoise.len()),
            (1, 4, 4),
            "{stdout}"
        );
        assert!(
            spectral[0] > off[0] + 6.0,
            "{signal}: SINAD {} -> {}",
            off[0],
            spectral[0]
        );
        assert!(spectral[1] > -1.0, "{signal}: tones {} dB", spectral[1]);
        assert!(
            (-16.0..-12.0).contains(&spectral[2]),
            "{signal}: noise in the pauses {} dB",
            spectral[2]
        );
        // RNNoise never goes beyond the level either.
        assert!(
            rnnoise[2] > -16.0,
            "{signal}: rnnoise noise {} dB",
            rnnoise[2]
        );

        // Three WAV files of the same length, one per method.
        let lens: Vec<usize> = ["off", "spectral", "rnnoise"]
            .iter()
            .map(|m| {
                let (rate, a) = read_wav(&out.join(format!("voice-nr_{signal}_{m}.wav"))).unwrap();
                assert_eq!(rate, 48_000);
                a.len()
            })
            .collect();
        assert!(lens.iter().all(|l| *l == lens[0]), "{signal}: {lens:?}");
    }
}

#[test]
fn demod_nr_keeps_the_audio_aligned_and_reports_the_level() {
    let dir = tempfile::tempdir().unwrap();
    let rec = sim(dir.path(), "voice-nr", "4");
    let d = dir.path();
    let run = |sub: &str, extra: &[&str]| {
        let out = d.join(sub);
        let mut args = vec![
            "demod",
            rec.as_str(),
            "--vfo",
            "144.95M:nfm",
            "--deviation",
            "2500",
            "--out",
            out.to_str().unwrap(),
        ];
        args.extend(extra);
        let stdout = ok(&args);
        let (_, audio) = read_wav(&out.join("voice-nr_144950000_nfm.wav")).unwrap();
        (stdout, audio)
    };
    let (stdout, plain) = run("plain", &[]);
    assert!(!stdout.contains("noise reduction"), "{stdout}");
    // The AM channel peaks at the limiter: the noise reduction must not push it to clipping.
    for method in ["spectral", "rnnoise"] {
        let out = d.join(format!("am_{method}"));
        let stdout = ok(&[
            "demod",
            rec.as_str(),
            "--vfo",
            "145.075M:am",
            "--nr",
            method,
            "--out",
            out.to_str().unwrap(),
        ]);
        assert!(!stdout.contains("clipped"), "{method}: {stdout}");
    }
    for (method, level) in [("spectral", "15"), ("rnnoise", "10")] {
        let (stdout, cleaned) = run(method, &["--nr", method, "--nr-level", level]);
        assert!(
            stdout.contains(&format!("noise reduction: {method}, max {level} dB")),
            "{stdout}"
        );
        assert!(stdout.contains("mean level change"), "{stdout}");
        assert_eq!(plain.len(), cleaned.len(), "{method}");
        // Same instants: the correlation peaks at lag 0.
        let corr = |lag: isize| -> f64 {
            (60_000..150_000)
                .map(|i| plain[i] as f64 * cleaned[(i as isize + lag) as usize] as f64)
                .sum()
        };
        let best = (-200..=200)
            .max_by(|a, b| corr(*a).total_cmp(&corr(*b)))
            .unwrap();
        assert!(best.abs() <= 2, "{method}: lag {best}");
    }
}

#[test]
fn nr_options_are_checked_and_documented() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    let rec = sim(dir.path(), "voice-nr", "1.5");
    // Never in wfm.
    let stdout = ok(&[
        "demod", &rec, "--vfo", "145M:wfm", "--nr", "spectral", "--out", d,
    ]);
    assert!(stdout.contains("noise reduction: off in wfm"), "{stdout}");
    for bad in [
        &["--nr", "wiener"][..],
        &["--nr", "spectral", "--nr-level", "50"],
        &["--nr", "rnnoise", "--nr-level", "1"],
    ] {
        let mut args = vec!["demod", rec.as_str(), "--vfo", "144.95M:nfm", "--out", d];
        args.extend(bad);
        assert!(!heterodyne(&args).status.success(), "{bad:?}");
    }
    let help = ok(&["demod", "--help"]);
    for text in ["--nr <off|spectral|rnnoise>", "--nr-level", "default: 15"] {
        assert!(help.contains(text), "missing {text:?} in\n{help}");
    }

    // A real recording has no truth: only the level, and the channels must be given.
    std::fs::remove_file(dir.path().join("voice-nr.truth.json")).unwrap();
    assert!(
        !heterodyne(&["nr-compare", &rec, "--out", d])
            .status
            .success()
    );
    let stdout = ok(&["nr-compare", &rec, "--vfo", "145.075M:am", "--out", d]);
    assert!(stdout.contains("145075000_am"), "{stdout}");
    assert!(!stdout.contains("SINAD"), "{stdout}");
    assert!(
        dir.path()
            .join("voice-nr_145075000_am_rnnoise.wav")
            .exists()
    );
}

#[test]
fn check_measures_keyed_tones_while_they_are_on() {
    // On all the samples the pauses would count as distortion (SINAD near 0 dB).
    let dir = tempfile::tempdir().unwrap();
    let rec = sim(dir.path(), "voice-nr", "3");
    let stdout = ok(&["check", &rec, "--min-sinad", "8"]);
    assert_eq!(stdout.matches(" ok").count(), 3, "{stdout}");
}
