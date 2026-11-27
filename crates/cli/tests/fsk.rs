//! M4 modem blocks through the executable: from the simulated file to the bits.

use std::process::Command;

use heterodyne_sim::{Truth, truth_path};

/// Sync word used by the `fsk-bursts` scenario.
const SYNC: &str = "7CD215D8";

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

/// Measurement reported in the end-of-burst line: `offset`, `deviation` or `baud`.
fn measure(stdout: &str, what: &str) -> f64 {
    let line = stdout.lines().find(|l| l.contains("end after")).unwrap();
    let part = line.split([',', ':']).find(|p| p.contains(what)).unwrap();
    part.split_whitespace()
        .find_map(|word| word.parse().ok())
        .unwrap()
}

#[test]
fn check_counts_no_bit_errors_on_the_fsk_preset() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "fsk-bursts", "--out", d]);
    let rec = dir.path().join("fsk-bursts");
    let stdout = ok(&["check", rec.to_str().unwrap(), "--max-ber", "0"]);
    assert_eq!(stdout.matches("0 of 1568").count(), 3, "{stdout}");
    assert_eq!(stdout.matches(" ok").count(), 3, "{stdout}");
}

#[test]
fn check_fails_when_noise_buries_the_signals() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    let mut sc = heterodyne_sim::preset("fsk-bursts").unwrap();
    sc.noise_dbfs = Some(-20.0);
    let file = dir.path().join("noisy.toml");
    std::fs::write(&file, sc.to_toml()).unwrap();
    ok(&["sim", "--scenario", file.to_str().unwrap(), "--out", d]);
    let rec = dir.path().join("fsk-bursts");
    let out = heterodyne(&["check", rec.to_str().unwrap()]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stdout).contains("TOO MANY ERRORS"));
}

#[test]
fn fsk_finds_each_burst_its_sync_word_and_its_bits() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "fsk-bursts", "--out", d]);
    let rec = dir.path().join("fsk-bursts");
    let truth = Truth::load(&truth_path(&rec)).unwrap();

    // (frequency, baud, inverted polarity): one per scenario signal, in order.
    let channels = [
        ("465.95M", "1200", false),
        ("466.025M", "512", false),
        ("466.09M", "2400", true),
    ];
    for ((channel, baud, inverted), signal) in channels.iter().zip(&truth.scenario.signals) {
        let bits_file = dir.path().join(format!("bits-{baud}.txt"));
        let stdout = ok(&[
            "fsk",
            rec.to_str().unwrap(),
            "--channel",
            channel,
            "--baud",
            baud,
            "--sync",
            SYNC,
            "--bits",
            bits_file.to_str().unwrap(),
        ]);
        assert!(stdout.contains("Bursts     1 "), "{stdout}");
        assert!(stdout.contains("Sync       1 found"), "{stdout}");
        assert_eq!(stdout.contains("inverted polarity"), *inverted, "{stdout}");
        assert!(measure(&stdout, "offset").abs() < 150.0, "{stdout}");
        assert!(
            (measure(&stdout, "deviation") - 4500.0).abs() < 450.0,
            "{stdout}"
        );
        let baud: f64 = baud.parse().unwrap();
        assert!((measure(&stdout, "baud") - baud).abs() < 1.0, "{stdout}");

        // The 64 bits shown after the word are the first of the payload.
        let hex = heterodyne_sim::bits_to_hex(&signal.modulation.bits());
        let payload = &hex[hex.find(SYNC).unwrap() + SYNC.len()..];
        assert!(
            stdout.contains(&format!("following {}", &payload[..16])),
            "{stdout}"
        );

        // The file contains the whole transmission: sync word and payload included.
        let text = std::fs::read_to_string(&bits_file).unwrap();
        let line = text.lines().nth(1).unwrap();
        let want: String = signal.modulation.bits()[576..]
            .iter()
            .map(|b| if *b != *inverted { '1' } else { '0' })
            .collect();
        assert!(line.contains(&want), "{baud} baud: bits not found");
    }
}

#[test]
fn fsk_tolerates_a_tuning_error_and_reports_it() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "fsk-bursts", "--out", d]);
    let rec = dir.path().join("fsk-bursts");
    // Tuned 2.5 kHz high: the signal sits 2.5 kHz below the channel center.
    let stdout = ok(&[
        "fsk",
        rec.to_str().unwrap(),
        "--channel",
        "465.9525M",
        "--baud",
        "1200",
        "--bw",
        "20k",
        "--sync",
        SYNC,
    ]);
    assert!(stdout.contains("sync 7CD215D8, 0 errors;"), "{stdout}");
    let offset = measure(&stdout, "offset");
    assert!((offset + 2500.0).abs() < 150.0, "{stdout}");
}

#[test]
fn fsk_fails_on_an_empty_channel_and_outside_the_band() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "fsk-bursts", "--out", d]);
    let rec = dir.path().join("fsk-bursts");
    let run = |channel: &str| {
        let out = heterodyne(&[
            "fsk",
            rec.to_str().unwrap(),
            "--channel",
            channel,
            "--baud",
            "1200",
            "--sync",
            SYNC,
        ]);
        assert!(!out.status.success());
        String::from_utf8_lossy(&out.stderr).into_owned()
    };
    assert!(run("465.98M").contains("no FSK burst"));
    assert!(run("465.8M").contains("is outside"));
}
