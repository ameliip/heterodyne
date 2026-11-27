//! EDACS through the executable: from the simulated files to the frames and messages, at
//! 9600 and 4800 baud.

use std::process::Command;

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

#[test]
fn check_decodes_every_frame_and_message_of_both_presets() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();

    ok(&["sim", "--preset", "edacs", "--out", d]);
    let stdout = ok(&["check", dir.path().join("edacs").to_str().unwrap()]);
    for want in [
        "edacs-9600             edacs   7 of 7 right  ok   messages 14 of 14 right  ok",
        "edacs-9600-invertito   edacs   6 of 6 right  ok   messages 13 of 13 right  ok",
        "edacs-9600-clock       edacs   3 of 3 right  ok   messages 7 of 7 right  ok",
        "edacs-9600-debole      edacs   3 of 3 right  ok   messages 7 of 7 right  ok",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }

    ok(&["sim", "--preset", "edacs_4800", "--out", d]);
    let stdout = ok(&["check", dir.path().join("edacs_4800").to_str().unwrap()]);
    for want in [
        "edacs-4800             edacs   7 of 7 right  ok   messages 15 of 15 right  ok",
        "edacs-4800-invertito   edacs   6 of 6 right  ok   messages 13 of 13 right  ok",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
}

#[test]
fn edacs_prints_the_frames_and_messages_at_both_baud_rates() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "edacs", "--out", d]);
    let rec = dir.path().join("edacs");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&["edacs", rec, "--channel", "865.96M"]);
    for want in [
        "Channel    865.9600 MHz   width 12.5 kHz   EDACS 9600 baud",
        "A=2B10102 B=3241234 C=0850064",
        "MSG  system id  system 258  site 3  control LCN 1",
        "MSG  group voice grant  LCN 5  TG 100  caller 200",
        "Frames     7 (inverted 0), words 21 (good 21, corrected 0, unreadable 0)",
        "Messages   14 (one-word 7, two-word 7, unknown 0, incomplete 0)",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }

    let stdout = ok(&["edacs", rec, "--channel", "866.04M"]);
    assert!(
        stdout.contains("A=2920203 B=0830078 C=F0000DC  [inverted]"),
        "{stdout}"
    );
    assert!(stdout.contains("Frames     6 (inverted 6)"), "{stdout}");
    assert!(stdout.contains("MSG  system id  system 515"), "{stdout}");
    assert!(stdout.contains("[inverted]"), "{stdout}");

    ok(&["sim", "--preset", "edacs_4800", "--out", d]);
    let rec = dir.path().join("edacs_4800");
    let stdout = ok(&[
        "edacs",
        rec.to_str().unwrap(),
        "--channel",
        "865.97M",
        "--baud",
        "4800",
    ]);
    assert!(
        stdout.contains("Channel    865.9700 MHz   width 7.5 kHz   EDACS 4800 baud"),
        "{stdout}"
    );
    assert!(stdout.contains("MSG  system id  system 1286"), "{stdout}");
    assert!(stdout.contains("Frames     7 (inverted 0)"), "{stdout}");
    assert!(
        stdout.contains("Messages   15 (one-word 9, two-word 6, unknown 0, incomplete 0)"),
        "{stdout}"
    );
}

#[test]
fn edacs_raw_shows_the_ccw_words() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "edacs", "--out", d]);
    let rec = dir.path().join("edacs");
    let stdout = ok(&[
        "edacs",
        rec.to_str().unwrap(),
        "--channel",
        "865.96M",
        "--raw",
    ]);
    assert!(
        stdout.contains("MSG  system id  system 258  site 3  control LCN 1  [2B10102]"),
        "{stdout}"
    );
    // The group grant spans two frames: both words are shown.
    assert!(stdout.contains("caller 200  [0850064 F0000C8]"), "{stdout}");
}

#[test]
fn edacs_accepts_an_explicit_bandwidth_and_polarity() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "edacs", "--out", d]);
    let rec = dir.path().join("edacs");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&[
        "edacs",
        rec,
        "--channel",
        "866.04M",
        "--bw",
        "12.5k",
        "--polarity",
        "inverted",
    ]);
    assert!(stdout.contains("[inverted]"), "{stdout}");
    assert!(stdout.contains("Frames     6 (inverted 6)"), "{stdout}");
    assert!(stdout.contains("MSG  system id"), "{stdout}");

    let out = heterodyne(&["edacs", rec, "--channel", "866.04M", "--polarity", "normal"]);
    assert!(!out.status.success());
    assert!(
        String::from_utf8_lossy(&out.stderr).contains("requested polarity"),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
}

#[test]
fn edacs_follows_analog_calls_from_the_lcn_table() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "edacs-trunk", "--out", d]);
    let rec = dir.path().join("edacs-trunk");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&[
        "edacs",
        rec,
        "--channel",
        "865.925M",
        "--freq",
        "866M",
        "--lcn-map",
        "1=866.025M,2=866.0375M,3=866.05M,4=866.0625M",
        "--follow",
    ]);
    for want in [
        "Table      1=866.0250, 2=866.0375, 3=866.0500, 4=866.0625",
        "FOLLOW  LCN 1  866.0250 MHz  TG 100  NFM",
        "FOLLOW  LCN 2  866.0375 MHz  TG 200  NFM",
        "FOLLOW  LCN 3  866.0500 MHz  TG 300  PROVOICE",
        "FOLLOW  LCN 4  866.0625 MHz  TG 400  NFM",
        "Tracking   4 followed, 4 released, 0 unmapped, 0 without audio",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
    let levels: Vec<f64> = stdout
        .lines()
        .filter(|line| line.starts_with("Audio"))
        .map(|line| {
            line.split("RMS ")
                .nth(1)
                .unwrap()
                .trim()
                .parse::<f64>()
                .unwrap()
        })
        .collect();
    assert_eq!(levels.len(), 4, "{stdout}");
    assert!(levels.iter().all(|rms| *rms > 0.15), "{stdout}");
}

#[test]
fn edacs_follow_writes_the_decoded_provoice_audio() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "edacs-trunk", "--out", d]);
    let rec = dir.path().join("edacs-trunk");
    let rec = rec.to_str().unwrap();
    let wav = dir.path().join("wav");
    let stdout = ok(&[
        "edacs",
        rec,
        "--channel",
        "865.925M",
        "--freq",
        "866M",
        "--lcn-map",
        "1=866.025M,2=866.0375M,3=866.05M,4=866.0625M",
        "--follow",
        "--wav",
        wav.to_str().unwrap(),
    ]);
    assert!(stdout.contains("Audio      LCN 3"), "{stdout}");
    let path = wav.join("edacs_lcn3_3.wav");
    let (rate, samples) = heterodyne_core::wav::read_wav(&path).unwrap();
    assert_eq!(rate, 8000);
    assert!(samples.len() > 1_000, "{} samples", samples.len());
    assert!(samples.iter().any(|sample| sample.abs() > 0.1));
}

#[test]
fn edacs_follow_reports_channels_missing_from_the_table() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "edacs-trunk", "--out", d]);
    let rec = dir.path().join("edacs-trunk");
    let rec = rec.to_str().unwrap();

    let out = heterodyne(&[
        "edacs",
        rec,
        "--channel",
        "865.925M",
        "--freq",
        "866M",
        "--follow",
    ]);
    assert!(!out.status.success());
    assert!(
        String::from_utf8_lossy(&out.stderr).contains("needs --lcn-map"),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );

    let stdout = ok(&[
        "edacs",
        rec,
        "--channel",
        "865.925M",
        "--freq",
        "866M",
        "--lcn-map",
        "1=866.025M,2=866.0375M",
        "--follow",
    ]);
    assert!(stdout.contains("UNMAPPED  LCN 3"), "{stdout}");
    assert!(stdout.contains("UNMAPPED  LCN 4"), "{stdout}");
    assert!(
        stdout.contains("Tracking   2 followed, 4 released, 2 unmapped, 0 without audio"),
        "{stdout}"
    );
}

#[test]
fn edacs_fails_on_a_channel_without_edacs() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "edacs", "--out", d]);
    let rec = dir.path().join("edacs");
    let out = heterodyne(&["edacs", rec.to_str().unwrap(), "--channel", "866.06M"]);
    assert!(!out.status.success());
    assert!(
        String::from_utf8_lossy(&out.stderr).contains("no EDACS frame"),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
}
