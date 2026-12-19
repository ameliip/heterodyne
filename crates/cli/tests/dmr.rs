//! DMR through the executable: from the simulated file to the bursts.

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
fn check_reads_every_burst_of_the_preset() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "dmr", "--out", d]);
    let rec = dir.path().join("dmr");
    let stdout = ok(&["check", rec.to_str().unwrap()]);
    for want in [
        "dmr-bs                 dmr     30 of 30 right, calls 1 of 1, SLC ok  ok",
        "dmr-ms                 dmr     9 of 9 right, calls 1 of 1, SLC -  ok",
        "dmr-dm                 dmr     8 of 8 right, calls 1 of 1, SLC -  ok",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
}

#[test]
fn dmr_prints_bursts_and_summary() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "dmr", "--out", d]);
    let rec = dir.path().join("dmr");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&["dmr", rec, "--channel", "430.3875M"]);
    for want in [
        "Polarity   normal (chosen from the slot types)",
        "Level 2    calls 1, CSBK 3, Short LC 1;",
        "group 100 from 22 [LC header]",
        "Con+ voice channel grant group  to 100 from 22  LCN 1 TS 1",
        "SLC C_SYS_Parms: Small  network 3 site 5",
        "Burst      30: data 18 (bad slot type 0, 0 bits corrected), voice 2",
        "Voice      36 frames (0 bits corrected), 0 encrypted",
        "Stations   BS 30",
        "CC  1      IDLE 13, CSBK 3, TLC 1, VLC 1",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
    // Without --sync there are no per-burst lines.
    assert!(!stdout.contains(" sync "), "{stdout}");

    let stdout = ok(&["dmr", rec, "--channel", "430.625M", "--sync"]);
    let lines: Vec<&str> = stdout
        .lines()
        .filter(|l| l.contains(" s  MS ") && (l.contains(" data  sync") || l.contains(" voice  ")))
        .collect();
    assert_eq!(lines.len(), 9, "{stdout}");
    assert!(
        lines[1].contains("data  sync 0") && lines[1].ends_with("VLC   private to 2017 from 3002")
    );
    assert!(lines[2].contains("voice  sync 0"));
    assert!(
        lines[2].contains("3 frames, 0 bits corrected"),
        "{}",
        lines[2]
    );
    assert!(lines[3].contains("B  EMB CC 13 LCSS 1"));
    assert!(lines[6].contains("embedded LC: private to 2017 from 3002"));
    assert!(lines[8].ends_with("TLC   private to 2017 from 3002"));
    assert!(lines[1].contains(" Hz  off "));
    assert!(
        stdout.contains("CALL  CC 13  private to 2017 from 3002"),
        "{stdout}"
    );

    // Forced and wrong polarity: the data turn into voice, and the voice into data with the
    // slot type that does not check out.
    let stdout = ok(&["dmr", rec, "--channel", "430.55M", "--polarity", "inverted"]);
    assert!(stdout.contains("Polarity   inverted (forced)"), "{stdout}");
    assert!(
        stdout.contains("Burst      3: data 1 (bad slot type 1, 0 bits corrected), voice 2"),
        "{stdout}"
    );
}

#[test]
fn dmr_wav_reports_the_signalling_only_state_without_writing_files() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "dmr", "--out", d]);
    let rec = dir.path().join("dmr");
    let wav_dir = dir.path().join("voice");
    let stdout = ok(&[
        "dmr",
        rec.to_str().unwrap(),
        "--channel",
        "430.3875M",
        "--wav",
        wav_dir.to_str().unwrap(),
    ]);
    assert!(
        stdout.contains("codec not enabled (signalling only)"),
        "{stdout}"
    );
    assert!(stdout.contains("no WAV written"), "{stdout}");
    assert!(stdout.contains("Voice      36 frames"), "{stdout}");
    assert!(
        !wav_dir.exists()
            || std::fs::read_dir(&wav_dir)
                .map(|mut d| d.next().is_none())
                .unwrap_or(true),
        "no WAV file expected without a vocoder"
    );
}

#[test]
fn dmr_fails_on_a_channel_without_dmr_and_on_bad_options() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "dmr", "--out", d]);
    let rec = dir.path().join("dmr");
    let rec = rec.to_str().unwrap();
    // Without --channel the centre of the recording is used, which is empty here.
    let out = heterodyne(&["dmr", rec]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("no DMR sync on 430.5000 MHz"));
    let out = heterodyne(&["dmr", rec, "--polarity", "boh"]);
    assert!(String::from_utf8_lossy(&out.stderr).contains("invalid polarity"));
}
