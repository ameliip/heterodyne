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
fn dmr_wav_writes_the_native_ambe_voice_of_each_call() {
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
        stdout.contains(&format!("Audio      1 calls in {}", wav_dir.display())),
        "{stdout}"
    );
    assert!(stdout.contains("Voice      36 frames"), "{stdout}");
    let (rate, samples) = heterodyne_core::wav::read_wav(&wav_dir.join("call_1.wav")).unwrap();
    assert_eq!(rate, 8_000);
    assert_eq!(samples.len(), 36 * 160);
    assert!(samples.iter().all(|s| s.is_finite()));
}

#[test]
fn dmr_learn_discovers_a_traffic_channel_and_accepts_an_explicit_table() {
    let dir = tempfile::tempdir().unwrap();
    let scenario = r#"
name = "dmr-learn"
sample_rate = 300000.0
center_freq = 450500000.0
duration_s = 1.2
seed = 47
noise_dbfs = -50.0

[[signals]]
label = "dmr-cc"
offset_hz = -75000.0
level_dbfs = -35.0
start_s = 0.05

[signals.modulation]
type = "dmr"
station = "bs"
color_code = 1
slot1 = ["csbk=tvg,100,22,1,1"]
slot2 = ["idle"]
short_lc = "sys"
net = 7
site = 2

[[signals]]
label = "dmr-traffic"
offset_hz = 75000.0
level_dbfs = -35.0
start_s = 0.2

[signals.modulation]
type = "dmr"
station = "bs"
color_code = 1
slot1 = ["voice=100,22", "voice=100,22", "voice=100,22"]
slot2 = ["idle"]
"#;
    let scenario_path = dir.path().join("learn.toml");
    std::fs::write(&scenario_path, scenario).unwrap();
    let out_dir = dir.path().join("rec");
    ok(&[
        "sim",
        "--scenario",
        scenario_path.to_str().unwrap(),
        "--out",
        out_dir.to_str().unwrap(),
    ]);
    let rec = dir.path().join("rec").join("dmr-learn");
    let wav_dir = dir.path().join("voice");
    let stdout = ok(&[
        "dmr",
        rec.to_str().unwrap(),
        "--channel",
        "450.425M",
        "--table",
        "2=450.5000",
        "--learn",
        "--wav",
        wav_dir.to_str().unwrap(),
    ]);
    assert!(stdout.contains("Table      2=450.5000"), "{stdout}");
    let learned = stdout
        .lines()
        .find(|line| line.starts_with("Learned"))
        .unwrap_or_else(|| panic!("no learned channel in output:\n{stdout}"));
    assert!(learned.contains("CH 1"), "{learned}");
    let mhz: f64 = learned
        .split_whitespace()
        .nth_back(1)
        .unwrap()
        .parse()
        .unwrap();
    assert!((mhz - 450.575).abs() < 0.005, "{learned}");
    assert!(stdout.contains("Traffic    "), "{stdout}");
    assert!(stdout.contains("Audio      "), "{stdout}");
    let (rate, samples) = heterodyne_core::wav::read_wav(&wav_dir.join("call_1.wav")).unwrap();
    assert_eq!(rate, 8_000);
    assert!(!samples.is_empty());
    assert!(samples.iter().all(|s| s.is_finite()));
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
