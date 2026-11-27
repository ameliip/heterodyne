//! ISM sensors through the executable: from the simulated file to the readings.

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
fn check_decodes_every_sensor_of_the_preset() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "ism", "--out", d]);
    let rec = dir.path().join("ism");
    let stdout = ok(&["check", rec.to_str().unwrap()]);
    for want in [
        "ism-nexus              ook     1 of 1 correct  ok",
        "ism-prologue           ook     1 of 1 correct  ok",
        "ism-rubicson           ook     1 of 1 correct  ok",
        "ism-telecomando        ook     2 of 2 correct  ok",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
}

#[test]
fn ism_prints_the_readings() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "ism", "--out", d]);
    let rec = dir.path().join("ism");
    let stdout = ok(&["ism", rec.to_str().unwrap()]);
    for want in [
        "Nexus-TH              id 23  channel 1  battery ok  21.3 °C  45 %",
        "Prologue-TH           type 9  id 213  channel 2  battery low  -5.4 °C  button",
        "Rubicson-Temperature  id 75  channel 3  battery ok  26.8 °C  CRC",
        "Generic-Remote        id 4660  command 90  tri 0Z0X01Z0ZZXX",
        "Generic-Remote        id 4660  command 165  tri 0Z0X01Z0XXZZ",
        "8 times]",
        "Transmissions 5 (read 5, unread 0), readings 5",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
}

#[test]
fn ism_shows_unread_transmissions_and_fails_without_any() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    // The center of the FLEX preset is empty: no OOK within 50 kHz. (With 300 kHz the FSK
    // signals at the channel filter edge look like OOK and are seen as unread.)
    ok(&["sim", "--preset", "flex", "--out", d]);
    let rec = dir.path().join("flex");
    let out = heterodyne(&[
        "ism",
        rec.to_str().unwrap(),
        "--channel",
        "169.6M",
        "--bw",
        "50k",
    ]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("no OOK transmission"));

    // A remote that is too slow (long pulses beyond the tolerance): no device reads it,
    // and with `--pulses` its durations are shown.
    let scenario = dir.path().join("lento.toml");
    std::fs::write(
        &scenario,
        "name = \"lento\"\nsample_rate = 250000.0\ncenter_freq = 433920000.0\n\
         duration_s = 1.0\nnoise_dbfs = -50.0\n\n[[signals]]\nlabel = \"t\"\n\
         offset_hz = 20000.0\nlevel_dbfs = -30.0\nstart_s = 0.1\n\n\
         [signals.modulation]\ntype = \"ook\"\nclock_ppm = -100000.0\n\
         pulse_extra_us = 100.0\n\n[[signals.modulation.messages]]\n\
         device = \"remote\"\nid = 4660\ncmd = 90\nrepeats = 3\n",
    )
    .unwrap();
    ok(&["sim", "--scenario", scenario.to_str().unwrap(), "--out", d]);
    let rec = dir.path().join("lento");
    let stdout = ok(&["ism", rec.to_str().unwrap(), "--pulses"]);
    assert!(
        stdout.contains("unread                75 pulses"),
        "{stdout}"
    );
    assert!(stdout.contains("unread 1"), "{stdout}");
    let stdout = ok(&["ism", rec.to_str().unwrap()]);
    assert!(!stdout.contains("pulses"), "{stdout}");
}
