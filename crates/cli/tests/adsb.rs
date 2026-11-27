//! ADS-B through the executable: from the simulated file to the messages and the aircraft.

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
fn check_finds_every_message_of_the_preset() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "adsb", "--out", d]);
    let rec = dir.path().join("adsb");
    let stdout = ok(&["check", rec.to_str().unwrap()]);
    assert!(
        stdout.contains("adsb-forte             adsb    8 of 8 correct  ok"),
        "{stdout}"
    );
    assert!(
        stdout.contains("adsb-debole            adsb    5 of 5 correct  ok"),
        "{stdout}"
    );
}

#[test]
fn adsb_prints_messages_and_aircraft() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "adsb", "--out", d]);
    let rec = dir.path().join("adsb");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&["adsb", rec, "--hex"]);
    for want in [
        "DF11  300ABC",
        "IDENT  AZA1234",
        "POS  35000 ft  CPR odd  -> 12.10070, 12.20128",
        "VEL  450 kt  track 135.0°  -1024 ft/min",
        "ALT  34975 ft  [address in parity]",
        "SQUAWK  1234",
        "[bit 60 corrected]",
        "IDENT  RYR56XK",
        "*8D300ABC",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
    assert!(
        stdout.contains(
            "300ABC  AZA1234     1234  34950 ft  450 kt    135°    -1024  12.1026, 12.2043"
        ),
        "{stdout}"
    );
    assert!(stdout.contains("Messages   13 ("), "{stdout}");

    let stdout = ok(&["adsb", rec, "--quiet"]);
    assert!(!stdout.contains("IDENT"), "{stdout}");
    assert!(stdout.contains("4CA2D1  RYR56XK"), "{stdout}");
}

#[test]
fn adsb_refuses_a_slow_recording_and_fails_without_messages() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "pocsag", "--out", d]);
    let out = heterodyne(&["adsb", dir.path().join("pocsag").to_str().unwrap()]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("2 MS/s"));

    // Only noise and a carrier at 2.4 MS/s: no message, command failed.
    let toml = dir.path().join("vuoto.toml");
    std::fs::write(
        &toml,
        "name = \"vuoto\"\nsample_rate = 2400000.0\ncenter_freq = 1090000000.0\n\
         duration_s = 0.05\nnoise_dbfs = -30.0\n\n[[signals]]\nlabel = \"cw\"\n\
         offset_hz = 300000.0\nlevel_dbfs = -20.0\n[signals.modulation]\ntype = \"carrier\"\n",
    )
    .unwrap();
    ok(&["sim", "--scenario", toml.to_str().unwrap(), "--out", d]);
    let out = heterodyne(&["adsb", dir.path().join("vuoto").to_str().unwrap()]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("no valid Mode S message"));
}
