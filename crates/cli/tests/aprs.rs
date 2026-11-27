//! APRS through the executable: from the simulated file to the packets.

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
fn check_decodes_every_packet_of_the_preset() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "aprs", "--out", d]);
    let rec = dir.path().join("aprs");
    let stdout = ok(&["check", rec.to_str().unwrap()]);
    for want in ["6 of 6 correct  ok", "2 of 2 correct  ok"] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
}

#[test]
fn aprs_prints_the_packets_of_one_channel() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "aprs", "--out", d]);
    let rec = dir.path().join("aprs");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&["aprs", rec, "--channel", "144.8M"]);
    for want in [
        "IW1ABC-9>APRS,WIDE1-1*,WIDE2-1  POS  12.80400, 12.33200  />  Prova Heterodyne APRS",
        "270°  45 kt  123 ft",
        "POS  49.50000, -72.75000",
        "MSG  to IW1XYZ-5: Ciao da Heterodyne  #42",
        "STATUS  Stazione di prova in ascolto",
        "IW1WX>APRS,WIDE1-1*  WX",
        "25.0 °C",
        "Packets    6",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }

    let stdout = ok(&["aprs", rec, "--channel", "144.88M"]);
    assert!(
        stdout.contains("IK2DEF-7>APRS,WIDE1-1*  POS  45.50000, 9.20000"),
        "{stdout}"
    );
    assert!(stdout.contains("Packets    2"), "{stdout}");
}

#[test]
fn aprs_fails_on_a_channel_without_packets() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "aprs", "--out", d]);
    let rec = dir.path().join("aprs");
    let out = heterodyne(&["aprs", rec.to_str().unwrap(), "--channel", "144.75M"]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("no AX.25 packet"));
}

#[test]
fn mic_e_packets_come_out_with_position_motion_and_message() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "aprs-mice", "--out", d]);
    let rec = dir.path().join("aprs-mice");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&["check", rec]);
    assert!(stdout.contains("4 of 4 correct  ok"), "{stdout}");

    let stdout = ok(&["aprs", rec, "--channel", "144.8M"]);
    for want in [
        "MIC-E  12.34567, 12.34567  />  215°  32 kt  [In Service]  Prova Mic-E",
        "MIC-E  51.50000, -0.12750  /k  0 kt  [EMERGENCY]",
        "MIC-E  -21.02750, 105.85250  />  90°  5 kt  200 ft  [Custom 3]  Sud ed est",
        "MIC-E  61.21667, -149.90000  \\O  360°  123 kt  [Off Duty]",
        "Packets    4",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
}

#[test]
fn objects_items_and_telemetry_come_out_readable() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "aprs-objects", "--out", d]);
    let rec = dir.path().join("aprs-objects");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&["check", rec]);
    assert!(stdout.contains("8 of 8 correct  ok"), "{stdout}");

    let stdout = ok(&["aprs", rec, "--channel", "144.8M"]);
    for want in [
        "OBJECT  POSTO PC  alive  12.48667, 12.43250  /o  (day 07 03:52 UTC)  Punto di coordinamento",
        "OBJECT  PROVA-1  killed  12.80400, 12.33200  />  (day 07 04:00 UTC)  Fine prova",
        "OBJECT  METEO-01  alive  WX  49.05833, -72.02917",
        "OBJECT  MEZZO-2  alive  49.50000, -72.75000  />  88°  36 kt  (day 09 23:45 UTC)",
        "ITEM  RIFUGIO  alive  12.50833, 12.20000  /-  Rifugio aperto",
        "ITEM  SOSTA  killed  12.80400, 12.33200  />  270°  45 kt  123 ft  Chiuso",
        "TELEMETRY  #5  199 0 255 73 123  01101001",
        "TELEMETRY  #491  4.9 0.3 25 0 1  00000000  Cabina",
        "Packets    8",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
}
