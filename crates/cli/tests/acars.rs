//! ACARS through the executable: from the simulated file to the messages.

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
fn check_decodes_every_message_of_the_preset() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "acars", "--out", d]);
    let rec = dir.path().join("acars");
    let stdout = ok(&["check", rec.to_str().unwrap()]);
    for want in [
        "5 of 5 right  ok  [corrected 1",
        "2 of 2 right  ok",
        "6 of 6 right  ok",
        "4 of 4 right  ok",
        "7 of 7 right  ok",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
}

#[test]
fn acars_prints_the_messages_of_two_channels() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "acars", "--out", d]);
    let rec = dir.path().join("acars");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&["acars", rec, "--channel", "131.525M,131.725M"]);
    // Without the third channel neither its messages nor its content appear.
    assert!(!stdout.contains("OE-AAA"), "{stdout}");
    for want in [
        "131.525 MHz",
        "I-AAAA   AZ0123  A>T  M2  H1  1  ack !  M01A  #DFB/PROVA HETERODYNE ACARS",
        "I-AAAA   -       T>A  M2  SA  A  ack 1  0EV1234567V",
        "I-AAAA   -       A>T  M2  Q0  2  ack !",
        "M02A  3N01 POSRPT\\n/POS N12123E012345  [ETB]",
        "UN BIT SBAGLIATO DA CORREGGERE  [1 bit corrected]",
        "131.725 MHz",
        "EI-XYZ   -       A>T  M2  _d  5  ack !",
        "EI-XYZ   FR1234  A>T  M2  H1  6  ack !  M04B  SEGNALE DEBOLE",
        "131.525 MHz  messages 5",
        "131.725 MHz  messages 2",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
}

#[test]
fn acars_prints_the_content_of_positions_and_oooi() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "acars", "--out", d]);
    let rec = dir.path().join("acars");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&["acars", rec, "--channel", "131.525M,131.675M"]);
    for want in [
        "OE-AAA   OS0123  A>T  M2  Q1  1  ack !  M10A  ZZZZ05420554063006410123YYYY",
        "-> OOOI  ZZZZ>YYYY  OUT 05:42  OFF 05:54  ON 06:30  IN 06:41",
        "-> POS  12.2050 N  12.5750 E  35000 ft  ZZZZ>YYYY  10:54  ETA 11:30",
        "-> OOOI  ZZZZ>YYYY  OFF 10:54  ETA 11:30",
        "-> OOOI  ?>YYYY  ETA 14:15",
        "M02A  3N01 POSRPT\\n/POS N12123E012345  [ETB]",
        "-> POS  12.1230 N  12.3450 E",
        "131.675 MHz  messages 6",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
    // A message with no content to read has no `->` row.
    let h1 = stdout
        .lines()
        .position(|l| l.contains("#DFB/PROVA HETERODYNE ACARS"))
        .unwrap();
    assert!(
        !stdout.lines().nth(h1 + 1).unwrap().contains("->"),
        "{stdout}"
    );
}

#[test]
fn acars_prints_the_arinc_702_positions_of_h1() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "acars", "--out", d]);
    let rec = dir.path().join("acars");
    let stdout = ok(&["acars", rec.to_str().unwrap(), "--channel", "131.575M"]);
    for want in [
        "N00000   WN0123  A>T  M2  H1  1  ack !  M20A  POSN43312W123174,",
        "-> POS  43.5200 N  123.2900 W  37000 ft  21:57:54",
        // After the `#M1B` prefix.
        "-> POS  37.8883 N  96.7933 W  33000 ft  18:52:12",
        // 21 fields: with the route and the ETA at the arrival.
        "-> POS  41.2783 N  82.5650 W  19100 ft  KCLE>KMDW  12:31:09  ETA 13:10:33",
        // After the `/HDQDLUA.` header.
        "-> POS  33.3750 N  79.7133 W  34000 ft  23:29:33",
        "131.575 MHz  messages 4",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
    assert_eq!(stdout.matches("-> POS").count(), 4, "{stdout}");
}

#[test]
fn acars_joins_the_blocks_of_a_multi_block_message() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "acars", "--out", d]);
    let rec = dir.path().join("acars");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&["acars", rec, "--channel", "131.550M"]);
    for want in [
        // Three blocks in one message: the CRC is on the whole text and only now it matches.
        "M30A  POSN41167W082339,AYYLE,",
        "ILS 31R.HILLS:F:EON8E85  [3 blocks]",
        "-> POS  41.2783 N  82.5650 W  19100 ft  KCLE>KMDW  12:31:09  ETA 13:10:33",
        // Split in the middle of `/ALT +15608`: joined, the altitude is there.
        "ETA 0410  [2 blocks]",
        "-> POS  29.3950 N  95.1330 W  15608 ft  KIAH>MMGL  ETA 04:10",
        // It skips letter B: out of sequence, the two blocks come out as they are.
        "M32A  PRIMO BLOCCO  [ETB]",
        "M32C  TERZO BLOCCO",
        "131.550 MHz  messages 4   (joined 2 from 5 blocks, ",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
    assert_eq!(stdout.matches("-> POS").count(), 2, "{stdout}");
    // The joined blocks do not come out alone either.
    assert!(!stdout.contains("M30B"), "{stdout}");
    assert!(!stdout.contains("M31B"), "{stdout}");
}

#[test]
fn acars_no_reassembly_prints_every_block() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "acars", "--out", d]);
    let rec = dir.path().join("acars");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&["acars", rec, "--channel", "131.550M", "--no-reassembly"]);
    for want in [
        "M30B  KMDW,31R,",
        "M30C  DW(31R)",
        "M31B  08/MCH 558",
        "131.550 MHz  messages 7   (syncs 7",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
    // The first block of label 80 alone has no altitude.
    assert!(
        stdout.contains("-> POS  29.3950 N  95.1330 W  KIAH>MMGL\n"),
        "{stdout}"
    );
    assert!(!stdout.contains("blocks]"), "{stdout}");
}

#[test]
fn acars_lone_etb_block_comes_out_as_before() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "acars", "--out", d]);
    let rec = dir.path().join("acars");
    let rec = rec.to_str().unwrap();

    let with = ok(&["acars", rec, "--channel", "131.525M"]);
    let without = ok(&["acars", rec, "--channel", "131.525M", "--no-reassembly"]);
    // The same text: an ETB block without a follow-up comes out only at the end, so it can
    // change the order of the rows, not the rows.
    let sorted = |text: &str| {
        let mut lines: Vec<_> = text.lines().map(str::to_string).collect();
        lines.sort();
        lines
    };
    assert_eq!(sorted(&with), sorted(&without));
    assert!(
        with.contains("M02A  3N01 POSRPT\\n/POS N12123E012345  [ETB]"),
        "{with}"
    );
    assert!(with.contains("-> POS  12.1230 N  12.3450 E"), "{with}");
}

#[test]
fn acars_fails_on_a_silent_channel() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "acars", "--out", d]);
    let rec = dir.path().join("acars");
    let out = heterodyne(&["acars", rec.to_str().unwrap(), "--channel", "131.625M"]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("no ACARS message"));
}
