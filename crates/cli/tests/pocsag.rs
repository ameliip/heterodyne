//! POCSAG through the executable: from the simulated file to the messages.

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
    ok(&["sim", "--preset", "pocsag", "--out", d]);
    let rec = dir.path().join("pocsag");
    let stdout = ok(&["check", rec.to_str().unwrap()]);
    for want in [
        "4 of 4 correct  ok",
        "2 of 2 correct  ok",
        "3 of 3 correct  ok",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
}

#[test]
fn pocsag_prints_the_messages_of_one_channel_at_every_speed() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "pocsag", "--out", d]);
    let rec = dir.path().join("pocsag");
    let rec = rec.to_str().unwrap();

    // Without --baud it tries all three rates: only the right one answers.
    let stdout = ok(&["pocsag", rec, "--channel", "465.96M"]);
    assert!(
        stdout.contains("1200  RIC 1234567  F3  ALPHA  Prova Heterodyne: POCSAG 1200"),
        "{stdout}"
    );
    assert!(
        stdout.contains("RIC     200  F0  NUM   0612-345 678"),
        "{stdout}"
    );
    assert!(stdout.contains("RIC 2097151  F1  TONE"), "{stdout}");
    assert!(stdout.contains("1200 baud  batches 6"), "{stdout}");
    assert!(stdout.contains(" 512 baud  batches 0"), "{stdout}");

    let stdout = ok(&["pocsag", rec, "--channel", "466.085M", "--baud", "2400"]);
    assert_eq!(stdout.matches("ALPHA").count(), 3, "{stdout}");
    assert!(
        stdout.contains("RIC      32  F2  ALPHA  Tre, funzione 2"),
        "{stdout}"
    );

    // Forced reading: the alphanumeric message read as numeric is no longer the text.
    let stdout = ok(&[
        "pocsag",
        rec,
        "--channel",
        "466.03M",
        "--baud",
        "512",
        "--mode",
        "numeric",
    ]);
    assert!(
        stdout.contains("512  RIC      77  F0  NUM   112"),
        "{stdout}"
    );
    assert!(!stdout.contains("Weak signal"), "{stdout}");
}

#[test]
fn pocsag_fails_on_a_channel_without_pocsag() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "pocsag", "--out", d]);
    let rec = dir.path().join("pocsag");
    let out = heterodyne(&["pocsag", rec.to_str().unwrap(), "--channel", "466.06M"]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("no POCSAG batch"));
}
