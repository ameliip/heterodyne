//! FLEX through the executable: from the simulated file to the messages.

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
    ok(&["sim", "--preset", "flex", "--out", d]);
    let rec = dir.path().join("flex");
    let stdout = ok(&["check", rec.to_str().unwrap()]);
    for want in [
        "flex-1600              flex    5 of 5 correct  ok",
        "flex-3200-4            flex    3 of 3 correct  ok",
        "flex-6400              flex    4 of 4 correct  ok",
        "flex-3200-2            flex    3 of 3 correct  ok",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }
}

#[test]
fn flex_prints_the_pages_of_each_mode() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "flex", "--out", d]);
    let rec = dir.path().join("flex");
    let rec = rec.to_str().unwrap();

    let stdout = ok(&["flex", rec, "--channel", "169.65M"]);
    for want in [
        "1600/2  03.010A  CAP    1234567  ALFK  Prova Heterodyne: FLEX 1600",
        "CAP        200  NUM   0612-345 678",
        "CAP         77  TONE",
        "CAP       4242  SHORT  911",
        "CAP  123456789  ALFK  Capcode lungo  [long capcode]",
        "Frames     1 (FIW unreadable 0), words 88 (corrected 0, unreadable 0), pages 5",
    ] {
        assert!(stdout.contains(want), "{want}\n{stdout}");
    }

    let stdout = ok(&["flex", rec, "--channel", "169.55M"]);
    assert!(
        stdout.contains("3200/4  07.127C  CAP    1000002  ALFK  Fase C a quattro livelli"),
        "{stdout}"
    );

    let stdout = ok(&["flex", rec, "--channel", "169.70M"]);
    assert!(
        stdout.contains("6400/4  00.000D  CAP 2500000000  NUM   4444 5555  [long capcode]"),
        "{stdout}"
    );

    // Two frames, the second across the cycle wrap (14.127 then 00.000).
    let stdout = ok(&["flex", rec, "--channel", "169.50M"]);
    assert!(
        stdout.contains("3200/2  00.000A  CAP          1  ALFK  Seconda trama"),
        "{stdout}"
    );
    assert!(
        stdout.contains("3200/2  00.000C  CAP       9999  ALFK  Fase C"),
        "{stdout}"
    );
    assert!(stdout.contains("Frames     2"), "{stdout}");
}

#[test]
fn flex_fails_on_a_channel_without_flex() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    ok(&["sim", "--preset", "flex", "--out", d]);
    let rec = dir.path().join("flex");
    let out = heterodyne(&["flex", rec.to_str().unwrap(), "--channel", "169.6M"]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("no FLEX frame"));
}
