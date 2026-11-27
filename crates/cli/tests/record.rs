//! Recording from a source: from a fake rtl_tcp server and from files, through the executable.

use std::io::{Read, Write};
use std::net::TcpListener;
use std::process::Command;

use heterodyne_core::sigmf::{DataType, Reader};

fn heterodyne(args: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_heterodyne"))
        .args(args)
        .output()
        .unwrap()
}

/// Fake rtl_tcp that streams a byte ramp non-stop and collects the commands received.
fn fake_rtl_tcp() -> (String, std::thread::JoinHandle<Vec<(u8, u32)>>) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap().to_string();
    let handle = std::thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        let mut header = b"RTL0".to_vec();
        header.extend_from_slice(&5u32.to_be_bytes());
        header.extend_from_slice(&29u32.to_be_bytes());
        stream.write_all(&header).unwrap();

        let mut reader = stream.try_clone().unwrap();
        let commands = std::thread::spawn(move || {
            let mut commands = Vec::new();
            let mut packet = [0u8; 5];
            while reader.read_exact(&mut packet).is_ok() {
                let param = u32::from_be_bytes([packet[1], packet[2], packet[3], packet[4]]);
                commands.push((packet[0], param));
            }
            commands
        });
        // Byte ramp at the rate of a 250 kS/s receiver (500 kB/s).
        let ramp: Vec<u8> = (0..8192usize).map(|i| (i % 256) as u8).collect();
        let started = std::time::Instant::now();
        let mut sent = 0u64;
        while stream.write_all(&ramp).is_ok() {
            sent += ramp.len() as u64;
            let due = started + std::time::Duration::from_secs_f64(sent as f64 / 500_000.0);
            std::thread::sleep(due.saturating_duration_since(std::time::Instant::now()));
        }
        commands.join().unwrap()
    });
    (addr, handle)
}

#[test]
fn records_from_rtl_tcp_into_sigmf() {
    let (addr, server) = fake_rtl_tcp();
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("sub").join("fm");
    let out = heterodyne(&[
        "record",
        &format!("rtl_tcp://{addr}"),
        "--freq",
        "100.5M",
        "--rate",
        "250k",
        "--gain",
        "28",
        "--ppm",
        "-3",
        "--duration",
        "0.2",
        "--out",
        base.to_str().unwrap(),
    ]);
    let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
    assert!(
        out.status.success(),
        "{stdout}\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(stdout.contains("100.500000 MHz"), "{stdout}");
    assert!(stdout.contains("Dropped    0 samples"), "{stdout}");

    let commands = server.join().unwrap();
    assert_eq!(
        commands,
        vec![
            (0x02, 250_000),
            (0x01, 100_500_000),
            (0x05, (-3i32) as u32),
            (0x08, 0),
            (0x03, 1),
            (0x04, 280),
        ]
    );

    let mut reader = Reader::open(&base).unwrap();
    assert_eq!(reader.datatype(), DataType::Cu8);
    assert_eq!(reader.sample_rate(), 250_000.0);
    assert_eq!(reader.meta().center_freq(), Some(100.5e6));
    assert_eq!(reader.total_samples(), 50_000);
    // The bytes pass through unchanged: the file contains the transmitted ramp.
    let raw = std::fs::read(base.with_extension("sigmf-data")).unwrap();
    assert!(raw.windows(2).all(|w| w[1] == w[0].wrapping_add(1)));
    assert_eq!(raw[0] % 2, 0, "starts from an I sample");
    assert_eq!(reader.read_all().unwrap().len(), 50_000);
}

#[test]
fn copies_part_of_a_recording_and_needs_a_frequency_for_receivers() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().to_str().unwrap();
    assert!(
        heterodyne(&[
            "sim",
            "--preset",
            "three-nfm",
            "--duration",
            "4",
            "--out",
            d
        ])
        .status
        .success()
    );
    let copy = dir.path().join("copy");
    let out = heterodyne(&[
        "record",
        dir.path().join("three-nfm").to_str().unwrap(),
        "--duration",
        "0.5",
        "--datatype",
        "cf32_le",
        "--out",
        copy.to_str().unwrap(),
    ]);
    assert!(out.status.success());
    let reader = Reader::open(&copy).unwrap();
    assert_eq!(reader.total_samples(), 125_000);
    assert_eq!(reader.meta().center_freq(), Some(145.5e6));

    let out = heterodyne(&["record", "rtl_tcp://127.0.0.1:1", "--out", d]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("--freq"));
}
