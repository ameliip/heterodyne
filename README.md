# Heterodyne SDR

**Heterodyne** is a receive-only software-defined radio receiver written from scratch in Rust:
spectrum and waterfall, a polyphase channelizer with multiple VFOs, analog and digital
demodulation, and a set of protocol decoders (TETRA, DMR, EDACS, POCSAG, ADS-B, ACARS, APRS,
FLEX, RDS, ISM). It ships as a headless CLI (`heterodyne`) and a GPUI desktop app.

> **Work in progress.** APIs, CLI flags, configuration and decoded output still change without
> notice. Expect rough edges and missing features

## Building

```bash
cargo build --release -p heterodyne-cli   # headless CLI
cargo build --release -p heterodyne-app   # desktop GUI (heavy)
```

CLI reference: [docs/cli.md](docs/cli.md). Packaging, installer, release procedure and
unsigned-build notes: [RELEASING.md](RELEASING.md).

```bash
cargo fmt --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test
cargo test -p heterodyne-app -q
```

## User data

Settings, logs and recordings are stored per user, not next to the executable:

- macOS: settings and recordings in `~/Library/Application Support/Heterodyne/`, logs in
  `~/Library/Logs/Heterodyne/`.
- Windows: settings and logs in `%APPDATA%\Heterodyne\`, recordings in
  `%LOCALAPPDATA%\Heterodyne\recordings\`.

Older files next to the executable are migrated automatically. Automatic update checks only
notify the user and can be disabled from the top bar or in the `[update]` section of
`heterodyne.toml`.

## License

MIT — see [LICENSE](LICENSE).

Copyright (c) 2026 Heterodyne SDR Contributors.

### Third-party material: ETSI TETRA codec

Some files are derived from the TETRA speech codec reference software published by ETSI
with EN 300 395-2 (C sources, `.tab` tables and the output of the reference `scoder` and
`ccoder` programs):

- `crates/decoders/src/tetra/voice.rs`: a translation of the ACELP decoder
- `crates/decoders/src/tetra/voice_tables.rs`, `tch_tables.rs`, `crates/sim/src/tch_tables.rs`:
  tables generated from the reference `.tab` files
- `crates/decoders/src/tetra/voice_vectors.rs`, `tch_vectors.rs`, `crates/sim/src/voice_frames.rs`:
  test vectors and frames produced with the reference programs

That material remains © ETSI and is **not** covered by the MIT license above; its use is
subject to ETSI's terms for the reference software. Everything else in the repository is MIT.
