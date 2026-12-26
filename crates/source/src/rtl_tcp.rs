//! `rtl_tcp` source: an RTL-SDR served on the network by the librtlsdr program.
//!
//! Protocol: on connection the server sends 12 bytes (`RTL0`, tuner type, number of
//! gains), then a continuous stream of `cu8` samples. Commands go the other way, 5 bytes
//! each: a code and a 32-bit big-endian parameter.
//!
//! A dedicated thread drains the socket, frames the stream in blocks and releases them at the
//! nominal sample pace: `rtl_tcp` sends large bursts (librtlsdr's asynchronous buffers), and
//! letting them through unchanged makes the waterfall and the audio jerk, worse the lower the
//! sample rate. If the consumer falls behind, queued blocks are discarded and counted instead
//! of letting the delay grow. Losses upstream (inside `rtl_tcp` or on the USB) are not visible
//! from here: they are recognised because the measured sample pace drops below the nominal one.

use std::io::{ErrorKind, Read, Write};
use std::net::{Shutdown, TcpStream, ToSocketAddrs};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use heterodyne_core::Cf32;

use crate::queue::{ChunkReceiver, ChunkSender, chunk_queue};
use crate::{DEFAULT_FREQ_RANGE_HZ, Error, FULL_FREQ_RANGE_HZ, Gain, Result, Source, SourceInfo};

/// Address on which `rtl_tcp` listens unless told otherwise.
pub const DEFAULT_ADDR: &str = "127.0.0.1:1234";
/// Sample rate used when none is given.
pub const DEFAULT_SAMPLE_RATE: f64 = 2_400_000.0;

/// Sample rates offered for an RTL-SDR in the interface, in S/s and in ascending order. All are
/// accepted by [`check_sample_rate`].
pub const SAMPLE_RATES: [f64; 10] = [
    250_000.0,
    1_024_000.0,
    1_400_000.0,
    1_800_000.0,
    1_920_000.0,
    2_048_000.0,
    2_400_000.0,
    2_560_000.0,
    2_880_000.0,
    3_200_000.0,
];

/// Highest sample rate at which an RTL-SDR usually delivers every sample: above it USB
/// losses are common.
pub const MAX_STABLE_SAMPLE_RATE: f64 = 2_560_000.0;

/// True for a sample rate above [`MAX_STABLE_SAMPLE_RATE`], where samples may be lost.
pub fn is_unstable_sample_rate(rate: f64) -> bool {
    rate > MAX_STABLE_SAMPLE_RATE
}

/// R820T tuner gains in dB, as `rtl_test` lists them. They are needed only with
/// `rtl_tcp`, which reports nothing but the length of the scale.
pub const R820T_GAINS_DB: [f64; 29] = [
    0.0, 0.9, 1.4, 2.7, 3.7, 7.7, 8.7, 12.5, 14.4, 15.7, 16.6, 19.7, 20.7, 22.9, 25.4, 28.0, 29.7,
    32.8, 33.8, 36.4, 37.2, 38.6, 40.2, 42.1, 43.4, 43.9, 44.5, 48.0, 49.6,
];
/// Tuning range of the R820T, in Hz.
pub const R820T_RANGE_HZ: (f64, f64) = (24e6, 1766e6);

/// Blocks released per second: one per spectrum row of the engine.
const READS_PER_SECOND: f64 = 40.0;
/// Bytes read from the socket at a time, before framing them into blocks.
const TCP_READ_BYTES: usize = 32_768;
/// How much signal may stay queued before discarding starts.
const QUEUE_SECONDS: f64 = 0.75;

/// Bytes per block at `sample_rate`: 1/40 s of signal, a whole number of I/Q samples.
fn chunk_bytes(sample_rate: f64) -> usize {
    let samples = (sample_rate / READS_PER_SECOND).round().max(1.0) as usize;
    samples * 2
}

/// Settings shared with the reader thread: they follow the commands sent to the server.
struct ReaderState {
    rate_bits: AtomicU64,
    chunk_bytes: AtomicUsize,
    generation: AtomicU64,
}

impl ReaderState {
    fn new(rate: f64) -> Self {
        ReaderState {
            rate_bits: AtomicU64::new(rate.to_bits()),
            chunk_bytes: AtomicUsize::new(chunk_bytes(rate)),
            generation: AtomicU64::new(0),
        }
    }

    fn rate(&self) -> f64 {
        f64::from_bits(self.rate_bits.load(Ordering::Relaxed))
    }

    fn generation(&self) -> u64 {
        self.generation.load(Ordering::Relaxed)
    }

    /// Applies a new sample rate and makes the reader drop what it buffered for the old one.
    fn set_sample_rate(&self, rate: f64) {
        self.rate_bits.store(rate.to_bits(), Ordering::Relaxed);
        self.chunk_bytes.store(chunk_bytes(rate), Ordering::Relaxed);
        self.generation.fetch_add(1, Ordering::Relaxed);
    }

    /// Makes the reader drop what it buffered for the previous frequency.
    fn invalidate(&self) {
        self.generation.fetch_add(1, Ordering::Relaxed);
    }
}
/// Initial time in which everything that arrives is discarded: the server starts with its
/// own settings (2.048 MS/s, 100 MHz) and applies ours one command at a time. A
/// conservative value, not measured.
const SETTLE: Duration = Duration::from_millis(750);
const CONNECT_TIMEOUT: Duration = Duration::from_secs(3);
/// Receiver silence beyond which the read fails.
const STALL_TIMEOUT: Duration = Duration::from_secs(5);

const CMD_FREQ: u8 = 0x01;
const CMD_SAMPLE_RATE: u8 = 0x02;
const CMD_GAIN_MODE: u8 = 0x03;
const CMD_GAIN: u8 = 0x04;
const CMD_PPM: u8 = 0x05;
const CMD_RTL_AGC: u8 = 0x08;
/// Direct sampling: 0 = tuner, 2 = Q branch.
const CMD_DIRECT_SAMPLING: u8 = 0x09;
/// Q-branch direct sampling, the input used by rtl_tcp below the tuner's minimum.
const DIRECT_SAMPLING_Q: u32 = 2;
const DIRECT_SAMPLING_OFF: u32 = 0;

#[derive(Debug, Clone, PartialEq)]
pub struct RtlTcpConfig {
    /// `host:port` of the server.
    pub addr: String,
    pub center_freq: f64,
    pub sample_rate: f64,
    pub gain: Gain,
    pub ppm: i32,
}

impl RtlTcpConfig {
    pub fn new(center_freq: f64) -> Self {
        RtlTcpConfig {
            addr: DEFAULT_ADDR.to_string(),
            center_freq,
            sample_rate: DEFAULT_SAMPLE_RATE,
            gain: Gain::Auto,
            ppm: 0,
        }
    }
}

pub struct RtlTcpSource {
    stream: TcpStream,
    info: SourceInfo,
    tuner: String,
    gain_count: u32,
    /// Lowest frequency the tuner itself can reach: below it the source switches to direct
    /// sampling. Kept apart from the exposed `freq_range_hz`, which starts at 1 kHz.
    tuner_min_freq_hz: f64,
    /// Direct sampling mode currently set on the device: 0 = tuner, 2 = Q branch.
    direct_sampling_mode: u32,
    state: Arc<ReaderState>,
    chunks: ChunkReceiver,
}

fn io_err(what: impl Into<String>) -> impl FnOnce(std::io::Error) -> Error {
    let what = what.into();
    move |source| Error::Io { what, source }
}

fn tuner_name(id: u32) -> String {
    match id {
        1 => "E4000".into(),
        2 => "FC0012".into(),
        3 => "FC0013".into(),
        4 => "FC2580".into(),
        5 => "R820T".into(),
        6 => "R828D".into(),
        other => format!("unknown ({other})"),
    }
}

/// Tuning range of the tuner identified by the `rtl_tcp` header, in Hz.
fn tuner_freq_range(id: u32) -> (f64, f64) {
    match id {
        1 => (52e6, 2200e6),
        2 => (22e6, 948.6e6),
        3 => (22e6, 1100e6),
        4 => (146e6, 924e6),
        5 | 6 => R820T_RANGE_HZ,
        _ => DEFAULT_FREQ_RANGE_HZ,
    }
}

/// The sample rates the RTL2832U can produce.
pub fn check_sample_rate(rate: f64) -> Result<u32> {
    let ok = (225_001.0..=300_000.0).contains(&rate) || (900_001.0..=3_200_000.0).contains(&rate);
    if !ok {
        return Err(Error::Config(format!(
            "sample rate {rate:.0} S/s not supported by the RTL-SDR: \
             valid 225-300 kS/s and 0.9-3.2 MS/s"
        )));
    }
    Ok(rate.round() as u32)
}

/// Center frequency representable in RTL-SDR commands.
pub fn check_freq(hz: f64) -> Result<u32> {
    if !(hz >= 1.0 && hz <= u32::MAX as f64) {
        return Err(Error::Config(format!("invalid center frequency: {hz} Hz")));
    }
    Ok(hz.round() as u32)
}

fn connect(addr: &str) -> Result<TcpStream> {
    let what = || format!("connection to rtl_tcp at {addr}");
    let mut last = None;
    for candidate in addr.to_socket_addrs().map_err(io_err(what()))? {
        match TcpStream::connect_timeout(&candidate, CONNECT_TIMEOUT) {
            Ok(stream) => return Ok(stream),
            Err(e) => last = Some(e),
        }
    }
    Err(match last {
        Some(source) => Error::Io {
            what: format!("{} (is rtl_tcp running?)", what()),
            source,
        },
        None => Error::Config(format!("invalid address: {addr}")),
    })
}

impl RtlTcpSource {
    pub fn connect(config: &RtlTcpConfig) -> Result<RtlTcpSource> {
        let rate = check_sample_rate(config.sample_rate)?;
        check_freq(config.center_freq)?;

        let mut stream = connect(&config.addr)?;
        stream.set_nodelay(true).map_err(io_err("socket options"))?;
        stream
            .set_read_timeout(Some(CONNECT_TIMEOUT))
            .map_err(io_err("socket options"))?;
        let mut header = [0u8; 12];
        stream
            .read_exact(&mut header)
            .map_err(io_err("reading the rtl_tcp header"))?;
        if &header[..4] != b"RTL0" {
            return Err(Error::Protocol(format!(
                "{} does not answer like an rtl_tcp server",
                config.addr
            )));
        }
        let word =
            |i: usize| u32::from_be_bytes([header[i], header[i + 1], header[i + 2], header[i + 3]]);
        stream
            .set_read_timeout(None)
            .map_err(io_err("socket options"))?;

        let state = Arc::new(ReaderState::new(rate as f64));
        let (tx, chunks) = chunk_queue(
            "rtl_tcp",
            rate as f64,
            chunk_bytes(rate as f64),
            QUEUE_SECONDS,
        );
        let tuner_range = tuner_freq_range(word(4));
        let mut source = RtlTcpSource {
            stream,
            info: SourceInfo {
                name: format!("rtl_tcp {}", config.addr),
                sample_rate: rate as f64,
                center_freq: config.center_freq,
                // The RTL2832U can always fall back to direct sampling, so the tuner's own
                // minimum is not a limit of the exposed range.
                freq_range_hz: (FULL_FREQ_RANGE_HZ.0, tuner_range.1),
                live: true,
            },
            tuner: tuner_name(word(4)),
            gain_count: word(8),
            tuner_min_freq_hz: tuner_range.0,
            direct_sampling_mode: DIRECT_SAMPLING_OFF,
            state: state.clone(),
            chunks,
        };
        source.command(CMD_SAMPLE_RATE, rate)?;
        source.set_center_freq(config.center_freq)?;
        if config.ppm != 0 {
            source.set_ppm(config.ppm)?;
        }
        source.set_gain(config.gain)?;

        let reader = source
            .stream
            .try_clone()
            .map_err(io_err("socket duplication"))?;
        let settled = Instant::now() + SETTLE;
        std::thread::Builder::new()
            .name("rtl_tcp".into())
            .spawn(move || pump(reader, settled, &tx, &state))
            .map_err(io_err("reader thread start"))?;
        Ok(source)
    }

    /// Tuner model reported by the server.
    pub fn tuner(&self) -> &str {
        &self.tuner
    }

    /// Number of gain values the tuner offers.
    pub fn gain_count(&self) -> u32 {
        self.gain_count
    }

    fn command(&mut self, code: u8, param: u32) -> Result<()> {
        let mut packet = [code, 0, 0, 0, 0];
        packet[1..].copy_from_slice(&param.to_be_bytes());
        self.stream
            .write_all(&packet)
            .map_err(io_err("sending a command to rtl_tcp"))
    }
}

/// Discards everything that arrives until `until`, stopping on an even number of bytes so
/// that I and Q stay aligned.
fn discard_until(stream: &mut TcpStream, until: Instant) -> std::io::Result<()> {
    let mut scratch = vec![0u8; TCP_READ_BYTES];
    let mut discarded = 0u64;
    loop {
        let remaining = until.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            break;
        }
        stream.set_read_timeout(Some(remaining))?;
        match stream.read(&mut scratch) {
            Ok(0) => return Err(std::io::ErrorKind::UnexpectedEof.into()),
            Ok(n) => discarded += n as u64,
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {}
            Err(e) => return Err(e),
        }
    }
    stream.set_read_timeout(None)?;
    if discarded % 2 == 1 {
        stream.read_exact(&mut scratch[..1])?;
    }
    Ok(())
}

/// Body of the reader thread: from the socket to the queue.
///
/// The server sends large bursts. The bytes are framed in blocks of `chunk_bytes` and
/// released at the nominal sample rate, so the consumer receives them at the same pace
/// the receiver produces them. A change of frequency or sample rate makes the buffered
/// bytes obsolete: they are dropped and the pace starts again.
fn pump(mut stream: TcpStream, settled: Instant, tx: &ChunkSender, state: &ReaderState) {
    if let Err(e) = discard_until(&mut stream, settled) {
        return tx.fail(format!("stream interrupted: {e}"));
    }
    let mut scratch = vec![0u8; TCP_READ_BYTES];
    let mut pending: Vec<u8> = Vec::new();
    let mut generation = state.generation();
    let mut next_due = Instant::now();
    loop {
        while pending.len() < state.chunk_bytes.load(Ordering::Relaxed) {
            if state.generation() != generation {
                generation = state.generation();
                pending.clear();
                next_due = Instant::now();
            }
            match stream.read(&mut scratch) {
                Ok(0) => return tx.fail("stream interrupted: end of stream".into()),
                Ok(n) => {
                    // If the settings changed while the read was blocked, bytes already
                    // buffered are obsolete but the ones just read belong to the new settings.
                    if state.generation() != generation {
                        generation = state.generation();
                        pending.clear();
                        next_due = Instant::now();
                    }
                    pending.extend_from_slice(&scratch[..n]);
                }
                Err(e) if e.kind() == ErrorKind::Interrupted => {}
                Err(e) => return tx.fail(format!("stream interrupted: {e}")),
            }
        }
        if state.generation() != generation {
            generation = state.generation();
            pending.clear();
            next_due = Instant::now();
            continue;
        }
        let target = state.chunk_bytes.load(Ordering::Relaxed);
        if pending.len() < target {
            // The rate changed while reading; frame again with the new size.
            continue;
        }
        let wait = next_due.saturating_duration_since(Instant::now());
        if !wait.is_zero() {
            std::thread::sleep(wait);
            if state.generation() != generation {
                generation = state.generation();
                pending.clear();
                next_due = Instant::now();
                continue;
            }
        }
        let target = state.chunk_bytes.load(Ordering::Relaxed);
        let rate = state.rate();
        if pending.len() < target {
            continue;
        }
        let chunk: Vec<u8> = pending.drain(..target).collect();
        let duration = Duration::from_secs_f64(target as f64 / 2.0 / rate);
        let now = Instant::now();
        next_due += duration;
        // If a stall left the pace more than one block late, restart from now instead of
        // sending several blocks back to back to catch up.
        if next_due <= now {
            next_due = now + duration;
        }
        if !tx.send(chunk) {
            // The source has been closed.
            return;
        }
    }
}

impl Drop for RtlTcpSource {
    fn drop(&mut self) {
        // Unblocks the reader thread.
        let _ = self.stream.shutdown(Shutdown::Both);
    }
}

impl Source for RtlTcpSource {
    fn info(&self) -> &SourceInfo {
        &self.info
    }

    fn read(&mut self, out: &mut [Cf32]) -> Result<usize> {
        self.chunks.read(out, STALL_TIMEOUT)
    }

    fn dropped_samples(&self) -> u64 {
        self.chunks.dropped_samples()
    }

    fn is_direct_sampling(&self) -> bool {
        self.direct_sampling_mode != DIRECT_SAMPLING_OFF
    }

    fn set_center_freq(&mut self, hz: f64) -> Result<()> {
        let value = check_freq(hz)?;
        // Below the tuner's own minimum the RTL2832U has to read the Q branch directly.
        let mode = if hz < self.tuner_min_freq_hz {
            DIRECT_SAMPLING_Q
        } else {
            DIRECT_SAMPLING_OFF
        };
        if self.direct_sampling_mode != mode {
            self.command(CMD_DIRECT_SAMPLING, mode)?;
            self.direct_sampling_mode = mode;
        }
        self.command(CMD_FREQ, value)?;
        self.info.center_freq = value as f64;
        // The buffered and queued samples were received at the previous frequency.
        self.state.invalidate();
        self.chunks.flush();
        Ok(())
    }

    fn set_gain(&mut self, gain: Gain) -> Result<()> {
        // The digital AGC of the RTL2832U stays off: it alters the levels without
        // improving reception.
        self.command(CMD_RTL_AGC, 0)?;
        match gain {
            Gain::Auto => self.command(CMD_GAIN_MODE, 0),
            Gain::Db(db) => {
                self.command(CMD_GAIN_MODE, 1)?;
                // In tenths of a dB; librtlsdr picks the nearest available value.
                self.command(CMD_GAIN, (db * 10.0).round().clamp(0.0, 1000.0) as u32)
            }
        }
    }

    fn gains_db(&self) -> Vec<f64> {
        // The server only says how many gains there are: the scale is known for the R820T
        // (and for the R828D, which has the same one), recognised by the number of values.
        if self.gain_count as usize == R820T_GAINS_DB.len() {
            R820T_GAINS_DB.to_vec()
        } else {
            Vec::new()
        }
    }

    fn set_ppm(&mut self, ppm: i32) -> Result<()> {
        self.command(CMD_PPM, ppm as u32)
    }

    fn set_sample_rate(&mut self, rate: f64) -> Result<()> {
        let value = check_sample_rate(rate)?;
        self.command(CMD_SAMPLE_RATE, value)?;
        let rate = value as f64;
        self.info.sample_rate = rate;
        // The buffered and queued samples were received at the previous rate.
        self.state.set_sample_rate(rate);
        self.chunks.flush();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::read_full;
    use std::net::TcpListener;
    use std::thread::JoinHandle;

    const RATE: f64 = 250_000.0;

    /// Fake rtl_tcp: sends the header and an odd number of bytes to throw away, waits for
    /// the settle period to pass and sends `payload` preceded by the byte that restores the
    /// alignment. Then it keeps the connection open until the client closes it. Returns the
    /// commands received.
    fn server(payload: Vec<u8>, close_after_payload: bool) -> (String, JoinHandle<Vec<(u8, u32)>>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        let handle = std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut header = b"RTL0".to_vec();
            header.extend_from_slice(&5u32.to_be_bytes());
            header.extend_from_slice(&29u32.to_be_bytes());
            stream.write_all(&header).unwrap();
            stream.write_all(&[0xAA; 1001]).unwrap();
            std::thread::sleep(SETTLE + Duration::from_millis(300));
            let _ = stream.write_all(&[0xAA]);
            let _ = stream.write_all(&payload);
            if close_after_payload {
                let _ = stream.shutdown(Shutdown::Write);
            }
            let mut commands = Vec::new();
            let mut packet = [0u8; 5];
            while stream.read_exact(&mut packet).is_ok() {
                let param = u32::from_be_bytes([packet[1], packet[2], packet[3], packet[4]]);
                commands.push((packet[0], param));
            }
            commands
        });
        (addr, handle)
    }

    fn config(addr: &str) -> RtlTcpConfig {
        RtlTcpConfig {
            addr: addr.to_string(),
            center_freq: 100e6,
            sample_rate: RATE,
            gain: Gain::Db(28.0),
            ppm: -2,
        }
    }

    #[test]
    fn handshake_commands_and_samples() {
        // After the settle period, a recognisable ramp.
        let chunk = chunk_bytes(RATE);
        let payload = (0..chunk).map(|i| (i % 256) as u8).collect();
        let (addr, handle) = server(payload, false);

        let mut src = RtlTcpSource::connect(&config(&addr)).unwrap();
        assert_eq!(src.tuner(), "R820T");
        assert_eq!(src.gain_count(), 29);
        assert_eq!(src.gains_db(), R820T_GAINS_DB);
        assert_eq!(
            src.info().freq_range_hz,
            (FULL_FREQ_RANGE_HZ.0, R820T_RANGE_HZ.1)
        );
        assert!(src.info().live);
        assert_eq!(src.info().sample_rate, RATE);

        let mut buf = vec![Cf32::default(); chunk / 2];
        assert_eq!(read_full(&mut src, &mut buf).unwrap(), buf.len());
        assert_eq!(buf[0], Cf32::new(-1.0, (1.0 - 127.5) / 127.5));
        assert_eq!(buf[127], Cf32::new((254.0 - 127.5) / 127.5, 1.0));
        assert_eq!(buf[128], buf[0]);
        assert_eq!(src.dropped_samples(), 0);

        src.set_center_freq(433.92e6).unwrap();
        assert_eq!(src.info().center_freq, 433.92e6);
        src.set_gain(Gain::Auto).unwrap();
        drop(src);

        assert_eq!(
            handle.join().unwrap(),
            vec![
                (CMD_SAMPLE_RATE, 250_000),
                (CMD_FREQ, 100_000_000),
                (CMD_PPM, (-2i32) as u32),
                (CMD_RTL_AGC, 0),
                (CMD_GAIN_MODE, 1),
                (CMD_GAIN, 280),
                (CMD_FREQ, 433_920_000),
                (CMD_RTL_AGC, 0),
                (CMD_GAIN_MODE, 0),
            ]
        );
    }

    #[test]
    fn a_retune_discards_the_samples_of_the_previous_frequency() {
        const OLD: u8 = 7;
        const NEW: u8 = 200;
        let chunk = chunk_bytes(RATE);
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        // Fake rtl_tcp: OLD bytes until the retune to 433.92 MHz, NEW bytes after it.
        let handle = std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut header = b"RTL0".to_vec();
            header.extend_from_slice(&5u32.to_be_bytes());
            header.extend_from_slice(&29u32.to_be_bytes());
            stream.write_all(&header).unwrap();
            std::thread::sleep(SETTLE + Duration::from_millis(300));
            stream.write_all(&vec![OLD; 4 * chunk]).unwrap();
            let mut packet = [0u8; 5];
            while stream.read_exact(&mut packet).is_ok() {
                let param = u32::from_be_bytes([packet[1], packet[2], packet[3], packet[4]]);
                if packet[0] == CMD_FREQ && param == 433_920_000 {
                    let _ = stream.write_all(&vec![NEW; chunk]);
                }
            }
        });

        let mut src = RtlTcpSource::connect(&config(&addr)).unwrap();
        // Let the OLD samples reach the queue before retuning.
        std::thread::sleep(SETTLE + Duration::from_millis(800));
        src.set_center_freq(433.92e6).unwrap();
        let mut buf = vec![Cf32::default(); chunk / 2];
        assert_eq!(read_full(&mut src, &mut buf).unwrap(), buf.len());
        let new = (NEW as f32 - 127.5) / 127.5;
        assert!(buf.iter().all(|s| *s == Cf32::new(new, new)));
        assert_eq!(src.dropped_samples(), 0);
        drop(src);
        handle.join().unwrap();
    }

    #[test]
    fn direct_sampling_switches_below_the_tuner_minimum() {
        let chunk = chunk_bytes(RATE);
        let (addr, handle) = server(vec![0u8; chunk], false);
        let mut src = RtlTcpSource::connect(&config(&addr)).unwrap();

        src.set_center_freq(10_000_000.0).unwrap();
        assert_eq!(src.info().center_freq, 10_000_000.0);
        assert!(src.is_direct_sampling());
        src.set_center_freq(100_000_000.0).unwrap();
        assert!(!src.is_direct_sampling());
        // Drain the stream before closing: an unread socket would reset the connection and
        // the fake server could lose the commands still in flight.
        let mut buf = vec![Cf32::default(); chunk / 2];
        assert_eq!(read_full(&mut src, &mut buf).unwrap(), buf.len());
        drop(src);

        let commands = handle.join().unwrap();
        assert_eq!(
            &commands[commands.len() - 4..],
            &[
                (CMD_DIRECT_SAMPLING, DIRECT_SAMPLING_Q),
                (CMD_FREQ, 10_000_000),
                (CMD_DIRECT_SAMPLING, DIRECT_SAMPLING_OFF),
                (CMD_FREQ, 100_000_000),
            ]
        );
    }

    #[test]
    fn sample_rate_changes_while_running_and_bad_values_send_nothing() {
        let (addr, handle) = server(vec![0u8; chunk_bytes(RATE)], false);
        let mut src = RtlTcpSource::connect(&config(&addr)).unwrap();
        // The payload reaches the reader thread first, so closing finds no unread bytes.
        std::thread::sleep(SETTLE + Duration::from_millis(500));

        src.set_sample_rate(1_024_000.0).unwrap();
        assert_eq!(src.info().sample_rate, 1_024_000.0);
        assert_eq!(
            src.state.chunk_bytes.load(Ordering::Relaxed),
            chunk_bytes(1_024_000.0)
        );
        // The block queued at the previous rate is gone.
        assert_eq!(src.chunks.flush(), 0);
        assert!(matches!(
            src.set_sample_rate(500_000.0),
            Err(Error::Config(_))
        ));
        assert_eq!(src.info().sample_rate, 1_024_000.0);
        src.set_sample_rate(2_880_000.0).unwrap();
        assert_eq!(
            src.state.chunk_bytes.load(Ordering::Relaxed),
            chunk_bytes(2_880_000.0)
        );
        drop(src);

        let commands = handle.join().unwrap();
        let rates: Vec<u32> = commands
            .iter()
            .filter(|(code, _)| *code == CMD_SAMPLE_RATE)
            .map(|(_, rate)| *rate)
            .collect();
        assert_eq!(rates, [250_000, 1_024_000, 2_880_000]);
    }

    #[test]
    fn offered_sample_rates_are_valid_and_only_the_highest_are_unstable() {
        assert_eq!(
            SAMPLE_RATES,
            [
                250e3, 1.024e6, 1.4e6, 1.8e6, 1.92e6, 2.048e6, 2.4e6, 2.56e6, 2.88e6, 3.2e6
            ]
        );
        for rate in SAMPLE_RATES {
            assert_eq!(check_sample_rate(rate).unwrap() as f64, rate);
        }
        assert!(SAMPLE_RATES.windows(2).all(|pair| pair[0] < pair[1]));
        assert!(SAMPLE_RATES.contains(&DEFAULT_SAMPLE_RATE));
        let unstable: Vec<f64> = SAMPLE_RATES
            .into_iter()
            .filter(|rate| is_unstable_sample_rate(*rate))
            .collect();
        assert_eq!(unstable, [2_880_000.0, 3_200_000.0]);
        assert!(!is_unstable_sample_rate(2_560_000.0));
        assert!(is_unstable_sample_rate(2_560_001.0));
    }

    #[test]
    fn sample_rate_limits_of_the_rtl2832u() {
        for ok in [225_001.0, 250_000.0, 300_000.0, 900_001.0, 3_200_000.0] {
            assert!(check_sample_rate(ok).is_ok(), "{ok}");
        }
        for bad in [225_000.0, 300_001.0, 900_000.0, 3_200_001.0, 0.0, f64::NAN] {
            assert!(check_sample_rate(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn tuner_ids_map_to_their_tuning_ranges() {
        assert_eq!(tuner_freq_range(1), (52e6, 2200e6));
        assert_eq!(tuner_freq_range(2), (22e6, 948.6e6));
        assert_eq!(tuner_freq_range(3), (22e6, 1100e6));
        assert_eq!(tuner_freq_range(4), (146e6, 924e6));
        assert_eq!(tuner_freq_range(5), R820T_RANGE_HZ);
        assert_eq!(tuner_freq_range(6), R820T_RANGE_HZ);
        assert_eq!(tuner_freq_range(0), DEFAULT_FREQ_RANGE_HZ);
        assert_eq!(tuner_freq_range(42), DEFAULT_FREQ_RANGE_HZ);
    }

    #[test]
    fn chunks_hold_one_engine_block_at_every_sample_rate() {
        for rate in SAMPLE_RATES {
            let bytes = chunk_bytes(rate);
            assert_eq!(bytes % 2, 0, "{rate}");
            let seconds = bytes as f64 / 2.0 / rate;
            assert!((0.024..=0.026).contains(&seconds), "{rate}: {seconds} s");
            assert_eq!(
                bytes / 2,
                (rate / 40.0).round() as usize,
                "one block per engine spectrum row at {rate}"
            );
        }
        assert_eq!(chunk_bytes(250_000.0), 12_500);
        assert_eq!(chunk_bytes(2_400_000.0), 120_000);
    }

    #[test]
    fn a_burst_from_the_server_is_released_at_the_sample_pace() {
        let chunk = chunk_bytes(RATE);
        let (addr, handle) = server(vec![0u8; 4 * chunk], false);
        let mut src = RtlTcpSource::connect(&config(&addr)).unwrap();
        let mut buf = vec![Cf32::default(); chunk / 2];
        assert_eq!(read_full(&mut src, &mut buf).unwrap(), buf.len());
        let first = Instant::now();
        for _ in 1..4 {
            assert_eq!(read_full(&mut src, &mut buf).unwrap(), buf.len());
        }
        let elapsed = first.elapsed();
        // Three intervals of 25 ms at 250 kS/s; not an instantaneous burst.
        assert!(elapsed >= Duration::from_millis(50), "{elapsed:?}");
        assert_eq!(src.dropped_samples(), 0);
        drop(src);
        handle.join().unwrap();
    }

    #[test]
    fn a_slow_reader_loses_samples_and_knows_how_many() {
        // More than the 0.75 s queue can hold, sent all at once and then paced out.
        let chunk = chunk_bytes(RATE);
        let chunks = 40;
        let (addr, handle) = server(vec![7u8; chunks * chunk], true);
        let mut src = RtlTcpSource::connect(&config(&addr)).unwrap();

        // Reading starts only once the queue has overflowed; polling avoids racing the pump on
        // CI runners where thread sleeps can be coalesced or delayed.
        let mut received = 0u64;
        let mut buf = vec![Cf32::default(); 4096];
        let deadline = Instant::now() + Duration::from_secs(5);
        while src.dropped_samples() == 0 && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(10));
        }
        assert!(src.dropped_samples() > 0, "the queue had to overflow");
        let error = loop {
            match src.read(&mut buf) {
                Ok(n) => received += n as u64,
                Err(e) => break e,
            }
        };

        assert!(matches!(error, Error::Protocol(_)), "{error}");
        let dropped = src.dropped_samples();
        assert!(dropped > 0, "the queue had to overflow");
        assert_eq!(
            received + dropped,
            (chunks * chunk / 2) as u64,
            "every sample is either delivered or counted as lost"
        );
        drop(src);
        handle.join().unwrap();
    }

    #[test]
    fn refuses_what_is_not_rtl_tcp() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        let handle = std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let _ = stream.write_all(b"HTTP/1.1 400 Bad Request\r\n\r\n");
        });
        assert!(matches!(
            RtlTcpSource::connect(&config(&addr)),
            Err(Error::Protocol(_))
        ));
        handle.join().unwrap();
    }

    #[test]
    fn rejects_bad_settings_before_connecting() {
        let mut bad = config("127.0.0.1:1");
        bad.sample_rate = 500_000.0;
        assert!(matches!(RtlTcpSource::connect(&bad), Err(Error::Config(_))));
        let mut bad = config("127.0.0.1:1");
        bad.center_freq = 0.0;
        assert!(matches!(RtlTcpSource::connect(&bad), Err(Error::Config(_))));
    }
}
