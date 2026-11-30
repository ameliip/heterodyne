//! Native RTL-SDR source: talks to the receiver directly over USB, without external
//! programs, through `librtlsdr-rs` (a Rust port of librtlsdr).
//!
//! A dedicated thread reads the USB without pause and queues the blocks; the commands
//! (frequency, gain, ppm, sample rate) leave the thread that owns the source, on another USB endpoint.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::thread::JoinHandle;
use std::time::Duration;

use heterodyne_core::Cf32;
use librtlsdr_rs::{RtlSdrDevice, TunerType};

use crate::queue::{ChunkReceiver, ChunkSender, chunk_queue};
use crate::rtl_tcp::{R820T_RANGE_HZ, check_freq, check_sample_rate};
use crate::{DEFAULT_FREQ_RANGE_HZ, Error, Gain, Result, Source, SourceInfo};

/// USB reads per second: each read is a burst for the engine, so the size follows the
/// sample rate. A fixed size (librtlsdr uses 131072 samples) gives half a second per read
/// at 250 kS/s, and spectrum, waterfall and audio arrive in jerks.
const READS_PER_SECOND: f64 = 20.0;
/// USB bulk packet: the size of every read is a multiple of it.
const USB_PACKET: usize = 512;
/// Largest read, as librtlsdr's.
const MAX_CHUNK_BYTES: usize = 16 * 32 * 512;

/// Bytes per USB read at `sample_rate`: about 1/20 s of signal, in whole USB packets.
fn chunk_bytes(sample_rate: f64) -> usize {
    let bytes = (2.0 * sample_rate / READS_PER_SECOND) as usize;
    (bytes / USB_PACKET * USB_PACKET).clamp(USB_PACKET, MAX_CHUNK_BYTES)
}
/// How much signal may stay queued before discarding starts.
const QUEUE_SECONDS: f64 = 0.75;
/// Initial reads discarded, while the tuner and filters settle.
const SETTLE_CHUNKS: usize = 2;
/// Receiver silence beyond which the read fails.
const STALL_TIMEOUT: Duration = Duration::from_secs(8);
/// Pause after a USB read that returned no bytes, so the reader thread does not spin.
const EMPTY_READ_PAUSE: Duration = Duration::from_millis(5);

#[derive(Debug, Clone, PartialEq)]
pub struct RtlSdrConfig {
    /// Position of the receiver among those connected, starting from zero.
    pub index: u32,
    pub center_freq: f64,
    pub sample_rate: f64,
    pub gain: Gain,
    pub ppm: i32,
}

/// A connected receiver, as the USB sees it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RtlSdrDeviceInfo {
    pub index: u32,
    pub name: String,
}

/// If libusb fails to start, the underlying library panics instead of returning an
/// error: here it is turned into a normal error.
fn usb_available<T>(f: impl FnOnce() -> T + std::panic::UnwindSafe) -> Result<T> {
    std::panic::catch_unwind(f).map_err(|_| {
        Error::Protocol("rtlsdr: the USB system is not available (libusb does not start)".into())
    })
}

/// Lists the connected RTL-SDR receivers.
pub fn list_devices() -> Result<Vec<RtlSdrDeviceInfo>> {
    usb_available(|| {
        (0..librtlsdr_rs::get_device_count())
            .map(|index| {
                let name = match librtlsdr_rs::get_device_usb_strings(index) {
                    Ok((manufacturer, product, serial)) => {
                        format!("{manufacturer} {product}, SN {serial}")
                    }
                    Err(_) => librtlsdr_rs::get_device_name(index),
                };
                RtlSdrDeviceInfo { index, name }
            })
            .collect()
    })
}

pub struct RtlSdrSource {
    device: RtlSdrDevice,
    info: SourceInfo,
    tuner: String,
    chunks: ChunkReceiver,
    stop: Arc<AtomicBool>,
    /// Size of the next USB reads, changed with the sample rate.
    read_bytes: Arc<AtomicUsize>,
    reader: Option<JoinHandle<()>>,
}

fn usb(what: &str) -> impl FnOnce(librtlsdr_rs::RtlSdrError) -> Error + '_ {
    move |e| Error::Protocol(format!("rtlsdr, {what}: {e}"))
}

/// Tuning range of the tuner family reported by the receiver, in Hz.
fn tuner_freq_range(tuner: TunerType) -> (f64, f64) {
    match tuner {
        TunerType::E4000 => (52e6, 2200e6),
        TunerType::Fc0012 => (22e6, 948.6e6),
        TunerType::Fc0013 => (22e6, 1100e6),
        TunerType::Fc2580 => (146e6, 924e6),
        TunerType::R820T | TunerType::R828D => R820T_RANGE_HZ,
        _ => DEFAULT_FREQ_RANGE_HZ,
    }
}

impl RtlSdrSource {
    pub fn open(config: &RtlSdrConfig) -> Result<RtlSdrSource> {
        let rate = check_sample_rate(config.sample_rate)?;
        check_freq(config.center_freq)?;

        let index = config.index;
        let mut device = usb_available(move || RtlSdrDevice::open(index))?.map_err(|e| {
            Error::Protocol(format!(
                "opening RTL-SDR receiver number {}: {e} (is it connected, does it have the \
                 WinUSB driver and is no other program using it?)",
                config.index
            ))
        })?;
        device.set_sample_rate(rate).map_err(usb("sample rate"))?;
        let name = format!("rtlsdr {} {}", device.manufacturer(), device.product());
        let tuner_type = device.tuner_type();
        let tuner = format!("{tuner_type:?}");
        let read_bytes = Arc::new(AtomicUsize::new(chunk_bytes(rate as f64)));
        // The reads always last the same time, so the queue holds the same seconds of
        // signal at every rate.
        let (tx, chunks) = chunk_queue(
            "rtlsdr",
            rate as f64,
            chunk_bytes(rate as f64),
            QUEUE_SECONDS,
        );
        let stop = Arc::new(AtomicBool::new(false));
        let mut source = RtlSdrSource {
            device,
            info: SourceInfo {
                name,
                sample_rate: rate as f64,
                center_freq: config.center_freq,
                freq_range_hz: tuner_freq_range(tuner_type),
                live: true,
            },
            tuner,
            chunks,
            stop: stop.clone(),
            read_bytes: read_bytes.clone(),
            reader: None,
        };
        source.set_center_freq(config.center_freq)?;
        if config.ppm != 0 {
            source.set_ppm(config.ppm)?;
        }
        source.set_gain(config.gain)?;
        source.device.reset_buffer().map_err(usb("buffer reset"))?;

        let reader = source.device.reader();
        source.reader = Some(
            std::thread::Builder::new()
                .name("rtlsdr".into())
                .spawn(move || pump(|buf| reader.read_sync(buf), &stop, &read_bytes, &tx))
                .map_err(|source| Error::Io {
                    what: "reader thread start".into(),
                    source,
                })?,
        );
        Ok(source)
    }

    /// Tuner model.
    pub fn tuner(&self) -> &str {
        &self.tuner
    }
}

/// Body of the reader thread: from the USB to the queue.
///
/// `read` blocks until data arrives or the USB timeout expires; a read that returns
/// no bytes (a zero-length packet) is followed by a short pause instead of retrying at
/// once. A receiver that keeps returning nothing is reported by the stall timeout of
/// the queue.
fn pump<E: std::fmt::Display>(
    mut read: impl FnMut(&mut [u8]) -> std::result::Result<usize, E>,
    stop: &AtomicBool,
    read_bytes: &AtomicUsize,
    tx: &ChunkSender,
) {
    let mut settle = SETTLE_CHUNKS;
    while !stop.load(Ordering::Relaxed) {
        let mut chunk = vec![0u8; read_bytes.load(Ordering::Relaxed)];
        match read(&mut chunk) {
            Ok(0) => std::thread::sleep(EMPTY_READ_PAUSE),
            Ok(n) => {
                if settle > 0 {
                    settle -= 1;
                    continue;
                }
                // Even number of bytes: I and Q stay aligned.
                chunk.truncate(n & !1);
                if !tx.send(chunk) {
                    return;
                }
            }
            Err(e) => return tx.fail(format!("USB read interrupted: {e}")),
        }
    }
}

impl Drop for RtlSdrSource {
    fn drop(&mut self) {
        // The thread stops at the end of the read in progress; it is waited for so the
        // receiver is closed only when nobody is reading it any more.
        self.stop.store(true, Ordering::Relaxed);
        if let Some(reader) = self.reader.take() {
            let _ = reader.join();
        }
    }
}

impl Source for RtlSdrSource {
    fn info(&self) -> &SourceInfo {
        &self.info
    }

    fn read(&mut self, out: &mut [Cf32]) -> Result<usize> {
        self.chunks.read(out, STALL_TIMEOUT)
    }

    fn dropped_samples(&self) -> u64 {
        self.chunks.dropped_samples()
    }

    fn set_center_freq(&mut self, hz: f64) -> Result<()> {
        let value = check_freq(hz)?;
        self.device
            .set_center_freq(value)
            .map_err(usb("center frequency"))?;
        self.info.center_freq = value as f64;
        // The queued samples were received at the previous frequency.
        self.chunks.flush();
        Ok(())
    }

    fn set_gain(&mut self, gain: Gain) -> Result<()> {
        // The digital AGC of the RTL2832U stays off, as with rtl_tcp.
        self.device.set_agc_mode(false).map_err(usb("AGC"))?;
        match gain {
            Gain::Auto => self
                .device
                .set_tuner_gain_mode(false)
                .map_err(usb("automatic gain")),
            Gain::Db(db) => {
                self.device
                    .set_tuner_gain_mode(true)
                    .map_err(usb("manual gain"))?;
                let wanted = (db * 10.0).round() as i32;
                let step = self.device.closest_gain(wanted).unwrap_or(wanted);
                self.device.set_tuner_gain(step).map_err(usb("gain"))
            }
        }
    }

    fn gains_db(&self) -> Vec<f64> {
        let mut gains: Vec<f64> = self
            .device
            .tuner_gains()
            .iter()
            .map(|tenths| f64::from(*tenths) / 10.0)
            .collect();
        gains.sort_by(f64::total_cmp);
        gains.dedup();
        gains
    }

    fn set_ppm(&mut self, ppm: i32) -> Result<()> {
        self.device
            .set_freq_correction(ppm)
            .map_err(usb("ppm correction"))
    }

    fn set_sample_rate(&mut self, rate: f64) -> Result<()> {
        let value = check_sample_rate(rate)?;
        // Same control path as frequency and gain: the reader thread keeps going.
        self.device
            .set_sample_rate(value)
            .map_err(usb("sample rate"))?;
        self.info.sample_rate = value as f64;
        self.read_bytes
            .store(chunk_bytes(self.info.sample_rate), Ordering::Relaxed);
        // The queued samples were received at the previous rate.
        self.chunks.flush();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tuner_types_map_to_their_tuning_ranges() {
        assert_eq!(tuner_freq_range(TunerType::E4000), (52e6, 2200e6));
        assert_eq!(tuner_freq_range(TunerType::Fc0012), (22e6, 948.6e6));
        assert_eq!(tuner_freq_range(TunerType::Fc0013), (22e6, 1100e6));
        assert_eq!(tuner_freq_range(TunerType::Fc2580), (146e6, 924e6));
        assert_eq!(tuner_freq_range(TunerType::R820T), R820T_RANGE_HZ);
        assert_eq!(tuner_freq_range(TunerType::R828D), R820T_RANGE_HZ);
        assert_eq!(tuner_freq_range(TunerType::Unknown), DEFAULT_FREQ_RANGE_HZ);
    }

    #[test]
    fn empty_usb_reads_do_not_spin_the_reader_thread() {
        let (tx, _chunks) = chunk_queue("test", 2.4e6, chunk_bytes(2.4e6), QUEUE_SECONDS);
        let stop = Arc::new(AtomicBool::new(false));
        let calls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let thread = {
            let (stop, calls) = (stop.clone(), calls.clone());
            std::thread::spawn(move || {
                let read = |_: &mut [u8]| {
                    calls.fetch_add(1, Ordering::Relaxed);
                    Ok::<usize, String>(0)
                };
                pump(read, &stop, &AtomicUsize::new(chunk_bytes(2.4e6)), &tx);
            })
        };
        std::thread::sleep(Duration::from_millis(200));
        stop.store(true, Ordering::Relaxed);
        thread.join().unwrap();
        // With a 5 ms pause about 40 reads fit in 200 ms; a spinning loop makes millions.
        let calls = calls.load(Ordering::Relaxed);
        assert!((1..=100).contains(&calls), "{calls} reads in 200 ms");
    }

    #[test]
    fn data_after_empty_reads_reaches_the_queue() {
        let (tx, mut chunks) = chunk_queue("test", 2.4e6, chunk_bytes(2.4e6), QUEUE_SECONDS);
        let stop = AtomicBool::new(false);
        let mut call = 0u8;
        let read = |buf: &mut [u8]| {
            call += 1;
            match call {
                // Two empty reads, the settle chunks, then one chunk of samples.
                1 | 2 => Ok(0),
                n if usize::from(n) <= 2 + SETTLE_CHUNKS => Ok(buf.len()),
                n if usize::from(n) == 3 + SETTLE_CHUNKS => {
                    buf[..4].copy_from_slice(&[255, 0, 0, 255]);
                    Ok(4)
                }
                _ => Err("end"),
            }
        };
        pump(read, &stop, &AtomicUsize::new(chunk_bytes(2.4e6)), &tx);
        let mut out = [Cf32::new(0.0, 0.0); 4];
        let n = chunks.read(&mut out, Duration::from_secs(1)).unwrap();
        assert_eq!(n, 2);
        assert!(out[0].re > 0.9 && out[0].im < -0.9, "{:?}", out[0]);
        assert!(out[1].re < -0.9 && out[1].im > 0.9, "{:?}", out[1]);
    }

    #[test]
    fn a_usb_read_lasts_about_a_twentieth_of_a_second_at_every_rate() {
        for rate in crate::SAMPLE_RATES {
            let bytes = chunk_bytes(rate);
            assert_eq!(bytes % USB_PACKET, 0, "{rate}");
            let seconds = bytes as f64 / 2.0 / rate;
            // At 3.2 MS/s the largest read gives 41 ms.
            assert!((0.04..=0.05).contains(&seconds), "{rate}: {seconds} s");
        }
        assert_eq!(chunk_bytes(250_000.0), 24_576);
        assert_eq!(chunk_bytes(2_400_000.0), 239_616);
        assert_eq!(chunk_bytes(1e9), MAX_CHUNK_BYTES);
        assert_eq!(chunk_bytes(1.0), USB_PACKET);
    }

    #[test]
    fn the_reads_follow_the_size_set_while_running() {
        let (tx, _chunks) = chunk_queue("test", 2.4e6, chunk_bytes(2.4e6), QUEUE_SECONDS);
        let stop = AtomicBool::new(false);
        let read_bytes = AtomicUsize::new(chunk_bytes(2.4e6));
        let mut sizes = Vec::new();
        let read = |buf: &mut [u8]| {
            sizes.push(buf.len());
            if sizes.len() == 4 {
                read_bytes.store(chunk_bytes(250_000.0), Ordering::Relaxed);
            }
            if sizes.len() == 6 {
                return Err("end");
            }
            Ok(buf.len())
        };
        pump(read, &stop, &read_bytes, &tx);
        assert_eq!(sizes, [239_616, 239_616, 239_616, 239_616, 24_576, 24_576]);
    }
}
