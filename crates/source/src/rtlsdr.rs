//! Native RTL-SDR source: talks to the receiver directly over USB, without external
//! programs, through `librtlsdr-rs` (a Rust port of librtlsdr).
//!
//! A dedicated thread reads the USB without pause and queues the blocks; the commands
//! (frequency, gain, ppm) leave the thread that owns the source, on another USB endpoint.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::Duration;

use heterodyne_core::Cf32;
use librtlsdr_rs::{RtlSdrDevice, RtlSdrReader, TunerType};

use crate::queue::{ChunkReceiver, ChunkSender, chunk_queue};
use crate::rtl_tcp::{R820T_RANGE_HZ, check_freq, check_sample_rate};
use crate::{DEFAULT_FREQ_RANGE_HZ, Error, Gain, Result, Source, SourceInfo};

/// Bytes per USB read: the same value used by librtlsdr (131072 samples).
const CHUNK_BYTES: usize = 16 * 32 * 512;
/// How much signal may stay queued before discarding starts.
const QUEUE_SECONDS: f64 = 0.75;
/// Initial reads discarded, while the tuner and filters settle.
const SETTLE_CHUNKS: usize = 2;
/// Receiver silence beyond which the read fails.
const STALL_TIMEOUT: Duration = Duration::from_secs(8);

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
        let (tx, chunks) = chunk_queue("rtlsdr", rate as f64, CHUNK_BYTES, QUEUE_SECONDS);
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
                .spawn(move || pump(&reader, &stop, &tx))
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
fn pump(reader: &RtlSdrReader, stop: &AtomicBool, tx: &ChunkSender) {
    let mut settle = SETTLE_CHUNKS;
    while !stop.load(Ordering::Relaxed) {
        let mut chunk = vec![0u8; CHUNK_BYTES];
        match reader.read_sync(&mut chunk) {
            Ok(0) => {}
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
}
