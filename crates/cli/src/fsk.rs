//! Two-level FSK reception: the `fsk` command on any source and verification of the simulated
//! FSK signals against the ground truth.

use std::collections::VecDeque;
use std::io::Write;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, anyhow, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::Reader;
use heterodyne_dsp::modem::{Channel, FskReceiver, SyncHit, SyncSearch};
use heterodyne_sim::{Modulation, Truth, bits_to_hex};
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};

pub(crate) const BLOCK: usize = 65_536;
/// Default duration for a receiver, which would otherwise never end.
pub(crate) const LIVE_DEFAULT_SECONDS: f64 = 30.0;
/// Symbols kept aside before the lock: the indication arrives some tens of symbols late, and
/// the start of the transmission would be lost.
const PRE_ROLL: usize = 96;
/// Trailing symbols of a transmission excluded from the measurements: the lock falls late, and
/// the last readings are already spoiled by the noise that follows.
const MEASURE_DELAY: usize = 128;
/// Leading symbols excluded from the measurements: at lock the levels are not settled yet.
const MEASURE_SKIP: u32 = 64;
/// Leading bits of a simulated transmission left to the lock in the error count.
const CHECK_SKIP_BITS: usize = 64;

/// Sync word given by the user.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SyncWord {
    pub word: u64,
    pub bits: u32,
}

impl SyncWord {
    /// Parses the word in hexadecimal: each digit is four bits, up to 64.
    pub fn parse(text: &str) -> Result<SyncWord> {
        let digits = text.trim_start_matches("0x");
        if digits.is_empty() || digits.len() > 16 {
            bail!("invalid sync word: {text} (1 to 16 hexadecimal digits)");
        }
        let word =
            u64::from_str_radix(digits, 16).map_err(|_| anyhow!("invalid sync word: {text}"))?;
        Ok(SyncWord {
            word,
            bits: 4 * digits.len() as u32,
        })
    }
}

pub struct Options {
    /// Channel frequency in Hz.
    pub channel_hz: f64,
    pub baud: f64,
    /// Channel filter width in Hz.
    pub bandwidth_hz: f64,
    pub sync: Option<SyncWord>,
    pub sync_errors: u32,
    /// Bits to show after each sync word.
    pub dump_bits: usize,
    /// Text file in which to save the bits of each transmission.
    pub bits_out: Option<PathBuf>,
    pub duration_s: Option<f64>,
}

#[derive(Clone, Copy, Default)]
struct Measures {
    offset_hz: f64,
    deviation_hz: f64,
    baud: f64,
}

/// Average of the measurements over a transmission, excluding the first [`MEASURE_SKIP`]
/// symbols and the last [`MEASURE_DELAY`].
#[derive(Default)]
struct MeasureAverage {
    skipped: u32,
    pending: VecDeque<Measures>,
    sum: Measures,
    count: u32,
}

impl MeasureAverage {
    fn clear(&mut self) {
        *self = MeasureAverage::default();
    }

    fn push(&mut self, rx: &FskReceiver) {
        if self.pending.len() == MEASURE_DELAY
            && let Some(old) = self.pending.pop_front()
        {
            if self.skipped < MEASURE_SKIP {
                self.skipped += 1;
            } else {
                self.sum.offset_hz += old.offset_hz;
                self.sum.deviation_hz += old.deviation_hz;
                self.sum.baud += old.baud;
                self.count += 1;
            }
        }
        self.pending.push_back(Measures {
            offset_hz: rx.offset_hz(),
            deviation_hz: rx.deviation_hz(),
            baud: rx.baud(),
        });
    }

    /// For a too short transmission the oldest of the pending readings remains.
    fn get(&self) -> Measures {
        if self.count == 0 {
            return self.pending.front().copied().unwrap_or_default();
        }
        let n = f64::from(self.count);
        Measures {
            offset_hz: self.sum.offset_hz / n,
            deviation_hz: self.sum.deviation_hz / n,
            baud: self.sum.baud / n,
        }
    }
}

/// A transmission: the stretch in which the receiver stayed locked.
struct Burst {
    start_s: f64,
    bits: Vec<bool>,
}

/// Bits that follow a sync word, waiting to be shown.
struct Dump {
    at_s: f64,
    hit: SyncHit,
    bits: Vec<bool>,
}

fn print_dump(dump: &Dump, sync: SyncWord) {
    let digits = (sync.bits as usize).div_ceil(4);
    let polarity = if dump.hit.inverted {
        ", inverted polarity"
    } else {
        ""
    };
    println!(
        "{:8.3} s  sync {:0digits$X}, {} errors{polarity}; following {}",
        dump.at_s,
        sync.word,
        dump.hit.errors,
        bits_to_hex(&dump.bits)
    );
}

pub fn fsk(spec: &SourceSpec, tuning: &Tuning, options: &Options) -> Result<()> {
    if options.duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let mut channel = Channel::new(
        info.sample_rate,
        options.channel_hz - info.center_freq,
        options.bandwidth_hz,
        options.baud,
    )?;
    let mut search = options
        .sync
        .map(|s| {
            if options.sync_errors >= s.bits / 2 {
                bail!(
                    "{} tolerated errors are too many for a {} bit word",
                    options.sync_errors,
                    s.bits
                );
            }
            Ok(SyncSearch::new(s.word, s.bits, options.sync_errors))
        })
        .transpose()?;
    let mut bits_file = options
        .bits_out
        .as_ref()
        .map(|path| {
            std::fs::File::create(path)
                .map(std::io::BufWriter::new)
                .with_context(|| format!("creating {}", path.display()))
        })
        .transpose()?;

    println!(
        "Source     {}   center {:.4} MHz   {:.0} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    println!(
        "Channel    {:.4} MHz   width {:.1} kHz   {} baud   {:.1} samples per symbol",
        options.channel_hz / 1e6,
        options.bandwidth_hz / 1e3,
        options.baud,
        channel.samples_per_symbol()
    );

    let seconds = options
        .duration_s
        .or(info.live.then_some(LIVE_DEFAULT_SECONDS));
    let wanted = seconds.map(|s| (s * info.sample_rate).round() as u64);
    let mut block = vec![Cf32::default(); BLOCK];
    let mut samples = 0u64;
    let mut symbols = 0u64;

    let mut recent: VecDeque<bool> = VecDeque::with_capacity(PRE_ROLL);
    let mut measures = MeasureAverage::default();
    let mut burst: Option<Burst> = None;
    let mut dump: Option<Dump> = None;
    let (mut bursts, mut burst_bits, mut sync_hits) = (0u32, 0u64, 0u32);
    let mut io_error = None;

    // Closes a transmission: reports it and saves its bits.
    let mut close = |burst: Burst,
                     end_s: f64,
                     measures: &MeasureAverage,
                     bursts: &mut u32,
                     burst_bits: &mut u64| {
        *bursts += 1;
        *burst_bits += burst.bits.len() as u64;
        let m = measures.get();
        println!(
            "{:8.3} s  end after {:.3} s: {} bits, offset {:+.0} Hz, deviation {:.0} Hz, \
             {:.2} baud",
            end_s,
            end_s - burst.start_s,
            burst.bits.len(),
            m.offset_hz,
            m.deviation_hz,
            m.baud
        );
        if let Some(file) = &mut bits_file {
            let line: String = burst
                .bits
                .iter()
                .map(|b| if *b { '1' } else { '0' })
                .collect();
            if let Err(e) = writeln!(file, "# {:.3} s\n{line}", burst.start_s) {
                io_error.get_or_insert(e);
            }
        }
    };

    while wanted.is_none_or(|w| samples < w) {
        let room = wanted.map_or(BLOCK as u64, |w| (w - samples).min(BLOCK as u64));
        let n = source.read(&mut block[..room as usize])?;
        if n == 0 {
            break;
        }
        // The symbols of a block are equally spaced: the instant of each follows from its
        // position, counting them as they come.
        let block_start = samples as f64 / info.sample_rate;
        let symbol_s = 1.0 / options.baud;
        let mut in_block = 0u32;
        channel.process(&block[..n], |soft, rx| {
            let at = block_start + f64::from(in_block) * symbol_s;
            in_block += 1;
            symbols += 1;
            let bit = soft > 0.0;

            if let Some(d) = &mut dump {
                d.bits.push(bit != d.hit.inverted);
                if d.bits.len() >= options.dump_bits {
                    print_dump(d, options.sync.expect("a search is in progress"));
                    dump = None;
                }
            }
            if let Some(hit) = search.as_mut().and_then(|s| s.push(bit)) {
                sync_hits += 1;
                if let Some(d) = dump.take() {
                    print_dump(&d, options.sync.expect("a search is in progress"));
                }
                dump = Some(Dump {
                    at_s: at,
                    hit,
                    bits: Vec::new(),
                });
            }

            match (&mut burst, rx.locked()) {
                (None, true) => {
                    let start_s = at - recent.len() as f64 * symbol_s;
                    println!("{start_s:8.3} s  burst");
                    let mut bits: Vec<bool> = recent.drain(..).collect();
                    bits.push(bit);
                    burst = Some(Burst { start_s, bits });
                    measures.clear();
                }
                (Some(b), true) => b.bits.push(bit),
                (Some(_), false) => {
                    let b = burst.take().expect("just checked");
                    close(b, at, &measures, &mut bursts, &mut burst_bits);
                }
                (None, false) => {
                    if recent.len() == PRE_ROLL {
                        recent.pop_front();
                    }
                    recent.push_back(bit);
                }
            }
            if rx.locked() {
                measures.push(rx);
            }
        });
        samples += n as u64;
    }
    let end_s = samples as f64 / info.sample_rate;
    if let Some(b) = burst.take() {
        close(b, end_s, &measures, &mut bursts, &mut burst_bits);
    }
    if let (Some(d), Some(sync)) = (&dump, options.sync) {
        print_dump(d, sync);
    }
    if let Some(e) = io_error {
        return Err(e).context("writing the bits file");
    }
    if let Some(mut file) = bits_file {
        file.flush().context("writing the bits file")?;
    }

    println!("Duration   {end_s:.2} s of signal, {symbols} symbols");
    if source.dropped_samples() > 0 {
        println!(
            "Dropped    {} samples discarded in reception",
            source.dropped_samples()
        );
    }
    println!("Bursts     {bursts} ({burst_bits} bits)");
    if options.sync.is_some() {
        println!("Sync       {sync_hits} found");
    }
    if bursts == 0 && sync_hits == 0 {
        bail!(
            "no FSK burst at {} baud recognized on {:.4} MHz",
            options.baud,
            options.channel_hz / 1e6
        );
    }
    Ok(())
}

/// Bit errors of a simulated transmission: compares the expected bits with those received
/// around the position in which they must lie. Returns errors and compared bits.
fn bit_errors(want: &[bool], got: &[bool], expected_at: usize) -> Option<(usize, usize)> {
    if want.len() < 2 * CHECK_SKIP_BITS {
        return None;
    }
    let want = &want[CHECK_SKIP_BITS..];
    let center = expected_at + CHECK_SKIP_BITS;
    (center.saturating_sub(CHECK_SKIP_BITS)..=center + CHECK_SKIP_BITS)
        .filter(|shift| shift + want.len() <= got.len())
        .map(|shift| {
            want.iter()
                .zip(&got[shift..])
                .filter(|(a, b)| a != b)
                .count()
        })
        .min()
        .map(|errors| (errors, want.len()))
}

/// Receives all the FSK signals of a simulated recording and counts their bit errors.
/// Returns how many signals exceed `max_ber`.
pub fn check(path: &Path, truth: &Truth, max_ber: f64) -> Result<usize> {
    struct Job<'a> {
        label: &'a str,
        kind: &'a str,
        snr_db: Option<f64>,
        channel: Channel,
        invert: bool,
        want: Vec<bool>,
        expected_at: usize,
        got: Vec<bool>,
    }
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();
    let mut jobs = Vec::new();
    for (sig, t) in truth.scenario.signals.iter().zip(&truth.signals) {
        // EDACS has its own check: the raw bit error rate is not meaningful because the
        // frame is protected by BCH and redundant copies.
        if matches!(sig.modulation, Modulation::Edacs { .. }) {
            continue;
        }
        let Some(p) = sig.modulation.fsk_params() else {
            continue;
        };
        jobs.push(Job {
            label: &t.label,
            kind: &t.modulation,
            snr_db: t.snr_db,
            channel: Channel::new(fs, sig.offset_hz, 1.3 * t.occupied_bw_hz, p.baud)?,
            invert: p.invert,
            want: sig.modulation.bits(),
            expected_at: (t.sample_start as f64 / fs * p.baud) as usize,
            got: Vec::new(),
        });
    }
    if jobs.is_empty() {
        return Ok(0);
    }
    let mut block = vec![Cf32::default(); BLOCK];
    loop {
        let n = reader.read(&mut block)?;
        if n == 0 {
            break;
        }
        for job in &mut jobs {
            let (got, invert) = (&mut job.got, job.invert);
            job.channel
                .process(&block[..n], |soft, _| got.push((soft > 0.0) != invert));
        }
    }

    println!(
        "{:<22} {:<7} {:>9}  {:<22} result",
        "signal", "mode", "SNR in", "bit errors"
    );
    let mut failed = 0;
    for job in &jobs {
        let snr = job.snr_db.map_or("-".to_string(), |s| format!("{s:.1} dB"));
        let Some((errors, compared)) = bit_errors(&job.want, &job.got, job.expected_at) else {
            println!(
                "{:<22} {:<7} {snr:>9}  burst too short or truncated",
                job.label, job.kind
            );
            failed += 1;
            continue;
        };
        let ok = errors as f64 <= max_ber * compared as f64;
        failed += usize::from(!ok);
        println!(
            "{:<22} {:<7} {snr:>9}  {:<22} {}",
            job.label,
            job.kind,
            format!("{errors} of {compared}"),
            if ok { "ok" } else { "TOO MANY ERRORS" }
        );
    }
    Ok(failed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_sync_words() {
        assert_eq!(
            SyncWord::parse("7CD215D8").unwrap(),
            SyncWord {
                word: 0x7CD2_15D8,
                bits: 32
            }
        );
        assert_eq!(SyncWord::parse("0x2dd4").unwrap().bits, 16);
        assert!(SyncWord::parse("").is_err());
        assert!(SyncWord::parse("xyz").is_err());
        assert!(SyncWord::parse("00112233445566778").is_err());
    }

    #[test]
    fn counts_bit_errors_around_the_expected_position() {
        let want: Vec<bool> = (0..300).map(|i| i * i % 7 < 3).collect();
        let mut got = vec![false; 40];
        got.extend(&want);
        got.extend([true; 20]);
        assert_eq!(bit_errors(&want, &got, 30), Some((0, 236)));
        got[40 + 100] ^= true;
        got[40 + 10] ^= true; // in the bits left to the lock: does not count
        assert_eq!(bit_errors(&want, &got, 45), Some((1, 236)));
        assert_eq!(bit_errors(&want[..100], &got, 40), None);
    }
}
