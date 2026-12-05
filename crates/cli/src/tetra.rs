//! `tetra` command: continuous downlink TETRA bursts (π/4-DQPSK at 18 kbaud) from an IQ
//! channel, and check of the simulated TETRA signals against the ground truth.

use std::collections::{HashMap, HashSet, VecDeque};
use std::io::Write;
use std::path::{Path, PathBuf};

use anyhow::{Result, bail};
use heterodyne_core::Cf32;
use heterodyne_core::sigmf::Reader;
use heterodyne_core::wav::WavWriter;
use heterodyne_decoders::tetra::coding::{decode_tch_full, decode_tch_half};
use heterodyne_decoders::tetra::pdu::Address;
use heterodyne_decoders::tetra::voice::AcelpDecoder;
use heterodyne_decoders::tetra::{
    Burst, Call, CallTracker, Cell, Channel, Cmce, Content, L3, LowerMac, MacBlock, MacPdu,
    MacStats, Mle, SERVICE_NAMES, Segment, Stats, SysInfo, TchBlock, TetraReceiver, TmSdu,
    TrafficEvent, TrafficTracker, UpperEvent, UpperMac,
};
use heterodyne_sim::{
    Modulation, TetraBlockTruth, TetraBurstTruth, TetraCallTruth, TetraL3Truth, TetraSduTruth,
    TetraSegmentTruth, Truth, tetra_signal_bursts, tetra_signal_tx,
};
use heterodyne_source::{FileOptions, SourceSpec, Tuning, open};
use heterodyne_trunk::{Action, Tracker, TrafficRun};

use crate::fsk::{BLOCK, LIVE_DEFAULT_SECONDS};

/// Initial timeslots (one frame) in which `check` tolerates a missing burst: the modem locks
/// clock and frequency and the synchronization waits for a synchronization burst.
const ACQUISITION_SLOTS: usize = 4;

pub struct Options {
    /// Channel frequency in Hz; without it, the centre of the recording.
    pub channel_hz: Option<f64>,
    pub bandwidth_hz: f64,
    pub duration_s: Option<f64>,
    /// Print every burst.
    pub bursts: bool,
    /// Also print the 510 bits of every burst, in hexadecimal (with `mac`, also the
    /// information bits of the blocks).
    pub bits: bool,
    /// Print every lower MAC block.
    pub mac: bool,
    /// Print every upper MAC TM-SDU (with LLC and layer 3) and the ACCESS-DEFINEs.
    pub upper: bool,
    /// Print the traffic: start of the segments, TCH and STCH blocks (with `bits` also the
    /// TCH bits), channel allocations.
    pub traffic: bool,
    /// Folder in which to write the TCH blocks of each call.
    pub tch_dir: Option<PathBuf>,
    /// Directory to write each call's decoded ACELP audio (8 kHz WAV).
    pub wav_dir: Option<PathBuf>,
    /// Follow the calls assigned to another carrier (the multi-carrier trunk tracker): a
    /// VFO is tuned to each traffic carrier and its ACELP voice is decoded per call.
    pub trunk: bool,
}

/// Bits in hexadecimal, four per digit (the last one padded with zeros).
fn hex(bits: &[u8]) -> String {
    bits.chunks(4)
        .map(|c| {
            let v = c
                .iter()
                .enumerate()
                .fold(0u32, |a, (i, b)| a | u32::from(*b) << (3 - i));
            char::from_digit(v, 16)
                .expect("four bits")
                .to_ascii_uppercase()
        })
        .collect()
}

fn print_block(b: &MacBlock, bits: bool) {
    let time = b.time.map_or_else(|| "-".repeat(17), |t| t.to_string());
    let chan = match b.half {
        0 => b.channel.label().to_string(),
        h => format!("{}.{h}", b.channel.label()),
    };
    let tch = b.channel == Channel::Tch;
    let state = if tch {
        "traffic".to_string()
    } else if b.ok {
        format!("ok {}", b.corrected)
    } else {
        "error".to_string()
    };
    // For traffic the content is the ACCESS-ASSIGN, already in the AACH line.
    let content = b
        .content
        .filter(|_| !tch)
        .map_or(String::new(), |c| format!("  {}", c.summary()));
    let info = if bits && b.ok {
        format!("  type1 {}", hex(&b.info))
    } else if bits && tch {
        format!("  tch {}", hex(&b.info))
    } else {
        String::new()
    };
    println!(
        "{:10.5} s  slot {:>6}  {time}  {chan:<8} {state:<8}{content}{info}",
        b.at_s, b.slot
    );
}

/// The line of a TM-SDU: address and MAC, then LLC, layer 3 and (with `bits`) the bits.
pub fn sdu_line(s: &TmSdu, sysinfo: Option<&SysInfo>, bits: bool) -> String {
    let mut mac = format!("TM-SDU  {}", s.address_text());
    if s.channel == Channel::Stch {
        mac += "  STCH";
    }
    if s.fragments > 1 {
        mac += &format!("  {} fragments", s.fragments);
    }
    if s.encrypted() {
        mac += &format!("  encrypted {}", s.encryption_mode);
    }
    if let Some(g) = s.slot_grant {
        mac += &format!("  grant {}/{}", g.capacity, g.offset);
    }
    if let Some(ca) = s.chan_alloc {
        mac += &format!("  {}", ca.summary(sysinfo));
    }
    let llc = match (&s.llc, s.encrypted()) {
        (Some(l), _) => l.summary(),
        (None, true) => "encrypted content".into(),
        // A MAC-RESOURCE that only carries a slot grant has no TM-SDU.
        (None, false) if s.bits.is_empty() => "no TM-SDU".into(),
        (None, false) => "LLC unreadable".into(),
    };
    let l3 =
        s.l3.as_ref()
            .map_or_else(|| "-".to_string(), |l| l.summary());
    let tm = if bits {
        format!(" | tm {}", hex(&s.bits))
    } else {
        String::new()
    };
    format!("{mac} | {llc} | {l3}{tm}")
}

/// Kind of a message line: printed always, like `CALL`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MessageKind {
    Sds,
    Status,
    Mm,
    Mle,
    Sndcp,
}

impl MessageKind {
    pub fn label(self) -> &'static str {
        match self {
            MessageKind::Sds => "SDS",
            MessageKind::Status => "STATUS",
            MessageKind::Mm => "MM",
            MessageKind::Mle => "MLE",
            MessageKind::Sndcp => "SNDCP",
        }
    }
}

/// The message line of a TM-SDU with a D-SDS-DATA, a D-STATUS, an MM, an MLE (all but the
/// periodic D-NWRK-BROADCAST and D-NWRK-BROADCAST EXTENSION) or an SNDCP PDU: the same layer 3
/// text as the `--upper` line, without the discriminator.
pub fn message_line(s: &TmSdu) -> Option<(MessageKind, String)> {
    let (kind, text) = match s.l3.as_ref()? {
        L3::Cmce(c @ Cmce::SdsData(_)) => (MessageKind::Sds, c.summary()),
        L3::Cmce(c @ Cmce::Status(_)) => (MessageKind::Status, c.summary()),
        L3::Mm(m) => (MessageKind::Mm, m.detail()),
        L3::Mle(m) if m.is_event() => (MessageKind::Mle, m.detail()),
        L3::Sndcp(sn) => (MessageKind::Sndcp, sn.summary()),
        _ => return None,
    };
    Some((
        kind,
        format!(
            "{}  {}  {text}",
            prefix(s.at_s, s.slot, s.time),
            kind.label()
        ),
    ))
}

/// How many message lines of each kind.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct MessageCount {
    pub sds: usize,
    pub status: usize,
    pub mm: usize,
    pub mle: usize,
    pub sndcp: usize,
}

impl MessageCount {
    fn add(&mut self, kind: MessageKind) {
        match kind {
            MessageKind::Sds => self.sds += 1,
            MessageKind::Status => self.status += 1,
            MessageKind::Mm => self.mm += 1,
            MessageKind::Mle => self.mle += 1,
            MessageKind::Sndcp => self.sndcp += 1,
        }
    }
}

fn print_upper(e: &UpperEvent, sysinfo: Option<&SysInfo>, bits: bool) {
    let (at_s, slot, time, text) = match e {
        UpperEvent::Sdu(s) => (s.at_s, s.slot, s.time, sdu_line(s, sysinfo, bits)),
        UpperEvent::AccessDefine {
            at_s,
            slot,
            time,
            define,
        } => (*at_s, *slot, *time, define.summary()),
    };
    let time = time.map_or_else(|| "-".repeat(17), |t| t.to_string());
    println!("{at_s:10.5} s  slot {slot:>6}  {time}  {text}");
}

/// Prefix of a line: instant, timeslot, TDMA time.
fn prefix(at_s: f64, slot: u64, time: Option<heterodyne_decoders::tetra::TdmaTime>) -> String {
    let time = time.map_or_else(|| "-".repeat(17), |t| t.to_string());
    format!("{at_s:10.5} s  slot {slot:>6}  {time}")
}

/// The lines of a traffic event (`TRAFFIC` at the end of a segment always, the others with
/// `--traffic`).
pub fn traffic_line(e: &TrafficEvent, sysinfo: Option<&SysInfo>, bits: bool) -> Option<String> {
    let opt = |v: Option<String>| v.unwrap_or_else(|| "-".into());
    Some(match e {
        TrafficEvent::Start(s) => format!(
            "{}  TRAFFIC START  TN {}  usage {}  {}",
            prefix(s.first_s, s.first_slot, s.first_time),
            s.tn,
            s.marker,
            s.owner()
        ),
        TrafficEvent::Block {
            at_s,
            slot,
            time,
            channel,
            half,
            marker,
            bits: b,
        } => {
            let chan = match half {
                0 => channel.label().to_string(),
                h => format!("{}.{h}", channel.label()),
            };
            let tn = time.map_or(0, |t| t.tn);
            let uso =
                marker.map_or_else(|| "outside traffic".to_string(), |m| format!("usage {m}"));
            let hex_bits = if bits && *channel == Channel::Tch {
                format!(" | tch {}", hex(b))
            } else {
                String::new()
            };
            format!(
                "{}  {chan:<6}  TN {tn}  {uso}{hex_bits}",
                prefix(*at_s, *slot, *time)
            )
        }
        TrafficEvent::Alloc(a) => format!(
            "{}  ALLOCATION  call {}  SSI {}{}  {}  {} carrier",
            prefix(a.at_s, a.slot, a.time),
            opt(a.call.map(|c| c.to_string())),
            opt(a.ssi.map(|c| c.to_string())),
            a.marker.map_or(String::new(), |m| format!("  usage {m}")),
            a.alloc.summary(sysinfo),
            if a.this_carrier { "this" } else { "other" }
        ),
        TrafficEvent::End(s) => format!(
            "{}  TRAFFIC  {s}",
            prefix(s.first_s, s.first_slot, s.first_time)
        ),
    })
}

/// Writes the TCH blocks of the traffic segments, one file per call (or per usage marker
/// without a call): one line per block with instant, counted timeslot, TN, half slot
/// (0 full, 2 second) and the descrambled bits in hexadecimal.
struct TchWriter {
    dir: PathBuf,
    started: HashSet<PathBuf>,
}

impl TchWriter {
    fn new(dir: &Path) -> Result<TchWriter> {
        std::fs::create_dir_all(dir)?;
        Ok(TchWriter {
            dir: dir.to_path_buf(),
            started: HashSet::new(),
        })
    }

    fn write(&mut self, s: &Segment) -> Result<()> {
        if s.blocks.is_empty() {
            return Ok(());
        }
        let name = match s.call {
            Some(c) => format!("call_{c}.tch"),
            None => format!("marker_{}_no_call.tch", s.marker),
        };
        let path = self.dir.join(name);
        let first = self.started.insert(path.clone());
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .write(true)
            .append(!first)
            .truncate(first)
            .open(&path)?;
        for b in &s.blocks {
            writeln!(
                f,
                "{:.5} {} TN{} {} {}",
                b.at_s,
                b.slot,
                s.tn,
                b.half,
                hex(&b.bits)
            )?;
        }
        Ok(())
    }
}

fn print_call(c: &Call) {
    let time = c
        .first_time
        .map_or_else(|| "-".repeat(17), |t| t.to_string());
    println!("{:10.5} s  {time}  CALL  {c}", c.first_s);
}

/// Decode a call's TCH blocks into ACELP speech and write it as an 8 kHz WAV.
fn write_call_wav(c: &Call, dir: &Path) -> Result<()> {
    write_tch_wav(c.id, &c.tch, dir)
}

/// Decode `blocks` (TCH) into ACELP speech and write it as an 8 kHz WAV named after the call.
fn write_tch_wav(id: u16, blocks: &[TchBlock], dir: &Path) -> Result<()> {
    if blocks.is_empty() {
        return Ok(());
    }
    let mut dec = AcelpDecoder::new();
    let mut pcm = Vec::new();
    for block in blocks {
        let frames = if block.half == 0 {
            decode_tch_full(&block.bits)
        } else {
            decode_tch_half(&block.bits)
        };
        for (frame, &bfi) in frames.frames.iter().zip(&frames.bfi) {
            let mut out = [0i16; 240];
            dec.decode(frame, bfi, &mut out);
            pcm.extend(out.iter().map(|&s| f32::from(s) / 32768.0));
        }
    }
    if pcm.is_empty() {
        return Ok(());
    }
    let path = dir.join(format!("call_{id}.wav"));
    let mut w = WavWriter::create(&path, 8000)?;
    w.write(&pcm)?;
    w.finish()?;
    Ok(())
}

/// Number of VFOs available for the voice channels of the trunk tracker.
const TRUNK_MAX_CHANNELS: usize = 4;

/// Seconds of band history fed to a newly started traffic carrier, so its burst sync locks
/// before the call's first voice (as in the app).
const PREROLL_S: f64 = 1.1;

/// A traffic carrier that delivers no TCH block of a followed call for this long is closed:
/// it covers a release (D-RELEASE) that was not decoded.
const TRAFFIC_IDLE_S: f64 = 30.0;

/// The multi-carrier trunk tracker in the `cli`: follows the calls assigned to another
/// carrier, runs one [`TrafficRun`] per traffic carrier in use and collects each call's TCH
/// blocks by its usage marker, so the ACELP voice can be written per call.
struct Trunk {
    tracker: Tracker,
    runs: HashMap<u16, TrafficRun>,
    /// Per carrier: usage marker → call id.
    markers: HashMap<u16, HashMap<u8, u16>>,
    /// Per carrier: the sample count of its last follow or TCH block.
    active_at: HashMap<u16, u64>,
    /// Per call: the TCH blocks collected on the traffic carrier.
    voice: HashMap<u16, Vec<TchBlock>>,
    /// Recent wideband samples, to pre-roll a newly started traffic carrier.
    history: VecDeque<Cf32>,
    history_cap: usize,
    /// Samples processed so far.
    samples: u64,
    sample_rate: f64,
    center_freq: f64,
}

impl Trunk {
    fn new(sample_rate: f64, center_freq: f64) -> Trunk {
        Trunk {
            tracker: Tracker::new(TRUNK_MAX_CHANNELS),
            runs: HashMap::new(),
            markers: HashMap::new(),
            active_at: HashMap::new(),
            voice: HashMap::new(),
            history: VecDeque::new(),
            history_cap: (sample_rate * PREROLL_S) as usize,
            samples: 0,
            sample_rate,
            center_freq,
        }
    }

    fn set_sysinfo(&mut self, si: SysInfo) {
        self.tracker.set_sysinfo(si);
    }

    /// A TM-SDU of the control carrier: registers/releases the calls and prints the actions.
    fn sdu(&mut self, sdu: &TmSdu) {
        let mut actions = Vec::new();
        self.tracker.push(sdu, &mut actions);
        for action in actions {
            match action {
                Action::Follow(f) => {
                    if !self.runs.contains_key(&f.carrier) {
                        let offset = f.freq_hz - self.center_freq;
                        match TrafficRun::start(self.sample_rate, offset) {
                            Ok(mut run) => {
                                // The segments recovered by the pre-roll belong to earlier
                                // traffic: they are discarded.
                                if !self.history.is_empty() {
                                    run.process(self.history.make_contiguous(), &mut Vec::new());
                                }
                                self.runs.insert(f.carrier, run);
                            }
                            Err(e) => {
                                println!(
                                    "TRUNK  not following carrier {} ({:.4} MHz): {e}",
                                    f.carrier,
                                    f.freq_hz / 1e6
                                );
                                continue;
                            }
                        }
                    }
                    self.active_at.insert(f.carrier, self.samples);
                    self.markers
                        .entry(f.carrier)
                        .or_default()
                        .insert(f.marker, f.call);
                    println!(
                        "TRUNK  following call {} on carrier {} ({:.4} MHz)  TN {}  usage {}",
                        f.call,
                        f.carrier,
                        f.freq_hz / 1e6,
                        timeslot_list(f.timeslots),
                        f.marker
                    );
                }
                Action::Drop { call } => {
                    println!("TRUNK  releasing call {call}");
                    self.release(call);
                }
            }
        }
    }

    /// Releases a call: its usage marker goes away, and so does the receiver of a carrier no
    /// other call uses.
    fn release(&mut self, call: u16) {
        for m in self.markers.values_mut() {
            m.retain(|_, c| *c != call);
        }
        let unused: Vec<u16> = self
            .runs
            .keys()
            .filter(|carrier| self.markers.get(carrier).is_none_or(HashMap::is_empty))
            .copied()
            .collect();
        for carrier in unused {
            self.close_carrier(carrier);
        }
    }

    /// A wideband block: feeds it to every traffic carrier and collects the TCH voice as
    /// the blocks arrive.
    fn process(&mut self, block: &[Cf32]) {
        let mut events = Vec::new();
        for (carrier, run) in self.runs.iter_mut() {
            events.clear();
            run.process(block, &mut events);
            if collect_tch(*carrier, &mut events, &self.markers, &mut self.voice) {
                self.active_at.insert(*carrier, self.samples);
            }
        }
        if self.history_cap > 0 {
            self.history.extend(block);
            let excess = self.history.len().saturating_sub(self.history_cap);
            self.history.drain(..excess);
        }
        self.samples += block.len() as u64;
        let idle = (TRAFFIC_IDLE_S * self.sample_rate) as u64;
        let stale: Vec<u16> = self
            .runs
            .keys()
            .filter(|carrier| {
                let at = self.active_at.get(carrier).copied().unwrap_or(0);
                self.samples.saturating_sub(at) > idle
            })
            .copied()
            .collect();
        for carrier in stale {
            println!("TRUNK  carrier {carrier} idle for {TRAFFIC_IDLE_S:.0} s: closing it");
            self.close_carrier(carrier);
        }
    }

    /// Stops the receiver of a carrier: its last TCH blocks still go to their calls, then
    /// the carrier and its usage markers are forgotten. The collected voice is kept.
    fn close_carrier(&mut self, carrier: u16) {
        if let Some(mut run) = self.runs.remove(&carrier) {
            let mut events = Vec::new();
            run.finish(&mut events);
            collect_tch(carrier, &mut events, &self.markers, &mut self.voice);
        }
        self.markers.remove(&carrier);
        self.active_at.remove(&carrier);
    }

    /// End of the stream: finishes the runs and the tracker.
    fn finish(&mut self) {
        let carriers: Vec<u16> = self.runs.keys().copied().collect();
        for carrier in carriers {
            if let Some(run) = self.runs.get_mut(&carrier) {
                let mut events = Vec::new();
                run.finish(&mut events);
                collect_tch(carrier, &mut events, &self.markers, &mut self.voice);
            }
        }
        self.tracker.finish(&mut Vec::new());
    }

    /// Number of traffic carrier receivers running.
    #[cfg(test)]
    fn traffic_runs(&self) -> usize {
        self.runs.len()
    }

    /// The collected TCH blocks per call.
    fn voice(&self) -> &HashMap<u16, Vec<TchBlock>> {
        &self.voice
    }
}

/// Moves the TCH blocks of a carrier's traffic events to the voice of the call that owns
/// their usage marker. True when at least one block belonged to a followed call.
fn collect_tch(
    carrier: u16,
    events: &mut Vec<TrafficEvent>,
    markers: &HashMap<u16, HashMap<u8, u16>>,
    voice: &mut HashMap<u16, Vec<TchBlock>>,
) -> bool {
    let mut any = false;
    for event in events.drain(..) {
        let TrafficEvent::Block {
            at_s,
            slot,
            time,
            channel: Channel::Tch,
            half,
            marker: Some(marker),
            bits,
        } = event
        else {
            continue;
        };
        let Some(call) = markers.get(&carrier).and_then(|m| m.get(&marker)).copied() else {
            continue;
        };
        any = true;
        voice.entry(call).or_default().push(TchBlock {
            at_s,
            slot,
            time,
            half,
            bits,
        });
    }
    any
}

/// Timeslot list of a bitmap (one bit per timeslot, TN 1 to 4, most significant first).
fn timeslot_list(bits: u8) -> String {
    let list: Vec<String> = (0..4)
        .filter(|i| bits >> (3 - i) & 1 == 1)
        .map(|i| (i + 1).to_string())
        .collect();
    if list.is_empty() {
        "-".into()
    } else {
        list.join("+")
    }
}

fn print_burst(b: &Burst, bits: bool) {
    let freq = b
        .freq_field_errors
        .map_or(String::new(), |e| format!("  freq field {e}"));
    let hex = if bits {
        format!("  {}", b.hex())
    } else {
        String::new()
    };
    println!(
        "{:10.5} s  slot {:>6}  {:<6}  training {}{freq}{hex}",
        b.at_s,
        b.slot,
        b.kind.label(),
        b.training_errors
    );
}

fn print_summary(stats: &Stats) {
    let s = &stats.sync;
    let jumps = if stats.alias_jumps > 0 {
        format!(", 4500 Hz jumps {}", stats.alias_jumps)
    } else {
        String::new()
    };
    println!(
        "Modem      {} symbols, carrier {:+.0} Hz, quality {:.2}{jumps}",
        stats.symbols, stats.freq_offset_hz, stats.quality
    );
    println!(
        "Burst      {}: SB {}, NDB {}, NDB_SF {}; lost timeslots {}; locks {}, read back before the lock {}, one-symbol shifts {}",
        s.bursts(),
        s.sync,
        s.normal,
        s.split,
        s.lost,
        s.locks,
        s.recovered,
        s.slips
    );
    println!(
        "Errors     training {} bits; SB frequency field {} bits out of {}",
        s.training_errors,
        s.freq_field_errors,
        80 * s.sync
    );
}

fn print_upper_summary(
    upper: &UpperMac,
    sysinfo: Option<&SysInfo>,
    cell: Option<Cell>,
    calls: usize,
) {
    let s = upper.stats();
    let list = |v: &[(&str, u64)]| -> String {
        v.iter()
            .map(|(n, c)| format!("{n} {c}"))
            .collect::<Vec<_>>()
            .join(", ")
    };
    println!(
        "Upper MAC  TM-SDU {} ({} reassembled from {} blocks), lost fragmentations {}, fragments without start {}, encrypted {}",
        s.sdus, s.reassembled, s.fragment_blocks, s.lost, s.orphans, s.encrypted
    );
    if !s.pdus.is_empty() {
        println!("           PDU {}", list(&s.pdus));
    }
    if !s.llc.is_empty() {
        println!("LLC        {}; FCS errors {}", list(&s.llc), s.fcs_errors);
    }
    if !s.l3.is_empty() {
        println!("Layer 3    {}", list(&s.l3));
    }
    if let Some(t) = upper.network_time() {
        println!("Net time   {t}");
    }
    if let (Some(load), Some(reselection)) = (upper.network_load(), upper.network_reselection()) {
        println!("Network    cell load {load}/3, reselection 0x{reselection:04X}");
    }
    let mut cells: Vec<_> = upper.neighbours().collect();
    if !cells.is_empty() {
        cells.sort_by_key(|c| (c.location_area, c.carrier));
        let foreign = cell.map_or(0, |cell| {
            cells
                .iter()
                .filter(|c| cell.same_network(c.mcc, c.mnc) == Some(false))
                .count()
        });
        let coherence = if foreign == 0 {
            "coherent network".to_string()
        } else {
            format!("{foreign} from another network")
        };
        println!("Neighbours {} cells, {coherence}", cells.len());
        for c in cells {
            let freq = sysinfo.map_or(String::new(), |si| {
                format!(" = {:.4} MHz", c.downlink_hz(si.band, si.offset) / 1e6)
            });
            let la = c
                .location_area
                .map_or_else(|| "-".to_string(), |l| l.to_string());
            let network = match (c.mcc, c.mnc) {
                (Some(mcc), Some(mnc)) => format!(
                    "  network {mcc}/{mnc} {}",
                    match cell.map(|cell| cell.same_network(c.mcc, c.mnc)) {
                        Some(Some(true)) => "same network",
                        Some(Some(false)) => "OTHER NETWORK",
                        _ => "",
                    }
                ),
                _ => String::new(),
            };
            println!(
                "           LA {la:>5}  carrier {}{freq}  cell {}{network}",
                c.carrier, c.id
            );
            let mut detail = vec![
                format!("load {}", c.load),
                format!("reselection {}", c.reselection),
                if c.synchronised {
                    "synchronised".to_string()
                } else {
                    "not synchronised".to_string()
                },
            ];
            if let Some(extension) = c.carrier_extension {
                detail.push(format!("extension 0x{extension:03X}"));
            }
            if let Some(value) = c.max_tx_power {
                detail.push(format!("TX max {value}"));
            }
            if let Some(value) = c.min_rx_level {
                detail.push(format!("RxLev min {value}"));
            }
            if let Some(value) = c.subscriber_class {
                detail.push(format!("class 0x{value:04X}"));
            }
            if let Some(value) = c.services {
                detail.push(format!("services 0x{value:03X}"));
            }
            if let Some(value) = c.timeshare {
                detail.push(format!("timeshare {value}"));
            }
            if let Some(value) = c.frame_offset {
                detail.push(format!("frame offset {value}"));
            }
            println!("             {}", detail.join(", "));
        }
    }
    println!("Calls      {calls}");
}

fn print_traffic_summary(t: &TrafficTracker) {
    let s = t.stats();
    println!(
        "Traffic    segments {}, TCH {} full and {} halves (outside a segment {}), STCH {}; allocations on this carrier {}, on others {}",
        s.segments, s.full, s.halves, s.outside, s.stolen, s.allocations_here, s.allocations_other
    );
}

/// "yes"/"no" for the boolean fields of the printouts.
fn yes_no(value: bool) -> &'static str {
    if value { "yes" } else { "no" }
}

fn print_mac_summary(mac: &LowerMac) {
    let s: &MacStats = mac.stats();
    match mac.cell() {
        Some(c) => {
            println!(
                "Cell       MCC {}  MNC {}  colour {}  system code {}",
                c.mcc, c.mnc, c.colour_code, c.system_code
            );
            println!(
                "           extended CC {:08X}, sharing mode {}, reserved frames {}, service level {}, neighbour broadcast {}",
                c.extended_colour_code,
                c.sharing_mode,
                c.reserved_frames,
                c.cell_service_level,
                c.neighbour_broadcast
            );
            println!(
                "           user plane DTX {}, frame 18 extension {}, late entry {}",
                yes_no(c.u_plane_dtx),
                yes_no(c.frame18_extension),
                yes_no(c.late_entry)
            );
        }
        None => println!("Cell       no BSCH read"),
    }
    if let Some(si) = mac.sysinfo() {
        let hf = si.hyperframe.map_or_else(
            || format!("CCK {}", si.cck_id.unwrap_or(0)),
            |h| format!("hyperframe {h}"),
        );
        println!(
            "Sysinfo    carrier {} band {} = {:.4} MHz  LA {}  {hf}",
            si.main_carrier,
            si.band,
            si.downlink_hz() / 1e6,
            si.location_area
        );
        println!(
            "           duplex {}, reverse {}, common SCCH {}, MS TX {}, RxLev access {}, access parameter {}, DL timeout {}",
            si.duplex_spacing,
            yes_no(si.reverse),
            si.common_scch,
            si.ms_tx_power,
            si.rxlev_access_min,
            si.access_parameter,
            si.radio_downlink_timeout
        );
        println!(
            "           subscriber class 0x{:04X}, option {}/0x{:05X}",
            si.subscriber_class, si.option_field, si.option_value
        );
        println!("Services   {}", si.services_list());
        let caps = si.capabilities();
        println!(
            "           voice {}, circuit data {}, SNDCP {}, encryption {}, advanced link {}",
            yes_no(caps.voice),
            yes_no(caps.circuit_data),
            yes_no(caps.sndcp),
            yes_no(caps.encryption),
            yes_no(caps.advanced_link)
        );
        if !si.service(10) {
            println!("           without {}", SERVICE_NAMES[10]);
        }
    }
    let ber = if s.coded_bits > 0 {
        format!(" ({:.1e})", s.corrected as f64 / s.coded_bits as f64)
    } else {
        String::new()
    };
    let halves = if s.stolen > 0 || s.traffic_halves > 0 {
        format!(
            " full and {} halves, STCH {} out of {}",
            s.traffic_halves, s.stolen_ok, s.stolen
        )
    } else {
        String::new()
    };
    println!(
        "MAC        BSCH {} of {}, AACH {} of {}, SCH/HD and BNCH {} of {}, SCH/F {} of {}, traffic {}{halves}",
        s.bsch_ok,
        s.bsch,
        s.aach_ok,
        s.aach,
        s.half_slots_ok,
        s.half_slots,
        s.full_slots_ok,
        s.full_slots,
        s.traffic
    );
    println!(
        "           time not as expected {}, cell changes {}, undecoded bursts {}; corrected bits: Viterbi {} of {}{ber}, AACH {}",
        s.time_mismatches, s.cell_changes, s.undecoded, s.corrected, s.coded_bits, s.aach_corrected
    );
    if !s.pdus.is_empty() {
        let list: Vec<String> = s.pdus.iter().map(|(n, c)| format!("{n} {c}")).collect();
        println!("PDU        {}", list.join(", "));
    }
}

/// TETRA from an IQ channel (SigMF recording, WAV IQ or receiver).
pub fn tetra(spec: &SourceSpec, tuning: &Tuning, options: &Options) -> Result<()> {
    if options.duration_s.is_some_and(|d| d.is_nan() || d <= 0.0) {
        bail!("the duration must be positive");
    }
    let mut source = open(spec, tuning, FileOptions::default())?;
    let info = source.info().clone();
    let channel_hz = match options.channel_hz {
        Some(f) => f,
        None if info.live => bail!("a receiver requires --channel"),
        None => info.center_freq,
    };
    let mut rx = TetraReceiver::new(
        info.sample_rate,
        channel_hz - info.center_freq,
        options.bandwidth_hz,
    )?;
    println!(
        "Source     {}   centre {:.4} MHz   {:.1} kS/s",
        info.name,
        info.center_freq / 1e6,
        info.sample_rate / 1e3
    );
    println!(
        "Channel    {:.4} MHz   {:.1} kHz wide   TETRA pi/4-DQPSK 18 kbaud",
        channel_hz / 1e6,
        options.bandwidth_hz / 1e3
    );

    let seconds = options
        .duration_s
        .or(info.live.then_some(LIVE_DEFAULT_SECONDS));
    let wanted = seconds.map(|s| (s * info.sample_rate).round() as u64);
    let mut block = vec![Cf32::default(); BLOCK];
    let mut samples = 0u64;
    let mut got = Vec::new();
    let mut mac = LowerMac::new();
    let mut upper = UpperMac::new();
    let mut tracker = CallTracker::new();
    let mut traffic = TrafficTracker::new();
    let mut tch = options.tch_dir.as_deref().map(TchWriter::new).transpose()?;
    let mut blocks = Vec::new();
    let mut events = Vec::new();
    let mut tevents = Vec::new();
    let mut closed = Vec::new();
    let mut calls = 0usize;
    let mut messages = MessageCount::default();
    let mut all_calls: Vec<Call> = Vec::new();
    let mut failed: Option<anyhow::Error> = None;
    // The last SYSINFO in block order (the one of the lower MAC may come from the
    // second block of the same burst): it gives band and offset of the allocations.
    let mut sysinfo: Option<SysInfo> = None;
    // The multi-carrier trunk tracker, if requested: it follows the calls on another carrier.
    let mut trunk = options
        .trunk
        .then(|| Trunk::new(info.sample_rate, info.center_freq));
    let show = options.bursts || options.bits;
    // The traffic events: the lines, and the finished segments to the calls (before the PDU
    // that closes them, so the D-RELEASE closes the call with its traffic).
    let mut traffic_out = |tevents: &mut Vec<TrafficEvent>,
                           tracker: &mut CallTracker,
                           sysinfo: Option<&SysInfo>,
                           failed: &mut Option<anyhow::Error>| {
        for e in tevents.drain(..) {
            let end = matches!(e, TrafficEvent::End(_));
            if (options.traffic || end)
                && let Some(line) = traffic_line(&e, sysinfo, options.bits)
            {
                println!("{line}");
            }
            if let TrafficEvent::End(s) = &e {
                tracker.traffic(s);
                if let Some(w) = tch.as_mut()
                    && let Err(err) = w.write(s)
                {
                    failed.get_or_insert(err);
                }
            }
        }
    };
    let mut handle =
        |got: &mut Vec<Burst>, failed: &mut Option<anyhow::Error>, trunk: &mut Option<Trunk>| {
            for b in got.drain(..) {
                if show {
                    print_burst(&b, options.bits);
                }
                mac.push(&b, &mut blocks);
                for blk in blocks.drain(..) {
                    if options.mac {
                        print_block(&blk, options.bits);
                    }
                    if let Some(Content::Mac(MacPdu::SysInfo(si))) = blk.content {
                        sysinfo = Some(si);
                        traffic.set_sysinfo(si);
                        if let Some(trunk) = trunk.as_mut() {
                            trunk.set_sysinfo(si);
                        }
                    }
                    traffic.block(&blk, &mut tevents);
                    traffic_out(&mut tevents, &mut tracker, sysinfo.as_ref(), failed);
                    upper.push(&blk, &mut events);
                    for e in events.drain(..) {
                        if options.upper {
                            print_upper(&e, sysinfo.as_ref(), options.bits);
                        }
                        if let UpperEvent::Sdu(s) = &e {
                            if let Some((kind, line)) = message_line(s) {
                                messages.add(kind);
                                println!("{line}");
                            }
                            traffic.sdu(s, &mut tevents);
                            traffic_out(&mut tevents, &mut tracker, sysinfo.as_ref(), failed);
                            tracker.push(s, &mut closed);
                            if let Some(trunk) = trunk.as_mut() {
                                trunk.sdu(s);
                            }
                        }
                        for c in closed.drain(..) {
                            print_call(&c);
                            all_calls.push(c);
                            calls += 1;
                        }
                    }
                }
            }
        };
    while wanted.is_none_or(|w| samples < w) {
        let room = wanted.map_or(BLOCK as u64, |w| (w - samples).min(BLOCK as u64));
        let n = source.read(&mut block[..room as usize])?;
        if n == 0 {
            break;
        }
        rx.process(&block[..n], &mut got);
        handle(&mut got, &mut failed, &mut trunk);
        if let Some(trunk) = trunk.as_mut() {
            trunk.process(&block[..n]);
        }
        samples += n as u64;
    }
    rx.finish(&mut got);
    handle(&mut got, &mut failed, &mut trunk);
    mac.finish();
    upper.finish();
    traffic.finish(&mut tevents);
    traffic_out(&mut tevents, &mut tracker, sysinfo.as_ref(), &mut failed);
    if let Some(err) = failed {
        return Err(err.context("writing the TCH blocks"));
    }
    tracker.finish(&mut closed);
    for c in closed.drain(..) {
        print_call(&c);
        all_calls.push(c);
        calls += 1;
    }
    // Finish the trunk tracker: the last segments of the traffic carriers.
    if let Some(trunk) = trunk.as_mut() {
        trunk.finish();
    }
    // Write each call's decoded ACELP audio, if requested.
    if let Some(dir) = options.wav_dir.as_deref() {
        std::fs::create_dir_all(dir)?;
        let mut wavs = 0usize;
        for c in &all_calls {
            if c.tch.is_empty() {
                continue;
            }
            if let Err(err) = write_call_wav(c, dir) {
                return Err(err.context("writing the audio"));
            }
            wavs += 1;
        }
        // The calls followed on another carrier: their voice comes from the trunk tracker.
        if let Some(trunk) = trunk.as_ref() {
            for (call, blocks) in trunk.voice() {
                if blocks.is_empty() {
                    continue;
                }
                if let Err(err) = write_tch_wav(*call, blocks, dir) {
                    return Err(err.context("writing the audio"));
                }
                wavs += 1;
            }
        }
        println!("Audio      {wavs} calls in {}", dir.display());
    }

    println!(
        "Duration   {:.2} s of signal",
        samples as f64 / info.sample_rate
    );
    if source.dropped_samples() > 0 {
        println!(
            "Lost       {} samples dropped while receiving",
            source.dropped_samples()
        );
    }
    let stats = rx.stats();
    print_summary(&stats);
    print_mac_summary(&mac);
    print_upper_summary(&upper, mac.sysinfo().as_ref(), mac.cell(), calls);
    println!(
        "Messages   SDS {}, STATUS {}, MM {}, MLE {}, SNDCP {}",
        messages.sds, messages.status, messages.mm, messages.mle, messages.sndcp
    );
    print_traffic_summary(&traffic);
    if stats.sync.bursts() == 0 {
        bail!("no TETRA burst on {:.4} MHz", channel_hz / 1e6);
    }
    Ok(())
}

/// Bits differing between a received burst and the expected one, if they are the same burst
/// (same type, instant within half a symbol).
fn compare(want: &TetraBurstTruth, got: &Burst) -> Option<usize> {
    let close = (got.at_s - want.start_s).abs() < 0.5 / heterodyne_sim::TETRA_BAUD;
    (close && got.kind.label() == want.kind).then(|| {
        want.bits
            .iter()
            .zip(&got.bits)
            .filter(|(a, b)| a != b)
            .count()
    })
}

/// True if a decoded block is the expected one: same burst, channel, half slot and TDMA
/// time, and (outside traffic) right CRC and same information bits.
fn same_block(want: &TetraBlockTruth, burst: &TetraBurstTruth, got: &MacBlock) -> bool {
    let close = (got.at_s - burst.start_s).abs() < 0.5 / heterodyne_sim::TETRA_BAUD;
    let time = got.time.map(|t| (t.tn, t.fn_, t.mn));
    close
        && got.channel.label() == want.channel
        && got.half == want.half
        && time == Some(want.time)
        && (want.channel == "TCH" || (got.ok && got.info == want.info))
}

/// True if the layer 3 read is the expected one.
fn same_l3(want: &TetraL3Truth, got: Option<&L3>) -> bool {
    let cmce = match got {
        Some(L3::Cmce(c)) => Some(c),
        _ => None,
    };
    let ssi = |p: Option<heterodyne_decoders::tetra::l3::Party>| p.and_then(|p| p.ssi());
    match want {
        TetraL3Truth::None => got.is_none(),
        TetraL3Truth::Mm(t) => matches!(got, Some(L3::Mm(m)) if m.pdu_type() == *t),
        TetraL3Truth::MleOther(t) => matches!(got, Some(L3::Mle(m)) if m.pdu_type() == *t),
        TetraL3Truth::NwrkBroadcast { cells, time_2s } => match got {
            Some(L3::Mle(Mle::NwrkBroadcast(b))) => {
                b.time.map(|t| t.utc_2s) == *time_2s
                    && b.cells.len() == cells.len()
                    && b.cells
                        .iter()
                        .zip(cells)
                        .all(|(c, w)| (c.id, c.carrier, c.location_area) == *w)
            }
            _ => false,
        },
        TetraL3Truth::Setup {
            call,
            calling,
            group,
        } => matches!(cmce, Some(Cmce::Setup(s))
            if s.call == *call && ssi(s.calling) == *calling && s.service.group() == *group),
        TetraL3Truth::Connect { call } => matches!(cmce, Some(Cmce::Connect(c)) if c.call == *call),
        TetraL3Truth::TxGranted { call, grant, party } => matches!(cmce, Some(Cmce::TxGranted(t))
            if t.call == *call && t.grant == *grant && ssi(t.transmitting) == *party),
        TetraL3Truth::TxCeased { call } => {
            matches!(cmce, Some(Cmce::TxCeased(t)) if t.call == *call)
        }
        TetraL3Truth::Release {
            call,
            cause,
            notification,
        } => {
            cmce == Some(&Cmce::Release {
                call: *call,
                cause: *cause,
                notification: *notification,
            })
        }
        TetraL3Truth::Sds { calling, data } => matches!(cmce, Some(Cmce::SdsData(d))
            if ssi(d.calling) == Some(*calling) && d.data == *data),
    }
}

/// True if a TM-SDU read is the expected one: time, address, encryption, fragments, channel
/// allocation, grant, bits, LLC, TL-SDU and layer 3.
fn same_sdu(want: &TetraSduTruth, got: &TmSdu) -> bool {
    let address = match (want.addr_type, got.address) {
        (1, Address::Ssi(s)) | (3, Address::Ussi(s)) | (4, Address::Smi(s)) => s == want.ssi,
        (2, Address::EventLabel(e)) => Some(e) == want.label && got.ssi == Some(want.ssi),
        (5, Address::SsiEvent(s, e)) | (7, Address::SmiEvent(s, e)) => {
            s == want.ssi && Some(e) == want.label
        }
        (6, Address::SsiUsage(s, u)) => s == want.ssi && Some(u16::from(u)) == want.label,
        _ => false,
    };
    let time = got.time.map(|t| (t.tn, t.fn_, t.mn));
    let llc = got.llc.as_ref();
    address
        && time == Some(want.time)
        && got.encryption_mode == want.encryption
        && got.fragments == want.fragments
        && got.chan_alloc.map(|c| (c.timeslots, c.carrier)) == want.chan_alloc
        && got.slot_grant.map(|g| (g.capacity, g.offset)) == want.slot_grant
        && match &want.tm_sdu {
            Some(b) => got.bits == *b,
            None => got.bits.is_empty(),
        }
        && llc.map(|l| l.pdu_type) == want.llc_type
        && llc.is_none_or(|l| l.fcs_ok != Some(false))
        && (want.tl_sdu.is_empty() || llc.is_some_and(|l| l.sdu == want.tl_sdu))
        && same_l3(&want.l3, got.l3.as_ref())
}

fn same_call(want: &TetraCallTruth, got: &Call) -> bool {
    got.id == want.id
        && got.called.and_then(|p| p.ssi()) == want.called
        && got.calling.and_then(|p| p.ssi()) == want.calling
        && got
            .talkers
            .iter()
            .filter_map(|p| p.ssi())
            .collect::<Vec<_>>()
            == want.talkers
        && got.cause == want.cause
        && got.transmissions == want.transmissions
        && got.traffic_timeslots == want.traffic_timeslots
        && got.marker == want.marker
        && got.traffic_slots == want.traffic_slots
        && got.tch_full == want.tch_full
        && got.tch_halves == want.tch_halves
        && got.stolen == want.stolen
}

/// True if a traffic segment read is the expected one: timeslot, marker, call, SSI, first and
/// last burst, counts and how it ends (the TCH bits, which have no check code, are counted
/// separately).
fn same_segment(want: &TetraSegmentTruth, bursts: &[TetraBurstTruth], got: &Segment) -> bool {
    let at = |i: usize, t: f64| (t - bursts[i].start_s).abs() < 0.5 / heterodyne_sim::TETRA_BAUD;
    got.tn == want.tn
        && got.marker == want.marker
        && got.call == want.call
        && got.ssi == want.ssi
        && at(want.first_burst, got.first_s)
        && at(want.last_burst, got.last_s)
        && (got.slots, got.full, got.halves, got.stolen)
            == (want.slots, want.full, want.halves, want.stolen)
        && got.end.label() == want.end
        && got.blocks.len() == want.tch.len()
}

/// Bits differing between the TCH blocks read and the expected ones of a segment.
fn tch_bit_errors(want: &TetraSegmentTruth, got: &Segment) -> usize {
    got.blocks
        .iter()
        .zip(&want.tch)
        .map(|(g, w)| g.bits.iter().zip(w).filter(|(a, b)| a != b).count())
        .sum()
}

/// Decodes the TETRA signals of a simulated recording and compares the bursts (instant, type
/// and all 510 bits) with those of the scenario; for the signals with a cell also the lower
/// MAC blocks (channel, time, CRC, information bits). Returns how many signals do not match.
pub fn check(path: &Path, truth: &Truth) -> Result<usize> {
    struct Job<'a> {
        label: &'a str,
        want: Vec<TetraBurstTruth>,
        want_blocks: Vec<TetraBlockTruth>,
        want_sdus: Vec<TetraSduTruth>,
        want_calls: Vec<TetraCallTruth>,
        /// Traffic segments, only for the signals with the traffic calls.
        want_segments: Option<Vec<TetraSegmentTruth>>,
        rx: TetraReceiver,
        got: Vec<Burst>,
    }
    let mut reader = Reader::open(path)?;
    let fs = reader.sample_rate();
    let mut jobs = Vec::new();
    for (sig, t) in truth.scenario.signals.iter().zip(&truth.signals) {
        if !matches!(sig.modulation, Modulation::Tetra { .. }) {
            continue;
        }
        let with_traffic = matches!(sig.modulation, Modulation::Tetra { traffic: true, .. });
        let tx = tetra_signal_tx(&sig.modulation);
        let (want_blocks, want_sdus, want_calls, segments) = tx
            .map_or((Vec::new(), Vec::new(), Vec::new(), Vec::new()), |tx| {
                (tx.blocks, tx.sdus, tx.calls, tx.segments)
            });
        jobs.push(Job {
            label: &t.label,
            want: tetra_signal_bursts(&sig.modulation, sig.start_s),
            want_blocks,
            want_sdus,
            want_calls,
            want_segments: with_traffic.then_some(segments),
            // The receiver tunes to the channel (the nearest multiple of 12.5 kHz):
            // a scenario offset off the grid acts as a transmitter frequency error.
            rx: TetraReceiver::standard(fs, (sig.offset_hz / 12_500.0).round() * 12_500.0)?,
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
            job.rx.process(&block[..n], &mut job.got);
        }
    }
    println!("{:<22} {:<7} TETRA bursts", "signal", "mode");
    let mut failed = 0;
    for job in &mut jobs {
        job.rx.finish(&mut job.got);
        let mut missing = 0;
        let mut read = 0;
        let mut wrong_bits = 0;
        for (i, w) in job.want.iter().enumerate() {
            match job.got.iter().find_map(|g| compare(w, g)) {
                Some(errs) => {
                    read += 1;
                    wrong_bits += errs;
                }
                None if i < ACQUISITION_SLOTS => {}
                None => missing += 1,
            }
        }
        // During acquisition a burst may come out with the wrong instant (the clock is
        // locking): it does not count as an extra burst.
        let settled = job.want.get(ACQUISITION_SLOTS).map_or(f64::INFINITY, |w| {
            w.start_s - 0.5 / heterodyne_sim::TETRA_BAUD
        });
        let extra = job
            .got
            .iter()
            .filter(|g| g.at_s >= settled && !job.want.iter().any(|w| compare(w, g).is_some()))
            .count();
        // The lower MAC on the bursts read: every expected block (after the acquisition) must
        // be there equal.
        let mut mac = LowerMac::new();
        let mut blocks = Vec::new();
        for b in &job.got {
            mac.push(b, &mut blocks);
        }
        mac.finish();
        let mut blocks_ok = 0;
        let mut blocks_wrong = 0;
        for w in &job.want_blocks {
            let burst = &job.want[w.burst];
            if blocks.iter().any(|g| same_block(w, burst, g)) {
                blocks_ok += 1;
            } else if w.burst >= ACQUISITION_SLOTS {
                blocks_wrong += 1;
            }
        }
        // The upper MAC and the calls on the blocks read: every TM-SDU expected once,
        // none extra; the calls equal.
        let mut upper = UpperMac::new();
        let mut tracker = CallTracker::new();
        let mut traffic = TrafficTracker::new();
        let mut events = Vec::new();
        let mut tevents = Vec::new();
        let mut sdus = Vec::new();
        let mut calls = Vec::new();
        let mut segments = Vec::new();
        let mut ended = |tevents: &mut Vec<TrafficEvent>, tracker: &mut CallTracker| {
            for e in tevents.drain(..) {
                if let TrafficEvent::End(s) = e {
                    tracker.traffic(&s);
                    segments.push(s);
                }
            }
        };
        for b in &blocks {
            traffic.block(b, &mut tevents);
            ended(&mut tevents, &mut tracker);
            upper.push(b, &mut events);
            for e in events.drain(..) {
                if let UpperEvent::Sdu(s) = e {
                    traffic.sdu(&s, &mut tevents);
                    ended(&mut tevents, &mut tracker);
                    tracker.push(&s, &mut calls);
                    sdus.push(s);
                }
            }
        }
        upper.finish();
        traffic.finish(&mut tevents);
        ended(&mut tevents, &mut tracker);
        tracker.finish(&mut calls);
        let (segments_ok, segments_wrong, tch_errors) = match &job.want_segments {
            Some(want) => {
                let mut used = vec![false; segments.len()];
                let mut ok = 0;
                let mut errors = 0;
                for w in want {
                    if let Some(i) = (0..segments.len())
                        .find(|&i| !used[i] && same_segment(w, &job.want, &segments[i]))
                    {
                        used[i] = true;
                        ok += 1;
                        errors += tch_bit_errors(w, &segments[i]);
                    }
                }
                let wrong = want.len() - ok + used.iter().filter(|u| !**u).count();
                (ok, wrong, errors)
            }
            None => (0, 0, 0),
        };
        let mut used = vec![false; sdus.len()];
        let mut sdus_ok = 0;
        for w in &job.want_sdus {
            if let Some(i) = (0..sdus.len()).find(|&i| !used[i] && same_sdu(w, &sdus[i])) {
                used[i] = true;
                sdus_ok += 1;
            }
        }
        let sdus_extra = used.iter().filter(|u| !**u).count();
        let calls_ok = job
            .want_calls
            .iter()
            .filter(|w| calls.iter().any(|c| same_call(w, c)))
            .count();
        let upper_wrong = job.want_sdus.len() - sdus_ok + sdus_extra + job.want_calls.len()
            - calls_ok
            + calls.len().saturating_sub(job.want_calls.len());
        let upper_wrong = upper_wrong + segments_wrong;
        let ok = missing == 0
            && extra == 0
            && wrong_bits == 0
            && blocks_wrong == 0
            && upper_wrong == 0
            && tch_errors == 0;
        failed += usize::from(!ok);
        let stats = job.rx.stats();
        let traffic_note = job.want_segments.as_ref().map_or(String::new(), |w| {
            format!(
                ", traffic {segments_ok} of {}, TCH bit errors {tch_errors}",
                w.len()
            )
        });
        let mac_note = if job.want_blocks.is_empty() {
            String::new()
        } else {
            format!(
                ", blocks {} of {}, TM-SDU {} of {}, calls {} of {}{traffic_note}",
                blocks_ok,
                job.want_blocks.len(),
                sdus_ok,
                job.want_sdus.len(),
                calls_ok,
                job.want_calls.len()
            )
        };
        println!(
            "{:<22} {:<7} {} of {} read, bit errors {}{mac_note}, carrier {:+.0} Hz{}",
            job.label,
            "tetra",
            read,
            job.want.len(),
            wrong_bits,
            stats.freq_offset_hz,
            if ok {
                "  ok".to_string()
            } else {
                format!(
                    "  WRONG ({missing} bursts missing, {extra} extra, {blocks_wrong} wrong blocks, {upper_wrong} upper MAC errors)"
                )
            }
        );
    }
    Ok(failed)
}

#[cfg(test)]
mod trunk_tests {
    use super::*;

    const RATE: f64 = 200_000.0;

    /// A trunk with calls on carrier 7 at the given usage markers, as a follow leaves it.
    fn trunk_with(calls: &[(u16, u8)]) -> Trunk {
        let mut trunk = Trunk::new(RATE, 0.0);
        trunk
            .runs
            .insert(7, TrafficRun::start(RATE, 25_000.0).unwrap());
        trunk.active_at.insert(7, 0);
        for (call, marker) in calls {
            trunk.markers.entry(7).or_default().insert(*marker, *call);
        }
        trunk
    }

    #[test]
    fn a_traffic_carrier_stops_when_its_last_call_is_released() {
        let mut trunk = trunk_with(&[(20, 11), (21, 12)]);
        trunk.release(20);
        assert_eq!(trunk.traffic_runs(), 1);
        trunk.release(21);
        assert_eq!(trunk.traffic_runs(), 0);
        assert!(trunk.markers.is_empty());
    }

    #[test]
    fn an_idle_traffic_carrier_is_closed_after_the_timeout() {
        let mut trunk = trunk_with(&[(20, 11)]);
        let block = vec![Cf32::default(); 20_000];
        // 30 s of band without TCH blocks keeps the carrier; the next block closes it.
        for _ in 0..(TRAFFIC_IDLE_S * RATE) as usize / block.len() {
            trunk.process(&block);
        }
        assert_eq!(trunk.traffic_runs(), 1);
        trunk.process(&block);
        assert_eq!(trunk.traffic_runs(), 0);
        assert!(trunk.markers.is_empty());
        assert!(trunk.history.len() <= trunk.history_cap);
    }
}

#[cfg(test)]
mod message_tests {
    use super::*;
    use heterodyne_decoders::tetra::TdmaTime;
    use heterodyne_decoders::tetra::l3::{
        Authentication, Mle, Mm, Party, PreCodedStatus, SdsData, SnPdu, Sndcp, Status,
    };

    fn sdu(l3: Option<L3>) -> TmSdu {
        TmSdu {
            at_s: 1.5,
            slot: 81,
            time: Some(TdmaTime {
                tn: 2,
                fn_: 3,
                mn: 4,
            }),
            channel: Channel::SchF,
            address: Address::Ssi(9),
            ssi: Some(9),
            encryption_mode: 0,
            fragments: 1,
            chan_alloc: None,
            slot_grant: None,
            bits: Vec::new(),
            llc: None,
            l3,
        }
    }

    #[test]
    fn sds_status_and_mm_have_their_own_line() {
        let status = L3::Cmce(Cmce::Status(Status {
            calling: Some(Party::Ssi(2002)),
            destination: Some(Party::Ssi(9)),
            status: PreCodedStatus::Emergency,
            elements: Vec::new(),
        }));
        let s = sdu(Some(status.clone()));
        let (kind, line) = message_line(&s).unwrap();
        assert_eq!(kind, MessageKind::Status);
        let head = prefix(s.at_s, s.slot, s.time);
        assert_eq!(
            line,
            format!("{head}  STATUS  D-STATUS  from SSI 2002  to SSI 9  status 0x0000 (emergency)")
        );
        // The same layer 3 text as the --upper line.
        assert!(
            sdu_line(&s, None, false).ends_with(&format!("| CMCE {}", &line[head.len() + 10..]))
        );

        let sds = L3::Cmce(Cmce::SdsData(Box::new(SdsData {
            calling: Some(Party::Ssi(2003)),
            destination: Some(Party::Ssi(9)),
            data_type: 0,
            data: vec![0; 16],
            tl: None,
        })));
        let (kind, line) = message_line(&sdu(Some(sds))).unwrap();
        assert_eq!(kind, MessageKind::Sds);
        assert!(
            line.ends_with("  SDS  D-SDS-DATA  from SSI 2003  to SSI 9  type 1  user data 0x0000")
        );

        let (kind, line) = message_line(&sdu(Some(L3::Mm(Mm::Status(42))))).unwrap();
        assert_eq!(kind, MessageKind::Mm);
        assert!(line.ends_with("  MM  D-MM STATUS  status 42"), "{line}");

        let sn = L3::Sndcp(Sndcp {
            pdu: SnPdu::ActivateReject {
                nsapi: 1,
                cause: 7,
                elements: Vec::new(),
            },
            destination: Some(Party::Ssi(9)),
        });
        let s = sdu(Some(sn));
        let (kind, line) = message_line(&s).unwrap();
        assert_eq!(kind, MessageKind::Sndcp);
        assert!(
            line.ends_with(
                "  SNDCP  SN-ACTIVATE PDP CONTEXT REJECT  to SSI 9  NSAPI 1  cause 7 (dynamic address pool empty)"
            ),
            "{line}"
        );
        assert!(
            sdu_line(&s, None, false).ends_with(&format!("| SNDCP {}", &line[head.len() + 9..])),
            "{}",
            sdu_line(&s, None, false)
        );

        // MLE: a line for the PDUs that are events, none for the periodic broadcasts.
        let restore = L3::Mle(Mle::RestoreFail(3));
        let (kind, line) = message_line(&sdu(Some(restore))).unwrap();
        assert_eq!(kind, MessageKind::Mle);
        assert!(
            line.ends_with("  MLE  D-RESTORE FAIL  restoration cannot be done on cell"),
            "{line}"
        );
        let ext = L3::Mle(Mle::BroadcastExt(Default::default()));
        assert_eq!(message_line(&sdu(Some(ext))), None);
        // MM security PDUs: type and clear fields only.
        let auth = L3::Mm(Mm::Authentication(Authentication::Reject { reason: 0 }));
        let (kind, line) = message_line(&sdu(Some(auth))).unwrap();
        assert_eq!(kind, MessageKind::Mm);
        assert!(
            line.ends_with(
                "  MM  D-AUTHENTICATION REJECT  reason 0 (authentication not supported)"
            ),
            "{line}"
        );
        let cut = L3::Mm(Mm::Truncated(1));
        assert!(
            message_line(&sdu(Some(cut)))
                .unwrap()
                .1
                .ends_with("  MM  D-AUTHENTICATION  (truncated)")
        );

        // Other layer 3 PDUs, or none: no line.
        assert_eq!(message_line(&sdu(None)), None);
        let release = L3::Cmce(Cmce::Release {
            call: 1,
            cause: 1,
            notification: None,
        });
        assert_eq!(message_line(&sdu(Some(release))), None);

        let mut count = MessageCount::default();
        for k in [
            MessageKind::Sds,
            MessageKind::Mm,
            MessageKind::Mm,
            MessageKind::Status,
            MessageKind::Sndcp,
            MessageKind::Sndcp,
            MessageKind::Sndcp,
            MessageKind::Mle,
        ] {
            count.add(k);
        }
        assert_eq!(
            count,
            MessageCount {
                sds: 1,
                status: 1,
                mm: 2,
                mle: 1,
                sndcp: 3
            }
        );
        assert_eq!(
            [
                MessageKind::Sds,
                MessageKind::Status,
                MessageKind::Mm,
                MessageKind::Mle,
                MessageKind::Sndcp
            ]
            .map(MessageKind::label),
            ["SDS", "STATUS", "MM", "MLE", "SNDCP"]
        );
    }
}
