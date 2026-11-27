//! ACARS in the engine: one MSK receiver for each VFO that asks for it, events and table.
//! The ETB blocks of the same message are joined per VFO (`Assembler`, acarsdec rules):
//! event, `->` row and aircraft table see the joined message, one only per message.
//! It depends on neither graphics nor audio: it is tested with the `acars` preset.

use heterodyne_core::Cf32;
use heterodyne_decoders::acars::{AcarsReceiver, Assembled, Assembler, AssemblyStatus, Received};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use crate::acars::{AircraftTable, Heard};
use crate::events::Event;

fn unix_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// ACARS decoding running on a VFO channel.
pub struct AcarsRun {
    rx: AcarsReceiver,
    /// Joins the ETB blocks of the same message; keeps the ones without a follow-up waiting.
    asm: Assembler,
    /// Offset from the center it was built for.
    offset_hz: f64,
    sample_rate: f64,
    /// Samples delivered to the receiver: it gives the signal time.
    samples: u64,
    /// Time spent decoding, in seconds.
    busy_s: f64,
}

/// Context in which the messages still waiting come out when a decode closes (VFO
/// removed, ACARS off, channel or center changed, end of the source).
pub struct Closing<'a> {
    /// Center frequency at which the messages were heard.
    pub center_freq: f64,
    /// Table clock.
    pub now_s: f64,
    pub table: &'a mut AircraftTable,
    /// Events of the messages that came out, to be delivered to whoever records them.
    pub out: Vec<Event>,
}

impl AcarsRun {
    /// 12.5 kHz channel on the VFO (the default decoder width).
    pub fn start(sample_rate: f64, offset_hz: f64) -> Result<AcarsRun, String> {
        let rx = AcarsReceiver::standard(sample_rate, offset_hz)
            .map_err(|e| format!("ACARS not started: {e}"))?;
        Ok(AcarsRun {
            rx,
            asm: Assembler::new(),
            offset_hz,
            sample_rate,
            samples: 0,
            busy_s: 0.0,
        })
    }

    pub fn offset_hz(&self) -> f64 {
        self.offset_hz
    }

    /// ETB blocks waiting for the follow-up.
    #[cfg(test)]
    pub fn pending_blocks(&self) -> usize {
        self.asm.pending_blocks()
    }

    /// Compute time divided by signal time.
    pub fn load(&self) -> f32 {
        if self.samples == 0 {
            0.0
        } else {
            (self.busy_s / (self.samples as f64 / self.sample_rate)) as f32
        }
    }

    /// Processes a wideband block: new messages go into `out` as events, all of them
    /// (duplicates included) into the table. `now_s` is the table clock.
    ///
    /// A block with ETB does not come out on its own: it waits for the follow-up. The joined
    /// message comes out when the last block arrives; a block left without a follow-up comes
    /// out as it is when it expires (signal time, from the delivered samples), on a channel
    /// change or at stop.
    pub fn process(
        &mut self,
        block: &[Cf32],
        center_freq: f64,
        now_s: f64,
        scratch: &mut Vec<Received>,
        table: &mut AircraftTable,
        out: &mut Vec<Event>,
    ) {
        let started = Instant::now();
        scratch.clear();
        self.rx.process(block, scratch);
        self.samples += block.len() as u64;
        let freq_hz = center_freq + self.offset_hz;
        for received in scratch.drain(..) {
            self.take(received, freq_hz, now_s, table, out);
        }
        let signal_s = self.samples as f64 / self.sample_rate;
        self.release_due(signal_s, freq_hz, now_s, table, out);
        self.busy_s += started.elapsed().as_secs_f64();
    }

    /// A decoded block: the joined message comes out, the blocks that have no follow-up any
    /// more, or nothing if the block waits for the following ones.
    fn take(
        &mut self,
        received: Received,
        freq_hz: f64,
        now_s: f64,
        table: &mut AircraftTable,
        out: &mut Vec<Event>,
    ) {
        let reg = received.message.reg.clone();
        let (status, ready) = self.asm.push(received);
        // Retransmission of a block already waiting: nothing comes out, but the aircraft made
        // itself heard and the block counts as a duplicate (as for whole messages).
        if status == AssemblyStatus::Duplicate && ready.is_empty() {
            table.repeat(&reg, now_s);
        }
        for assembled in ready {
            out.extend(announce(&assembled, freq_hz, now_s, table));
        }
    }

    /// Makes the blocks waiting for more than the maximum time (660 s in downlinks, 90 s in
    /// uplinks) come out as they were, at signal time `signal_s`.
    fn release_due(
        &mut self,
        signal_s: f64,
        freq_hz: f64,
        now_s: f64,
        table: &mut AircraftTable,
        out: &mut Vec<Event>,
    ) {
        for assembled in self.asm.poll(signal_s) {
            out.extend(announce(&assembled, freq_hz, now_s, table));
        }
    }

    /// Closing the decode: blocks still waiting come out as they were.
    pub fn finish(&mut self, closing: &mut Closing<'_>) {
        let freq_hz = closing.center_freq + self.offset_hz;
        for assembled in self.asm.finish() {
            let event = announce(&assembled, freq_hz, closing.now_s, closing.table);
            closing.out.extend(event);
        }
    }
}

/// Records the message (joined or single) in the table; an event only if it is not a
/// duplicate.
fn announce(
    assembled: &Assembled,
    freq_hz: f64,
    now_s: f64,
    table: &mut AircraftTable,
) -> Option<Event> {
    let m = &assembled.message;
    let text = m.text_line();
    // `content()` and not `parse_content`: it takes the ETB into account. On a joined message
    // (`etb` false) it reads the whole text; a block left alone still has the ETB and is not
    // read.
    let content = m.content();
    let new = table.hear(Heard {
        now_s,
        freq_hz,
        reg: &m.reg,
        flight: &m.flight,
        label: &m.label,
        block_id: m.block_id,
        msg_no: &m.msg_no,
        text: &m.text,
        text_line: &text,
        content: content.as_ref(),
    });
    let mut notes = Vec::new();
    match m.corrected_bits {
        0 => {}
        1 => notes.push("1 bit corrected".to_string()),
        n => notes.push(format!("{n} bits corrected")),
    }
    if assembled.blocks > 1 {
        notes.push(format!("{} blocks", assembled.blocks));
    }
    new.then(|| Event {
        unix_s: unix_s(),
        freq_hz,
        protocol: "ACARS",
        detail: format!(
            "{} {} {} {}",
            m.reg,
            if m.flight.is_empty() { "-" } else { &m.flight },
            m.label,
            m.block_id
        ),
        text,
        content: content.map(|c| c.summary()).unwrap_or_default(),
        notes: notes.join(", "),
    })
}

/// Brings a VFO decode in line with the request and its channel. With
/// `restart` it starts over (center change). When the decode closes (restart, channel
/// moved, off) the waiting blocks come out in `closing.out`. An error stays in
/// `error` until the decode starts or is turned off.
pub fn sync_acars(
    run: &mut Option<AcarsRun>,
    error: &mut Option<String>,
    wanted: bool,
    restart: bool,
    sample_rate: f64,
    offset_hz: f64,
    closing: &mut Closing<'_>,
) {
    let moved = run.as_ref().is_some_and(|r| r.offset_hz() != offset_hz);
    if restart || moved || !wanted {
        if let Some(old) = run.as_mut() {
            old.finish(closing);
        }
        *run = None;
    }
    *error = None;
    if wanted && run.is_none() {
        match AcarsRun::start(sample_rate, offset_hz) {
            Ok(started) => *run = Some(started),
            Err(e) => *error = Some(e),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;

    const CENTER_HZ: f64 = 131_625_000.0;

    /// Runs the `acars` preset on a channel, in blocks of `block_len` samples (0 = 1/40 of a
    /// second, as the app), with the table clock equal to the signal time. The center is
    /// 131.625 MHz: the strong channel is at 131.525 MHz (-100 kHz), the weak one at
    /// 131.725 MHz, the one with the blocks to join at 131.550 MHz (-75 kHz). With `finish`
    /// the decode closes at the end, as at engine stop: the ETB blocks left without a
    /// follow-up come out as they were.
    fn run_preset_with(
        offset_hz: f64,
        rounds: usize,
        block_len: usize,
        finish: bool,
    ) -> (AcarsRun, AircraftTable, Vec<Event>) {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("acars").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let fs = Reader::open(&out.meta).unwrap().sample_rate();
        let mut run = AcarsRun::start(fs, offset_hz).unwrap();
        let mut table = AircraftTable::default();
        let (mut scratch, mut events) = (Vec::new(), Vec::new());
        let len = if block_len == 0 {
            (fs / 40.0) as usize
        } else {
            block_len
        };
        let mut block = vec![Cf32::default(); len];
        let mut elapsed = 0.0;
        for _ in 0..rounds {
            let mut reader = Reader::open(&out.meta).unwrap();
            loop {
                let n = reader.read(&mut block).unwrap();
                if n == 0 {
                    break;
                }
                elapsed += n as f64 / fs;
                run.process(
                    &block[..n],
                    CENTER_HZ,
                    elapsed,
                    &mut scratch,
                    &mut table,
                    &mut events,
                );
            }
        }
        if finish {
            let mut closing = closing_at(&mut table, elapsed);
            run.finish(&mut closing);
            events.append(&mut closing.out);
        }
        (run, table, events)
    }

    fn closing_at(table: &mut AircraftTable, now_s: f64) -> Closing<'_> {
        Closing {
            center_freq: CENTER_HZ,
            now_s,
            table,
            out: Vec::new(),
        }
    }

    /// The preset in 1/40 second blocks, with the decode closed at the end.
    fn run_preset(offset_hz: f64, rounds: usize) -> (AcarsRun, AircraftTable, Vec<Event>) {
        run_preset_with(offset_hz, rounds, 0, true)
    }

    /// Like `run_preset`, but without closing: the ETB blocks without a follow-up stay
    /// waiting.
    fn run_preset_open(offset_hz: f64, rounds: usize) -> (AcarsRun, AircraftTable, Vec<Event>) {
        run_preset_with(offset_hz, rounds, 0, false)
    }

    #[test]
    fn strong_channel_gives_five_events_and_one_row() {
        let (run, table, events) = run_preset(-100_000.0, 1);
        assert_eq!(events.len(), 5, "{events:#?}");
        assert!(
            events
                .iter()
                .all(|e| e.protocol == "ACARS" && e.freq_hz == 131_525_000.0)
        );
        assert_eq!(events[0].detail, "I-AAAA AZ0123 H1 1");
        assert_eq!(events[0].text, "#DFB/PROVA HETERODYNE ACARS");
        // Squitter without flight or text.
        assert_eq!(events[2].detail, "I-AAAA - Q0 2");
        assert!(events[2].text.is_empty());
        // The corrected bit is reported only on the message that had it.
        assert!(events[..3].iter().all(|e| e.notes.is_empty()));
        assert_eq!(events[3].notes, "1 bit corrected");
        assert_eq!(events[3].text, "UN BIT SBAGLIATO DA CORREGGERE");
        assert!(events[3].line().ends_with("[1 bit corrected]"));
        // The block with ETB has no follow-up: it waits for the closing and comes out last,
        // as it was, without notes. Line breaks are rendered as `\n` (two characters), not as
        // carriage returns.
        assert_eq!(events[4].text, "3N01 POSRPT\\n/POS N12123E012345");
        assert!(!events[4].text.contains('\n') && !events[4].text.contains('\r'));
        assert!(events[4].notes.is_empty());
        let report = table.report(10.0, run.load(), None);
        assert_eq!((report.messages, report.duplicates), (5, 0));
        assert_eq!(report.aircraft.len(), 1);
        let row = &report.aircraft[0];
        assert_eq!(
            (row.reg.as_str(), row.flight.as_str()),
            ("I-AAAA", "AZ0123")
        );
        assert_eq!((row.label.as_str(), row.messages), ("80", 5));
        assert_eq!(row.text, "3N01 POSRPT\\n/POS N12123E012345");
        assert_eq!(row.freq_hz, 131_525_000.0);
        assert!(run.load() > 0.0 && run.load() < 1.0, "{}", run.load());
    }

    #[test]
    fn content_of_the_position_message_reaches_event_and_table() {
        let (_, table, events) = run_preset(-100_000.0, 1);
        // Only the label 80 block (with ETB) has readable content.
        let contents: Vec<&str> = events.iter().map(|e| e.content.as_str()).collect();
        assert_eq!(contents, ["", "", "", "", "POS  12.1230 N  12.3450 E"]);
        assert_eq!(
            events[4].line().split("  -> ").nth(1).unwrap(),
            "POS  12.1230 N  12.3450 E  3N01 POSRPT\\n/POS N12123E012345"
        );
        // The messages without content before the position do not make it get lost.
        let row = &table.report(10.0, 0.0, None).aircraft[0];
        assert_eq!(row.position, "12.1230 N  12.3450 E");
        assert_eq!(row.route, "");
        assert!(row.line().contains("MHz  -  "), "{}", row.line());
    }

    #[test]
    fn data_channel_gives_oooi_and_positions_with_the_route() {
        let (_, table, events) = run_preset(50_000.0, 1);
        assert!(events.iter().all(|e| e.freq_hz == 131_675_000.0));
        assert_eq!(events.len(), 6, "{events:#?}");
        let contents: Vec<&str> = events.iter().map(|e| e.content.as_str()).collect();
        assert_eq!(
            contents,
            [
                "OOOI  ZZZZ>YYYY  OUT 05:42  OFF 05:54  ON 06:30  IN 06:41",
                "POS  12.2050 N  12.5750 E  35000 ft  ZZZZ>YYYY  10:54  ETA 11:30",
                "OOOI  ZZZZ>YYYY  OFF 10:54  ETA 11:30",
                "OOOI  ZZZZ>YYYY",
                "OOOI  ?>YYYY  ETA 14:15",
                "OOOI  ?>YYYY  ETA 12:34",
            ]
        );
        assert!(events[1].line().contains("  -> POS  12.2050 N"));
        // The 8E uplink gives only the destination: the known origin is not lost.
        let report = table.report(10.0, 0.0, None);
        assert_eq!(report.aircraft.len(), 1);
        let row = &report.aircraft[0];
        assert_eq!(row.reg, "OE-AAA");
        assert_eq!(row.route, "ZZZZ>YYYY");
        assert_eq!(row.position, "12.2050 N  12.5750 E  35000 ft");
        assert!(
            row.line()
                .contains("ZZZZ>YYYY  12.2050 N  12.5750 E  35000 ft  ARR011234567YYYY1234"),
            "{}",
            row.line()
        );
    }

    #[test]
    fn h1_channel_gives_the_arinc_702_positions_to_the_table() {
        let (_, table, events) = run_preset(-50_000.0, 1);
        assert!(events.iter().all(|e| e.freq_hz == 131_575_000.0));
        let contents: Vec<&str> = events.iter().map(|e| e.content.as_str()).collect();
        assert_eq!(
            contents,
            [
                "POS  43.5200 N  123.2900 W  37000 ft  21:57:54",
                "POS  37.8883 N  96.7933 W  33000 ft  18:52:12",
                "POS  41.2783 N  82.5650 W  19100 ft  KCLE>KMDW  12:31:09  ETA 13:10:33",
                "POS  33.3750 N  79.7133 W  34000 ft  23:29:33",
            ]
        );
        // A single aircraft: the last position stays, and so does the route of the third
        // message.
        let report = table.report(10.0, 0.0, None);
        assert_eq!(report.aircraft.len(), 1);
        let row = &report.aircraft[0];
        assert_eq!(row.reg, "N00000");
        assert_eq!(row.route, "KCLE>KMDW");
        assert_eq!(row.position, "33.3750 N  79.7133 W  34000 ft");
    }

    #[test]
    fn weak_channel_is_a_separate_aircraft() {
        let (_, table, events) = run_preset(100_000.0, 1);
        assert_eq!(events.len(), 2, "{events:#?}");
        assert_eq!(events[0].detail, "EI-XYZ - _d 5");
        assert_eq!(events[1].detail, "EI-XYZ FR1234 H1 6");
        assert!(events.iter().all(|e| e.freq_hz == 131_725_000.0));
        let report = table.report(10.0, 0.0, None);
        assert_eq!(report.aircraft.len(), 1);
        assert_eq!(report.aircraft[0].reg, "EI-XYZ");
        assert_eq!(report.aircraft[0].text, "SEGNALE DEBOLE");
    }

    #[test]
    fn replaying_the_same_recording_gives_duplicates_not_events() {
        // The preset lasts 3 s: the second round arrives within the duplicate window. The ETB
        // block without a follow-up, retransmitted in the second round, does not come out
        // twice: the reassembler drops it and the table counts it as a duplicate.
        let (_, table, events) = run_preset(-100_000.0, 2);
        assert_eq!(events.len(), 5, "{events:#?}");
        let report = table.report(10.0, 0.0, None);
        assert_eq!((report.messages, report.duplicates), (5, 5));
        assert_eq!(report.aircraft[0].messages, 5);
        assert_eq!(report.aircraft[0].duplicates, 5);
    }

    #[test]
    fn channel_without_signal_gives_nothing() {
        let (run, table, events) = run_preset(0.0, 1);
        assert!(events.is_empty() && table.is_empty());
        assert_eq!(run.pending_blocks(), 0);
    }

    /// ETB blocks of the same message: a single event per joined message, with the number of
    /// blocks in the notes, the content read on the whole text and the table taking the last
    /// position from it. The channel at -75 kHz of the preset has three long messages.
    #[test]
    fn etb_blocks_of_one_message_give_a_single_event() {
        let (run, table, events) = run_preset_open(-75_000.0, 1);
        // Nothing stays waiting: the two messages complete and the third skips a letter.
        assert_eq!(run.pending_blocks(), 0);
        assert_eq!(events.len(), 4, "{events:#?}");
        assert!(events.iter().all(|e| e.freq_hz == 131_550_000.0));

        // Three M30A-C blocks (260 characters, the ARINC 702 check matches only on the whole).
        let e = &events[0];
        assert_eq!(e.detail, "N00000 WN0000 H1 1");
        assert_eq!(e.notes, "3 blocks");
        assert_eq!(e.text.len(), 260);
        assert!(e.text.starts_with("POSN41167W082339,AYYLE,"), "{}", e.text);
        assert!(e.text.ends_with("ILS 31R.HILLS:F:EON8E85"), "{}", e.text);
        assert_eq!(
            e.content,
            "POS  41.2783 N  82.5650 W  19100 ft  KCLE>KMDW  12:31:09  ETA 13:10:33"
        );
        assert!(e.line().ends_with("[3 blocks]"), "{}", e.line());

        // Two blocks, split inside `/ALT +15608`: joined, the altitude is there.
        let e = &events[1];
        assert_eq!(e.detail, "XA-AAA AM0123 80 4");
        assert_eq!(e.notes, "2 blocks");
        assert_eq!(
            e.text,
            "3N01 POSRPT 5891/04 KIAH/MMGL .XA-AAA\\n/POS N29395W095133/ALT +15608/MCH 558/FOB 0100/ETA 0410"
        );
        assert_eq!(
            e.content,
            "POS  29.3950 N  95.1330 W  15608 ft  KIAH>MMGL  ETA 04:10"
        );

        // It skips letter B: the two blocks come out as they are, one per event, without notes.
        assert_eq!(
            (events[2].detail.as_str(), events[2].text.as_str()),
            ("D-AAAA LH0123 B9 6", "PRIMO BLOCCO")
        );
        assert_eq!(
            (events[3].detail.as_str(), events[3].text.as_str()),
            ("D-AAAA LH0123 B9 7", "TERZO BLOCCO")
        );
        assert!(events[2..].iter().all(|e| e.notes.is_empty()));
        assert!(events[2..].iter().all(|e| e.content.is_empty()));

        // The middle blocks do not appear alone, nor as the text of an event.
        assert!(
            events
                .iter()
                .all(|e| !e.text.starts_with("KMDW,31R") && !e.text.starts_with("08/MCH"))
        );

        // Table: one aircraft per registration; position and route from the joined message.
        let report = table.report(10.0, 0.0, None);
        assert_eq!((report.messages, report.duplicates), (4, 0));
        assert_eq!(report.aircraft.len(), 3);
        let by_reg = |reg: &str| report.aircraft.iter().find(|r| r.reg == reg).unwrap();
        let aircraft = by_reg("N00000");
        assert_eq!(aircraft.position, "41.2783 N  82.5650 W  19100 ft");
        assert_eq!(aircraft.route, "KCLE>KMDW");
        assert_eq!(aircraft.messages, 1);
        let mexicana = by_reg("XA-AAA");
        assert_eq!(mexicana.position, "29.3950 N  95.1330 W  15608 ft");
        assert_eq!(mexicana.route, "KIAH>MMGL");
        let other = by_reg("D-AAAA");
        assert_eq!(other.position, "");
        assert_eq!(other.messages, 2);
    }

    /// An ETB without a follow-up stays waiting and is not an event until the decode closes:
    /// then it comes out as it was, without notes, with the content it had (the label 80
    /// position is at the start of the text, so it can be read from the lone block too).
    #[test]
    fn lone_etb_block_waits_and_comes_out_when_the_decoder_closes() {
        let (mut run, mut table, mut events) = run_preset_open(-100_000.0, 1);
        assert_eq!(events.len(), 4, "{events:#?}");
        assert_eq!(run.pending_blocks(), 1);
        assert!(events.iter().all(|e| !e.text.starts_with("3N01")));
        assert_eq!(table.report(10.0, 0.0, None).aircraft[0].messages, 4);

        let mut closing = closing_at(&mut table, 10.0);
        run.finish(&mut closing);
        events.append(&mut closing.out);
        assert_eq!(events.len(), 5, "{events:#?}");
        let last = &events[4];
        assert_eq!(last.detail, "I-AAAA AZ0123 80 3");
        assert_eq!(last.text, "3N01 POSRPT\\n/POS N12123E012345");
        assert!(last.notes.is_empty());
        assert_eq!(last.content, "POS  12.1230 N  12.3450 E");
        assert_eq!(last.freq_hz, 131_525_000.0);
        assert_eq!(run.pending_blocks(), 0);
        // Closing again gives nothing.
        let mut closing = closing_at(&mut table, 11.0);
        run.finish(&mut closing);
        assert!(closing.out.is_empty());
    }

    /// The maximum waiting time counts on the signal clock: 660 s for a downlink.
    #[test]
    fn waiting_block_is_released_after_the_downlink_timeout() {
        let (mut run, mut table, mut events) = run_preset_open(-100_000.0, 1);
        assert_eq!(run.pending_blocks(), 1);
        let freq = CENTER_HZ + run.offset_hz();
        // The block was received within the first 3 s of the signal.
        run.release_due(600.0, freq, 20.0, &mut table, &mut events);
        assert_eq!((events.len(), run.pending_blocks()), (4, 1));
        run.release_due(664.0, freq, 21.0, &mut table, &mut events);
        assert_eq!((events.len(), run.pending_blocks()), (5, 0));
        assert_eq!(events[4].text, "3N01 POSRPT\\n/POS N12123E012345");
        assert_eq!(events[4].freq_hz, 131_525_000.0);
    }

    /// Whatever the block size, the same events come out in the same order.
    #[test]
    fn block_size_does_not_change_the_merged_events() {
        for offset in [-75_000.0, -100_000.0] {
            let key = |events: &[Event]| -> Vec<(String, String, String, String)> {
                events
                    .iter()
                    .map(|e| {
                        (
                            e.detail.clone(),
                            e.text.clone(),
                            e.content.clone(),
                            e.notes.clone(),
                        )
                    })
                    .collect()
            };
            let (_, _, small) = run_preset_with(offset, 1, 0, true);
            let (_, _, big) = run_preset_with(offset, 1, 65_536, true);
            let (_, _, odd) = run_preset_with(offset, 1, 7_777, true);
            assert!(!small.is_empty());
            assert_eq!(key(&small), key(&big), "{offset}");
            assert_eq!(key(&small), key(&odd), "{offset}");
        }
    }

    /// A joined message repeated within the 5 s window (here the second round of the file) is
    /// a duplicate like a whole message: same joined text, no new event.
    #[test]
    fn a_merged_message_heard_again_is_a_duplicate() {
        let (_, table, events) = run_preset(-75_000.0, 2);
        assert_eq!(events.len(), 4, "{events:#?}");
        let report = table.report(10.0, 0.0, None);
        assert_eq!((report.messages, report.duplicates), (4, 4));
        let aircraft = report.aircraft.iter().find(|r| r.reg == "N00000").unwrap();
        assert_eq!((aircraft.messages, aircraft.duplicates), (1, 1));
        assert_eq!(aircraft.route, "KCLE>KMDW");
    }

    /// The channel changes, the VFO moves or ACARS is turned off: the waiting blocks come out.
    #[test]
    fn closing_the_decoder_releases_the_waiting_blocks() {
        for (wanted, restart, offset) in [
            (true, true, -100_000.0),   // center change
            (true, false, -90_000.0),   // VFO moved
            (false, false, -100_000.0), // ACARS off
        ] {
            let (run, mut table, events) = run_preset_open(-100_000.0, 1);
            assert_eq!(events.len(), 4);
            let mut run = Some(run);
            let mut error = None;
            let mut closing = closing_at(&mut table, 10.0);
            sync_acars(
                &mut run,
                &mut error,
                wanted,
                restart,
                250_000.0,
                offset,
                &mut closing,
            );
            assert_eq!(closing.out.len(), 1, "{wanted} {restart} {offset}");
            let event = &closing.out[0];
            assert_eq!(event.text, "3N01 POSRPT\\n/POS N12123E012345");
            // The frequency is that of the channel heard, not of the new one.
            assert_eq!(event.freq_hz, 131_525_000.0);
            assert_eq!(run.is_some(), wanted);
            // The new receiver, if any, starts empty.
            assert!(run.is_none_or(|r| r.pending_blocks() == 0));
        }
    }

    /// `process` makes the expired blocks come out by counting the delivered samples: 660 s
    /// of signal for a downlink, even if no other message arrives.
    #[test]
    fn process_releases_the_expired_blocks_by_the_signal_clock() {
        let (mut run, mut table, mut events) = run_preset_open(-100_000.0, 1);
        assert_eq!((events.len(), run.pending_blocks()), (4, 1));
        let fs = 250_000.0;
        let quiet = vec![Cf32::default(); (fs / 40.0) as usize];
        let mut scratch = Vec::new();
        // At 600 s from the start the block still waits.
        run.samples = (600.0 * fs) as u64;
        run.process(
            &quiet,
            CENTER_HZ,
            20.0,
            &mut scratch,
            &mut table,
            &mut events,
        );
        assert_eq!((events.len(), run.pending_blocks()), (4, 1));
        // After 660 s it comes out as it was, with the channel frequency.
        run.samples = (664.0 * fs) as u64;
        run.process(
            &quiet,
            CENTER_HZ,
            21.0,
            &mut scratch,
            &mut table,
            &mut events,
        );
        assert_eq!((events.len(), run.pending_blocks()), (5, 0));
        assert_eq!(events[4].text, "3N01 POSRPT\\n/POS N12123E012345");
        assert_eq!(events[4].freq_hz, 131_525_000.0);
    }

    fn waiting(at_s: f64, label: &str, no: &str, text: &str, etb: bool) -> Received {
        use heterodyne_decoders::acars::Message;
        Received {
            at_s,
            level_dbfs: -40.0,
            message: Message {
                mode: '2',
                reg: "I-AAAA".into(),
                ack: None,
                label: label.into(),
                block_id: '3',
                msg_no: no.into(),
                flight: "AZ0123".into(),
                text: text.into(),
                etb,
                corrected_bits: 0,
            },
        }
    }

    fn take(
        run: &mut AcarsRun,
        out: &mut Vec<Event>,
        table: &mut AircraftTable,
        received: Received,
        now_s: f64,
    ) {
        let freq_hz = CENTER_HZ + run.offset_hz();
        run.take(received, freq_hz, now_s, table, out);
    }

    /// A waiting block retransmitted identically is a duplicate; with the same number but
    /// another text it is a new message and the old one comes out as it was, without counting
    /// duplicates.
    #[test]
    fn only_a_pure_retransmission_counts_as_a_duplicate() {
        let mut run = AcarsRun::start(250_000.0, -100_000.0).unwrap();
        let (mut table, mut out) = (AircraftTable::default(), Vec::new());
        let t = &mut table;
        // A whole message introduces the aircraft to the table.
        take(
            &mut run,
            &mut out,
            t,
            waiting(1.0, "H1", "M01A", "ciao", false),
            1.0,
        );
        // The first block of a long message waits.
        take(
            &mut run,
            &mut out,
            t,
            waiting(2.0, "80", "M02A", "uno", true),
            2.0,
        );
        assert_eq!(run.pending_blocks(), 1);
        assert_eq!(t.report(3.0, 0.0, None).duplicates, 0);
        // Same block again: duplicate, no event.
        take(
            &mut run,
            &mut out,
            t,
            waiting(3.0, "80", "M02A", "uno", true),
            3.0,
        );
        let report = t.report(3.0, 0.0, None);
        assert_eq!((report.messages, report.duplicates), (1, 1));
        assert_eq!(report.aircraft[0].age_s, 0.0);
        assert_eq!(run.pending_blocks(), 1);
        // Same number, different text: the old one comes out, the new one waits, no duplicate.
        take(
            &mut run,
            &mut out,
            t,
            waiting(4.0, "80", "M02A", "due", true),
            4.0,
        );
        let report = t.report(4.0, 0.0, None);
        assert_eq!((report.messages, report.duplicates), (2, 1));
        assert_eq!(run.pending_blocks(), 1);
        let texts: Vec<&str> = out.iter().map(|e| e.text.as_str()).collect();
        assert_eq!(texts, ["ciao", "uno"]);
    }

    #[test]
    fn sync_starts_restarts_follows_the_channel_and_reports_errors() {
        let (mut run, mut error) = (None, None);
        let mut table = AircraftTable::default();
        let mut closing = closing_at(&mut table, 0.0);
        sync_acars(
            &mut run,
            &mut error,
            true,
            false,
            250_000.0,
            -100_000.0,
            &mut closing,
        );
        assert!(run.is_some() && error.is_none());
        run.as_mut().unwrap().samples = 7;
        // Same channel, nothing to do: the receiver stays the same.
        sync_acars(
            &mut run,
            &mut error,
            true,
            false,
            250_000.0,
            -100_000.0,
            &mut closing,
        );
        assert_eq!(run.as_ref().unwrap().samples, 7);
        // Channel moved: new receiver on the new offset.
        sync_acars(
            &mut run,
            &mut error,
            true,
            false,
            250_000.0,
            100_000.0,
            &mut closing,
        );
        assert_eq!(run.as_ref().unwrap().offset_hz(), 100_000.0);
        // Out of band: readable error and no receiver.
        sync_acars(
            &mut run,
            &mut error,
            true,
            false,
            250_000.0,
            120_000.0,
            &mut closing,
        );
        assert!(run.is_none());
        assert!(error.as_deref().unwrap().contains("ACARS not started"));
        // Back in band: it restarts and the error disappears.
        sync_acars(
            &mut run,
            &mut error,
            true,
            true,
            250_000.0,
            0.0,
            &mut closing,
        );
        assert!(run.is_some() && error.is_none());
        // Off: no receiver, no error.
        sync_acars(
            &mut run,
            &mut error,
            false,
            false,
            250_000.0,
            0.0,
            &mut closing,
        );
        assert!(run.is_none() && error.is_none());
        // No block was waiting: nothing came out.
        assert!(closing.out.is_empty());
    }
}
