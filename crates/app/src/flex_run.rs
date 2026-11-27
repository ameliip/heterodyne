//! FLEX in the engine: one 2- and 4-level receiver per VFO that asks for it, one event per
//! page. It does not depend on graphics or audio: it is tested with the `flex` preset.
//!
//! FlexReceiver does not hold pages waiting (each page comes out at the end of its frame),
//! so closing the decoding (channel or center change, FLEX off, VFO removed, stop)
//! just means leaving it: the frame in progress at that moment is not read.

use heterodyne_core::Cf32;
use heterodyne_decoders::flex::{FlexReceiver, Received};
use std::time::{SystemTime, UNIX_EPOCH};

use crate::events::Event;
use crate::flex::event;

fn unix_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// FLEX decoding running on a VFO channel.
pub struct FlexRun {
    rx: FlexReceiver,
    /// Offset from the center at which it was built.
    offset_hz: f64,
}

impl FlexRun {
    /// 20 kHz channel on the VFO (the default decoder width).
    pub fn start(sample_rate: f64, offset_hz: f64) -> Result<FlexRun, String> {
        let rx = FlexReceiver::standard(sample_rate, offset_hz)
            .map_err(|e| format!("FLEX not started: {e}"))?;
        Ok(FlexRun { rx, offset_hz })
    }

    pub fn offset_hz(&self) -> f64 {
        self.offset_hz
    }

    /// Frames with valid sync and FIW seen so far.
    #[cfg(test)]
    pub fn frames(&self) -> u32 {
        self.rx.stats().frames
    }

    /// Processes a wideband block: each page read goes to `out` as an event, on the
    /// channel at `center_freq` plus the VFO offset.
    pub fn process(
        &mut self,
        block: &[Cf32],
        center_freq: f64,
        scratch: &mut Vec<Received>,
        out: &mut Vec<Event>,
    ) {
        scratch.clear();
        self.rx.process(block, scratch);
        let freq_hz = center_freq + self.offset_hz;
        let now = unix_s();
        out.extend(
            scratch
                .drain(..)
                .map(|received| event(&received.message, freq_hz, now)),
        );
    }
}

/// Brings a VFO decoding in line with the request and with its channel. With `restart` it
/// starts over (center change); also with the channel moved or `wanted` false the old
/// decoding is closed. Returns the error if the new one does not start (for example
/// sample rate too low for FLEX or channel out of band).
pub fn sync_flex(
    run: &mut Option<FlexRun>,
    wanted: bool,
    restart: bool,
    sample_rate: f64,
    offset_hz: f64,
) -> Option<String> {
    let moved = run.as_ref().is_some_and(|r| r.offset_hz() != offset_hz);
    if restart || moved || !wanted {
        *run = None;
    }
    if wanted && run.is_none() {
        match FlexRun::start(sample_rate, offset_hz) {
            Ok(started) => *run = Some(started),
            Err(e) => return Some(e),
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;

    /// Center of the `flex` preset: the signals are at +50 kHz (1600/2), −50 kHz (3200/4),
    /// +100 kHz (6400/4) and −100 kHz (3200/2); at 0 there is nothing.
    const CENTER_HZ: f64 = 169_600_000.0;

    /// Runs the `flex` preset on a channel, `rounds` times in a row (the app plays the file
    /// in a loop), in blocks of `block_len` samples (0 = 1/40 of a second, as the app does).
    fn run_preset(offset_hz: f64, rounds: usize, block_len: usize) -> (FlexRun, Vec<Event>) {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("flex").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let fs = Reader::open(&out.meta).unwrap().sample_rate();
        let mut run = FlexRun::start(fs, offset_hz).unwrap();
        let (mut scratch, mut events) = (Vec::new(), Vec::new());
        let len = if block_len == 0 {
            (fs / 40.0) as usize
        } else {
            block_len
        };
        let mut block = vec![Cf32::default(); len];
        for _ in 0..rounds {
            let mut reader = Reader::open(&out.meta).unwrap();
            loop {
                let n = reader.read(&mut block).unwrap();
                if n == 0 {
                    break;
                }
                run.process(&block[..n], CENTER_HZ, &mut scratch, &mut events);
            }
        }
        (run, events)
    }

    fn details(events: &[Event]) -> Vec<&str> {
        events.iter().map(|e| e.detail.as_str()).collect()
    }

    #[test]
    fn mode_1600_gives_the_five_pages_of_the_preset() {
        let (run, events) = run_preset(50_000.0, 1, 0);
        assert_eq!(run.frames(), 1);
        assert_eq!(events.len(), 5, "{events:#?}");
        assert!(
            events
                .iter()
                .all(|e| e.protocol == "FLEX" && e.freq_hz == 169_650_000.0)
        );
        assert_eq!(events[0].detail, "CAP 1234567  1600/2  03.010A  ALFK");
        assert_eq!(events[0].text, "Prova Heterodyne: FLEX 1600");
        assert!(events[0].notes.is_empty());
        assert_eq!(events[1].detail, "CAP 200  1600/2  03.010A  NUM");
        assert_eq!(events[1].text, "0612-345 678");
        assert_eq!(events[2].detail, "CAP 77  1600/2  03.010A  TONE");
        assert!(events[2].text.is_empty());
        assert_eq!(events[3].detail, "CAP 4242  1600/2  03.010A  SHORT");
        assert_eq!(events[3].text, "911");
        // The long capcode is flagged only on the page that has it.
        assert_eq!(events[4].detail, "CAP 123456789  1600/2  03.010A  ALFK");
        assert_eq!(events[4].text, "Capcode lungo");
        assert_eq!(events[4].notes, "long capcode");
        assert!(events[..4].iter().all(|e| e.notes.is_empty()));
        assert!(events[4].line().ends_with("Capcode lungo  [long capcode]"));
    }

    #[test]
    fn four_level_and_fast_modes_show_phase_and_mode() {
        let (_, events) = run_preset(-50_000.0, 1, 0);
        assert_eq!(events.len(), 3, "{events:#?}");
        assert!(events.iter().all(|e| e.freq_hz == 169_550_000.0));
        assert!(
            details(&events)
                .iter()
                .all(|d| d.contains("  3200/4  07.127"))
        );
        assert!(events.iter().any(|e| {
            e.detail == "CAP 1000002  3200/4  07.127C  ALFK" && e.text == "Fase C a quattro livelli"
        }));
        // Phases A and C, in order: one A and two C.
        let phases: Vec<char> = events
            .iter()
            .map(|e| e.detail.split("  ").nth(2).unwrap().chars().last().unwrap())
            .collect();
        assert_eq!(phases, ['A', 'C', 'C'], "{events:#?}");

        let (_, events) = run_preset(100_000.0, 1, 0);
        assert_eq!(events.len(), 4, "{events:#?}");
        let last = events
            .iter()
            .find(|e| e.detail == "CAP 2500000000  6400/4  00.000D  NUM")
            .expect("the long capcode numeric in phase D");
        assert_eq!(last.text, "4444 5555");
        assert_eq!(last.notes, "long capcode");
        assert!(events.iter().all(|e| e.freq_hz == 169_700_000.0));
    }

    #[test]
    fn two_frames_wrap_the_cycle_counter() {
        let (run, events) = run_preset(-100_000.0, 1, 0);
        assert_eq!(run.frames(), 2);
        assert_eq!(events.len(), 3, "{events:#?}");
        let seconda = events
            .iter()
            .find(|e| e.detail == "CAP 1  3200/2  00.000A  ALFK")
            .expect("the second frame, after the 14.127 -> 00.000 wrap");
        assert_eq!(seconda.text, "Seconda trama");
        assert!(
            events
                .iter()
                .any(|e| e.detail == "CAP 9999  3200/2  00.000C  ALFK")
        );
        // The long text that fills phase A is in the previous frame.
        assert!(events[0].detail.contains("14.127A"), "{events:#?}");
        assert!(events.iter().all(|e| e.freq_hz == 169_500_000.0));
    }

    #[test]
    fn an_empty_channel_gives_no_frames_and_no_events() {
        let (run, events) = run_preset(0.0, 1, 0);
        assert_eq!(run.frames(), 0);
        assert!(events.is_empty(), "{events:#?}");
    }

    #[test]
    fn read_block_size_does_not_change_the_events() {
        for offset in [50_000.0, -50_000.0, 100_000.0, -100_000.0] {
            let (_, reference) = run_preset(offset, 1, 0);
            assert!(!reference.is_empty());
            for block_len in [1000, 4097, 100_000] {
                let (_, events) = run_preset(offset, 1, block_len);
                let strip = |v: &[Event]| -> Vec<(String, String, String)> {
                    v.iter()
                        .map(|e| (e.detail.clone(), e.text.clone(), e.notes.clone()))
                        .collect()
                };
                assert_eq!(strip(&events), strip(&reference), "{offset} {block_len}");
            }
        }
    }

    #[test]
    fn a_looped_recording_repeats_every_page_without_a_duplicate_filter() {
        let (run, once) = run_preset(50_000.0, 1, 0);
        let (run2, twice) = run_preset(50_000.0, 2, 0);
        assert_eq!(twice.len(), 2 * once.len(), "{twice:#?}");
        assert_eq!(run2.frames(), 2 * run.frames());
        assert_eq!(details(&twice[..5]), details(&twice[5..]));
    }

    /// A `FlexRun` at +50 kHz that has already read the preset frame (`frames()` = 1).
    fn used_run(fs: f64) -> Option<FlexRun> {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("flex").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut run = None;
        assert_eq!(sync_flex(&mut run, true, false, fs, 50_000.0), None);
        let (mut scratch, mut events) = (Vec::new(), Vec::new());
        let mut reader = Reader::open(&out.meta).unwrap();
        let mut block = vec![Cf32::default(); 10_000];
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            run.as_mut()
                .unwrap()
                .process(&block[..n], CENTER_HZ, &mut scratch, &mut events);
        }
        assert_eq!(run.as_ref().unwrap().frames(), 1);
        run
    }

    #[test]
    fn sync_starts_keeps_moves_and_stops_the_decoder() {
        let fs = 250_000.0;
        let mut run = None;
        // Not requested: nothing.
        assert_eq!(sync_flex(&mut run, false, false, fs, 50_000.0), None);
        assert!(run.is_none());
        // Requested: it starts.
        assert_eq!(sync_flex(&mut run, true, false, fs, 50_000.0), None);
        assert_eq!(run.as_ref().unwrap().offset_hz(), 50_000.0);
        // Same channel: the decoding stays the same, with the state it has.
        let mut run = used_run(fs);
        assert_eq!(sync_flex(&mut run, true, false, fs, 50_000.0), None);
        assert_eq!(run.as_ref().unwrap().frames(), 1);
        // Channel moved: it starts over at the new offset.
        assert_eq!(sync_flex(&mut run, true, false, fs, -50_000.0), None);
        let moved = run.as_ref().unwrap();
        assert_eq!((moved.offset_hz(), moved.frames()), (-50_000.0, 0));
        // Center change (restart) even on the same offset.
        let mut run = used_run(fs);
        assert_eq!(sync_flex(&mut run, true, true, fs, 50_000.0), None);
        assert_eq!(run.as_ref().unwrap().frames(), 0);
        // Off: the decoding is closed.
        let mut run = used_run(fs);
        assert_eq!(sync_flex(&mut run, false, false, fs, 50_000.0), None);
        assert!(run.is_none());
    }

    #[test]
    fn sync_reports_a_channel_that_cannot_start() {
        let mut run = None;
        // A 20 kHz channel does not fit in ±120 kHz with the center at 115 kHz.
        let e = sync_flex(&mut run, true, false, 250_000.0, 115_000.0).unwrap();
        assert!(e.starts_with("FLEX not started: "), "{e}");
        assert!(run.is_none());
        // Sample rate too low for the 20 kHz channel.
        let e = sync_flex(&mut run, true, false, 20_000.0, 0.0).unwrap();
        assert!(e.starts_with("FLEX not started: "), "{e}");
        // After an error, a correct request starts and the error disappears.
        assert_eq!(sync_flex(&mut run, true, false, 250_000.0, 0.0), None);
        assert!(run.is_some());
        // A channel that does not start closes the old one anyway.
        let e = sync_flex(&mut run, true, false, 250_000.0, 115_000.0);
        assert!(e.is_some() && run.is_none());
    }

    #[test]
    fn a_run_restarted_mid_stream_still_reads_the_next_frames() {
        // The center changes halfway: the decoding starts over and reads the later frames,
        // without pages invented from the middle of a frame.
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("flex").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let fs = Reader::open(&out.meta).unwrap().sample_rate();
        let mut run = None;
        sync_flex(&mut run, true, false, fs, -100_000.0);
        let (mut scratch, mut events) = (Vec::new(), Vec::new());
        let mut reader = Reader::open(&out.meta).unwrap();
        let mut block = vec![Cf32::default(); (fs / 40.0) as usize];
        let mut elapsed = 0.0;
        let mut restarted = false;
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            elapsed += n as f64 / fs;
            if !restarted && elapsed > 2.5 {
                restarted = true;
                sync_flex(&mut run, true, true, fs, -100_000.0);
            }
            run.as_mut()
                .unwrap()
                .process(&block[..n], CENTER_HZ, &mut scratch, &mut events);
        }
        // Everything that comes out is a real page of the preset.
        assert!(
            events
                .iter()
                .all(|e| e.detail.starts_with("CAP ") && e.detail.contains("3200/2")),
            "{events:#?}"
        );
        assert!(events.len() <= 3, "{events:#?}");
    }
}
