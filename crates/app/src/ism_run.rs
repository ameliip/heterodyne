//! ISM sensors in the engine: one OOK channel per VFO that asks for it, one event per reading.
//! It does not depend on graphics or audio: it is tested with the `ism` preset.
//!
//! `IsmReceiver` does not hold readings waiting (a transmission comes out when the gap that
//! closes it has passed), so closing the decoding (channel or center change, ISM off, VFO
//! removed, stop) just means leaving it: the transmission in progress at that moment is not
//! read. It lasts at most a few hundred milliseconds.

use heterodyne_core::Cf32;
use heterodyne_decoders::ism::{IsmReceiver, Received};
use heterodyne_dsp::modem::{OOK_DEFAULT_BW_HZ, PulseTrain};
use std::time::{SystemTime, UNIX_EPOCH};

use crate::events::Event;
use crate::ism::event;

fn unix_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// ISM decoding running on a VFO channel.
pub struct IsmRun {
    rx: IsmReceiver,
    /// Offset from the center at which it was built.
    offset_hz: f64,
    /// Buffers reused at each block: readings and unread transmissions (the latter are not
    /// needed by the app and are discarded).
    got: Vec<Received>,
    unknown: Vec<PulseTrain>,
}

impl IsmRun {
    /// 300 kHz OOK channel on the VFO (`OOK_DEFAULT_BW_HZ`, the default width of the
    /// `cli`). With the VFO at the center and a received band no wider than 300 kHz the
    /// channel is the whole band, without a filter.
    pub fn start(sample_rate: f64, offset_hz: f64) -> Result<IsmRun, String> {
        let rx = IsmReceiver::new(sample_rate, offset_hz, OOK_DEFAULT_BW_HZ)
            .map_err(|e| format!("ISM not started: {e}"))?;
        Ok(IsmRun {
            rx,
            offset_hz,
            got: Vec::new(),
            unknown: Vec::new(),
        })
    }

    pub fn offset_hz(&self) -> f64 {
        self.offset_hz
    }

    /// OOK transmissions seen so far, read or not.
    #[cfg(test)]
    pub fn trains(&self) -> u64 {
        self.rx.stats().trains
    }

    /// Processes a wideband block: each reading goes to `out` as an event, on the channel at
    /// `center_freq` plus the VFO offset.
    pub fn process(&mut self, block: &[Cf32], center_freq: f64, out: &mut Vec<Event>) {
        self.got.clear();
        self.unknown.clear();
        self.rx.process(block, &mut self.got, &mut self.unknown);
        let freq_hz = center_freq + self.offset_hz;
        let now = unix_s();
        out.extend(self.got.drain(..).map(|r| event(&r, freq_hz, now)));
    }
}

/// Brings a VFO decoding in line with the request and with its channel. With `restart` it
/// starts over (center change); also with the channel moved or `wanted` false the old
/// decoding is closed. Returns the error if the new one does not start (for example
/// sample rate too low for OOK or channel out of band).
pub fn sync_ism(
    run: &mut Option<IsmRun>,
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
        match IsmRun::start(sample_rate, offset_hz) {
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

    /// Center of the `ism` preset: the four signals are in the 250 kHz band, and the channel
    /// at the center takes it all.
    const CENTER_HZ: f64 = 433_920_000.0;

    /// Runs the `ism` preset on a channel, `rounds` times in a row (the app plays the file
    /// in a loop), in blocks of `block_len` samples (0 = 1/40 of a second, as the app does).
    fn run_preset(offset_hz: f64, rounds: usize, block_len: usize) -> (IsmRun, Vec<Event>) {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("ism").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let fs = Reader::open(&out.meta).unwrap().sample_rate();
        let mut run = IsmRun::start(fs, offset_hz).unwrap();
        let mut events = Vec::new();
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
                run.process(&block[..n], CENTER_HZ, &mut events);
            }
        }
        (run, events)
    }

    fn rows(events: &[Event]) -> Vec<(String, String)> {
        events
            .iter()
            .map(|e| (e.detail.clone(), e.text.clone()))
            .collect()
    }

    #[test]
    fn the_preset_gives_one_event_per_reading() {
        let (run, events) = run_preset(0.0, 1, 0);
        assert_eq!(run.trains(), 5);
        assert_eq!(events.len(), 5, "{events:#?}");
        assert!(
            events
                .iter()
                .all(|e| e.protocol == "ISM" && e.freq_hz == CENTER_HZ && e.content.is_empty())
        );
        assert_eq!(
            rows(&events),
            [
                (
                    "Nexus-TH".to_string(),
                    "id 23  channel 1  battery ok  21.3 °C  45 %".to_string()
                ),
                (
                    "Prologue-TH".to_string(),
                    "type 9  id 213  channel 2  battery low  -5.4 °C  button".to_string()
                ),
                (
                    "Rubicson-Temperature".to_string(),
                    "id 75  channel 3  battery ok  26.8 °C  CRC".to_string()
                ),
                (
                    "Generic-Remote".to_string(),
                    "id 4660  command 90  tri 0Z0X01Z0ZZXX".to_string()
                ),
                (
                    "Generic-Remote".to_string(),
                    "id 4660  command 165  tri 0Z0X01Z0XXZZ".to_string()
                ),
            ]
        );
    }

    #[test]
    fn notes_carry_signal_and_repeats() {
        let (_, events) = run_preset(0.0, 1, 0);
        // Each signal is at its offset from the center (the Nexus at +40 kHz, the Prologue
        // at −30 kHz, the Rubicson at +75 kHz, the remote at −60 kHz).
        let offsets = ["+40.", "-30.", "+75.", "-60.", "-60."];
        for (e, want) in events.iter().zip(offsets) {
            assert!(e.notes.contains("dBFS, SNR "), "{}", e.notes);
            let kilohertz = e.notes.split(", ").nth(2).unwrap();
            assert!(kilohertz.starts_with(want), "{kilohertz} {want}");
        }
        // Only the remote repeats the code in the transmission.
        assert!(events[..3].iter().all(|e| !e.notes.contains("times")));
        assert!(events[3..].iter().all(|e| e.notes.ends_with("8 times")));
        assert!(events[0].line().contains("ISM  Nexus-TH  id 23"));
    }

    #[test]
    fn read_block_size_does_not_change_the_events() {
        let (_, reference) = run_preset(0.0, 1, 0);
        assert_eq!(reference.len(), 5);
        for block_len in [1000, 4097, 100_000] {
            let (_, events) = run_preset(0.0, 1, block_len);
            let strip = |v: &[Event]| -> Vec<(String, String, String)> {
                v.iter()
                    .map(|e| (e.detail.clone(), e.text.clone(), e.notes.clone()))
                    .collect()
            };
            assert_eq!(strip(&events), strip(&reference), "{block_len}");
        }
    }

    #[test]
    fn a_looped_recording_repeats_every_reading_without_a_duplicate_filter() {
        let (run, once) = run_preset(0.0, 1, 0);
        let (run2, twice) = run_preset(0.0, 2, 0);
        assert_eq!(twice.len(), 2 * once.len(), "{twice:#?}");
        assert_eq!(run2.trains(), 2 * run.trains());
        assert_eq!(rows(&twice[..5]), rows(&twice[5..]));
    }

    #[test]
    fn a_silent_block_gives_no_trains_and_no_events() {
        let mut run = IsmRun::start(250_000.0, 0.0).unwrap();
        let mut events = Vec::new();
        let silence = vec![Cf32::default(); 250_000];
        run.process(&silence, CENTER_HZ, &mut events);
        assert_eq!(run.trains(), 0);
        assert!(events.is_empty());
    }

    /// An `IsmRun` at the center that has already read the five transmissions of the preset.
    fn used_run(fs: f64) -> Option<IsmRun> {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("ism").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut run = None;
        assert_eq!(sync_ism(&mut run, true, false, fs, 0.0), None);
        let mut events = Vec::new();
        let mut reader = Reader::open(&out.meta).unwrap();
        let mut block = vec![Cf32::default(); 10_000];
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            run.as_mut()
                .unwrap()
                .process(&block[..n], CENTER_HZ, &mut events);
        }
        assert_eq!(run.as_ref().unwrap().trains(), 5);
        run
    }

    #[test]
    fn sync_starts_keeps_moves_and_stops_the_decoder() {
        let fs = 250_000.0;
        let mut run = None;
        // Not requested: nothing.
        assert_eq!(sync_ism(&mut run, false, false, fs, 0.0), None);
        assert!(run.is_none());
        // Requested: it starts.
        assert_eq!(sync_ism(&mut run, true, false, fs, 0.0), None);
        assert_eq!(run.as_ref().unwrap().offset_hz(), 0.0);
        // Same channel: the decoding stays the same, with the state it has.
        let mut run = used_run(fs);
        assert_eq!(sync_ism(&mut run, true, false, fs, 0.0), None);
        assert_eq!(run.as_ref().unwrap().trains(), 5);
        // Channel moved (2.4 MS/s leaves room): it starts over at the new offset.
        let mut run = used_run(fs);
        assert_eq!(
            sync_ism(&mut run, true, false, 2_400_000.0, -250_000.0),
            None
        );
        let moved = run.as_ref().unwrap();
        assert_eq!((moved.offset_hz(), moved.trains()), (-250_000.0, 0));
        // Center change (restart) even on the same offset.
        let mut run = used_run(fs);
        assert_eq!(sync_ism(&mut run, true, true, fs, 0.0), None);
        assert_eq!(run.as_ref().unwrap().trains(), 0);
        // Off: the decoding is closed.
        let mut run = used_run(fs);
        assert_eq!(sync_ism(&mut run, false, false, fs, 0.0), None);
        assert!(run.is_none());
    }

    #[test]
    fn sync_reports_a_channel_that_cannot_start() {
        let mut run = None;
        // A 300 kHz channel does not fit in ±125 kHz with the center at 100 kHz.
        let e = sync_ism(&mut run, true, false, 250_000.0, 100_000.0).unwrap();
        assert!(e.starts_with("ISM not started: "), "{e}");
        assert!(run.is_none());
        // Sample rate too low for OOK.
        let e = sync_ism(&mut run, true, false, 50_000.0, 0.0).unwrap();
        assert!(e.starts_with("ISM not started: "), "{e}");
        // After an error, a correct request starts and the error disappears.
        assert_eq!(sync_ism(&mut run, true, false, 250_000.0, 0.0), None);
        assert!(run.is_some());
        // A channel that does not start closes the old one anyway.
        let e = sync_ism(&mut run, true, false, 250_000.0, 100_000.0);
        assert!(e.is_some() && run.is_none());
    }

    /// Runs the preset with a restart (center change) at instant `restart_s`.
    fn run_preset_restarted(restart_s: f64) -> Vec<Event> {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("ism").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let fs = Reader::open(&out.meta).unwrap().sample_rate();
        let mut run = None;
        sync_ism(&mut run, true, false, fs, 0.0);
        let mut events = Vec::new();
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
            if !restarted && elapsed > restart_s {
                restarted = true;
                sync_ism(&mut run, true, true, fs, 0.0);
            }
            run.as_mut()
                .unwrap()
                .process(&block[..n], CENTER_HZ, &mut events);
        }
        events
    }

    fn models(events: &[Event]) -> Vec<&str> {
        events.iter().map(|e| e.detail.as_str()).collect()
    }

    #[test]
    fn a_restart_loses_only_the_transmission_in_progress() {
        // The Prologue (slow clock, 20 ms gap between packets) occupies the preset from
        // 1.2 s to a little over 2 s: a restart at 1.6 s loses it, but the Nexus before and
        // the rest after come out, and nothing invented comes out of the middle of the Prologue.
        let scenario = heterodyne_sim::preset("ism").unwrap();
        let prologue = &scenario.signals[1];
        let (on, _) = heterodyne_sim::ook_timeline(&prologue.modulation);
        let end = prologue.start_s + on.last().unwrap().1;
        assert!(end > 1.8, "{end}");
        let events = run_preset_restarted(1.6);
        assert_eq!(
            models(&events),
            [
                "Nexus-TH",
                "Rubicson-Temperature",
                "Generic-Remote",
                "Generic-Remote"
            ],
            "{events:#?}"
        );
        // Restarted in silence, between the Prologue and the Rubicson, nothing is lost.
        let events = run_preset_restarted(end + 0.1);
        assert_eq!(events.len(), 5, "{events:#?}");
    }

    /// Wideband at 1 MS/s with a Nexus at +200 kHz and a Prologue at −200 kHz (one after
    /// the other: a transmission lasts almost a second): each 300 kHz channel on its
    /// offset reads only its own sensor.
    #[test]
    fn a_channel_off_center_reads_only_its_own_sensor() {
        let scenario = heterodyne_sim::Scenario::from_toml(
            "name = \"two-sensors\"\nsample_rate = 1000000.0\ncenter_freq = 433920000.0\n\
             duration_s = 3.0\nseed = 5\nnoise_dbfs = -50.0\n\n\
             [[signals]]\nlabel = \"nexus\"\noffset_hz = 200000.0\nlevel_dbfs = -30.0\n\
             start_s = 0.1\n\n[signals.modulation]\ntype = \"ook\"\n\n\
             [[signals.modulation.messages]]\ndevice = \"nexus\"\nid = 7\nchannel = 2\n\
             temperature_c = 18.5\nhumidity = 60\n\n\
             [[signals]]\nlabel = \"prologue\"\noffset_hz = -200000.0\nlevel_dbfs = -30.0\n\
             start_s = 1.5\n\n[signals.modulation]\ntype = \"ook\"\n\n\
             [[signals.modulation.messages]]\ndevice = \"prologue\"\nid = 9\nchannel = 1\n\
             temperature_c = 22.1\nhumidity = 40\n",
        )
        .unwrap();
        let dir = tempfile::tempdir().unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let fs = Reader::open(&out.meta).unwrap().sample_rate();
        let mut runs = [
            IsmRun::start(fs, 200_000.0).unwrap(),
            IsmRun::start(fs, -200_000.0).unwrap(),
        ];
        let mut events = [Vec::new(), Vec::new()];
        let mut reader = Reader::open(&out.meta).unwrap();
        let mut block = vec![Cf32::default(); 25_000];
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            for (run, events) in runs.iter_mut().zip(&mut events) {
                run.process(&block[..n], CENTER_HZ, events);
            }
        }
        assert_eq!(models(&events[0]), ["Nexus-TH"], "{:#?}", events[0]);
        assert_eq!(models(&events[1]), ["Prologue-TH"], "{:#?}", events[1]);
        // The event frequency is that of the channel, not of the center; the carrier
        // offset (here a few kHz) is relative to the channel.
        assert_eq!(events[0][0].freq_hz, 434_120_000.0);
        assert_eq!(events[1][0].freq_hz, 433_720_000.0);
        assert!(events[0][0].text.starts_with("id 7  channel 2"));
        assert!(
            events[0][0].notes.contains(" kHz"),
            "{}",
            events[0][0].notes
        );
        let khz: f64 = events[0][0]
            .notes
            .split(", ")
            .nth(2)
            .unwrap()
            .trim_end_matches(" kHz")
            .parse()
            .unwrap();
        assert!(khz.abs() < 5.0, "{}", events[0][0].notes);
    }

    /// Runs a short OOK scenario at 250 kS/s (a remote) with the channel at the center;
    /// returns the receiver and the events.
    fn run_remote_scenario(extra: &str, messages: &[(u32, u32)]) -> (IsmRun, Vec<Event>) {
        let mut toml = format!(
            "name = \"remote\"\nsample_rate = 250000.0\ncenter_freq = 433920000.0\n\
             duration_s = 1.5\nseed = 3\nnoise_dbfs = -50.0\n\n[[signals]]\nlabel = \"t\"\n\
             offset_hz = 20000.0\nlevel_dbfs = -30.0\nstart_s = 0.1\n\n\
             [signals.modulation]\ntype = \"ook\"\n{extra}\n"
        );
        for (id, cmd) in messages {
            toml.push_str(&format!(
                "\n[[signals.modulation.messages]]\ndevice = \"remote\"\nid = {id}\n\
                 cmd = {cmd}\nrepeats = 3\n"
            ));
        }
        let scenario = heterodyne_sim::Scenario::from_toml(&toml).unwrap();
        let dir = tempfile::tempdir().unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let fs = Reader::open(&out.meta).unwrap().sample_rate();
        let mut run = IsmRun::start(fs, 0.0).unwrap();
        let mut events = Vec::new();
        let mut reader = Reader::open(&out.meta).unwrap();
        let mut block = vec![Cf32::default(); (fs / 40.0) as usize];
        loop {
            let n = reader.read(&mut block).unwrap();
            if n == 0 {
                break;
            }
            run.process(&block[..n], CENTER_HZ, &mut events);
        }
        (run, events)
    }

    #[test]
    fn unread_transmissions_give_no_events_and_are_not_kept() {
        // Pulses too long for every device: one transmission, no reading. The
        // unread transmissions are not needed by the app and do not accumulate.
        let (run, events) = run_remote_scenario(
            "clock_ppm = -100000.0\npulse_extra_us = 100.0",
            &[(4660, 90)],
        );
        assert_eq!(run.trains(), 1);
        assert!(events.is_empty(), "{events:#?}");
        assert!(run.unknown.is_empty());
    }
}
