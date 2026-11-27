//! ProVoice traffic channel: GFSK at 9600 (or 4800) baud, a 48-bit sync word and one
//! 144-bit IMBE codeword every traffic frame. Nine frames make a 180 ms superframe at
//! 9600 baud; at 4800 baud the same 192-bit frame lasts 40 ms and the decoded voice is
//! repeated to stay in real time.
//!
//! The sync word of a real ProVoice traffic channel is not published; the constant below is
//! the pattern used by the simulator. Polarity is detected from the sync, as on the control
//! channel, and the decoded 8 kHz voice is appended to the caller's buffer.

use heterodyne_core::Cf32;
use heterodyne_dsp::modem::{Channel, ChannelError, SyncSearch};

use super::{
    EdacsBaudRate, FrameStatus, IMBE_CODEWORD_BITS, IMBE_FRAME_SAMPLES, IMBE_RATE_HZ, ImbeDecoder,
};

/// Traffic-channel sync word used by the simulator (48 bits).
pub const PROVOICE_SYNC: u64 = 0xAAAA_AA5A_3C96;
/// Length of the sync word, in bits.
pub const PROVOICE_SYNC_BITS: u32 = 48;
/// Wrong sync bits tolerated.
pub const PROVOICE_SYNC_ERRORS: u32 = 3;
/// Bits of one traffic frame: 48 sync + 144 IMBE.
pub const PROVOICE_FRAME_BITS: usize = PROVOICE_SYNC_BITS as usize + IMBE_CODEWORD_BITS;
/// Voice frames in a superframe.
pub const PROVOICE_SUPERFRAME_FRAMES: usize = super::IMBE_SUPERFRAME_FRAMES;
/// Duration of one traffic frame at 9600 baud, in seconds.
pub const PROVOICE_FRAME_S: f64 = 0.020;

/// One traffic frame after FEC and synthesis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProVoiceFrame {
    /// Time the frame ended, in seconds from the start of the stream.
    pub at_s: f64,
    /// The 88 information bits recovered by the FEC.
    pub info: [u8; super::IMBE_INFO_BITS],
    /// Quality reported by the IMBE decoder.
    pub status: FrameStatus,
    /// Bits corrected by the FEC.
    pub corrected: u8,
    /// The sync arrived inverted, so the codeword was inverted too.
    pub inverted: bool,
    /// Sync bits that differed from the expected word.
    pub sync_errors: u8,
}

/// Counters of one [`ProVoiceReceiver`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ProVoiceStats {
    pub frames: u32,
    pub good: u32,
    pub corrected: u32,
    pub repeated: u32,
    pub muted: u32,
    /// Decoded samples at 8 kHz.
    pub audio_samples: u64,
    /// Sync words accepted so far.
    pub syncs: u32,
    /// Symbols produced by the FSK receiver.
    pub symbols: u64,
}

enum State {
    Hunt,
    Frame {
        index: usize,
        coded: [u8; IMBE_CODEWORD_BITS],
        inverted: bool,
        sync_errors: u8,
    },
}

/// ProVoice traffic channel: filter, FSK receiver, sync search and IMBE decoder.
pub struct ProVoiceReceiver {
    channel: Channel,
    search: SyncSearch,
    state: State,
    decoder: ImbeDecoder,
    baud_rate: EdacsBaudRate,
    /// How many times a decoded frame is repeated to fill the traffic frame at this baud rate.
    repeat: usize,
    symbols: u64,
    stats: ProVoiceStats,
}

impl ProVoiceReceiver {
    /// A 9600 baud receiver on the traffic channel at `offset_hz` from the band center.
    pub fn new(sample_rate: f64, offset_hz: f64) -> Result<Self, ChannelError> {
        Self::with_baud(sample_rate, offset_hz, EdacsBaudRate::default())
    }

    pub fn with_baud(
        sample_rate: f64,
        offset_hz: f64,
        baud_rate: EdacsBaudRate,
    ) -> Result<Self, ChannelError> {
        Self::with_baud_and_bandwidth(sample_rate, offset_hz, baud_rate, baud_rate.bandwidth_hz())
    }

    pub fn with_baud_and_bandwidth(
        sample_rate: f64,
        offset_hz: f64,
        baud_rate: EdacsBaudRate,
        bandwidth_hz: f64,
    ) -> Result<Self, ChannelError> {
        // A 192-bit frame carries 20 ms of voice at 9600 baud and 40 ms at 4800, so the
        // decoded frame is repeated to keep the audio in real time.
        let repeat = (9_600.0 / baud_rate.baud()).round().max(1.0) as usize;
        Ok(ProVoiceReceiver {
            channel: Channel::new(sample_rate, offset_hz, bandwidth_hz, baud_rate.baud())?,
            search: SyncSearch::new(PROVOICE_SYNC, PROVOICE_SYNC_BITS, PROVOICE_SYNC_ERRORS),
            state: State::Hunt,
            decoder: ImbeDecoder::new(),
            baud_rate,
            repeat,
            symbols: 0,
            stats: ProVoiceStats::default(),
        })
    }

    /// Processes a wideband block. Completed frames go to `frames`; the decoded voice, at
    /// 8 kHz, is appended to `audio`.
    pub fn process(
        &mut self,
        input: &[Cf32],
        frames: &mut Vec<ProVoiceFrame>,
        audio: &mut Vec<f32>,
    ) {
        let ProVoiceReceiver {
            channel,
            search,
            state,
            decoder,
            baud_rate,
            repeat,
            symbols,
            stats,
        } = self;
        channel.process(input, |soft, _| {
            *symbols += 1;
            stats.symbols += 1;
            let bit = soft > 0.0;
            if let State::Hunt = state {
                if let Some(hit) = search.push(bit) {
                    stats.syncs += 1;
                    *state = State::Frame {
                        index: 0,
                        coded: [0; IMBE_CODEWORD_BITS],
                        inverted: hit.inverted,
                        sync_errors: hit.errors as u8,
                    };
                }
                return;
            }
            let (complete, coded, inverted, sync_errors) = match state {
                State::Hunt => unreachable!(),
                State::Frame {
                    index,
                    coded,
                    inverted,
                    sync_errors,
                } => {
                    coded[*index] = u8::from(bit != *inverted);
                    *index += 1;
                    (
                        *index == IMBE_CODEWORD_BITS,
                        *coded,
                        *inverted,
                        *sync_errors,
                    )
                }
            };
            if !complete {
                return;
            }
            *state = State::Hunt;
            let at_s = *symbols as f64 / baud_rate.baud();
            let mut pcm = [0.0f32; IMBE_FRAME_SAMPLES];
            let status = decoder.decode(&coded, &mut pcm);
            let corrected = decoder.last_corrected();
            let info = *decoder.last_info();
            stats.frames += 1;
            match status {
                FrameStatus::Good => stats.good += 1,
                FrameStatus::Corrected(_) => stats.corrected += 1,
                FrameStatus::Repeated => stats.repeated += 1,
                FrameStatus::Muted => stats.muted += 1,
            }
            stats.audio_samples += (pcm.len() * *repeat) as u64;
            for _ in 0..*repeat {
                audio.extend_from_slice(&pcm);
            }
            frames.push(ProVoiceFrame {
                at_s,
                info,
                status,
                corrected,
                inverted,
                sync_errors,
            });
        });
    }

    /// End of stream: an incomplete frame is discarded.
    pub fn finish(&mut self) {
        self.state = State::Hunt;
        self.decoder.reset();
    }

    pub fn stats(&self) -> ProVoiceStats {
        self.stats
    }

    pub fn imbe_stats(&self) -> super::ImbeStats {
        self.decoder.stats()
    }

    /// True while a codeword is being collected.
    pub fn in_sync(&self) -> bool {
        !matches!(self.state, State::Hunt)
    }

    pub fn baud_rate(&self) -> EdacsBaudRate {
        self.baud_rate
    }

    /// Sample rate of the decoded voice.
    pub fn audio_rate_hz(&self) -> f64 {
        IMBE_RATE_HZ
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use heterodyne_core::sigmf::Reader;

    fn decode(offset: f64, block: usize) -> (Vec<ProVoiceFrame>, Vec<f32>, ProVoiceStats) {
        decode_after(offset, block, 0)
    }

    fn decode_after(
        offset: f64,
        block: usize,
        skip: usize,
    ) -> (Vec<ProVoiceFrame>, Vec<f32>, ProVoiceStats) {
        let dir = tempfile::tempdir().unwrap();
        let scenario = heterodyne_sim::preset("edacs-trunk").unwrap();
        let out = heterodyne_sim::write_recording(&scenario, dir.path()).unwrap();
        let mut reader = Reader::open(&out.meta).unwrap();
        let fs = reader.sample_rate();
        let mut rx = ProVoiceReceiver::new(fs, offset).unwrap();
        let mut frames = Vec::new();
        let mut audio = Vec::new();
        let mut buf = vec![Cf32::default(); block];
        let mut seen = 0usize;
        loop {
            let n = reader.read(&mut buf).unwrap();
            if n == 0 {
                break;
            }
            seen += n;
            if seen <= skip {
                continue;
            }
            rx.process(&buf[..n], &mut frames, &mut audio);
        }
        rx.finish();
        (frames, audio, rx.stats())
    }

    #[test]
    fn locks_mid_stream() {
        // A receiver that starts following the call after the grant, inside the key-up
        // preamble, still catches every voice frame.
        let (frames, audio, stats) = decode_after(50_000.0, 6_250, 45_000);
        assert_eq!(frames.len(), 36, "{stats:?}");
        assert_eq!(audio.len(), 36 * IMBE_FRAME_SAMPLES);
    }

    #[test]
    fn decodes_the_provoice_carrier_against_the_ground_truth() {
        let scenario = heterodyne_sim::preset("edacs-trunk").unwrap();
        let want = heterodyne_sim::provoice_infos(&scenario.signals[3].modulation);
        assert!(!want.is_empty());
        let (frames, audio, stats) = decode(50_000.0, 65_536);
        let got: Vec<_> = frames
            .iter()
            .filter(|frame| frame.status.ok())
            .map(|frame| frame.info)
            .collect();
        assert_eq!(got, want);
        assert_eq!(stats.frames as usize, want.len());
        assert_eq!(stats.good + stats.corrected, stats.frames);
        assert_eq!(audio.len(), want.len() * IMBE_FRAME_SAMPLES);
        assert!(audio.iter().any(|&sample| sample.abs() > 0.1));
        assert!(!frames[0].inverted);
        assert_eq!(frames[0].sync_errors, 0);
    }

    #[test]
    fn output_does_not_depend_on_block_size() {
        let a = decode(50_000.0, 1);
        let b = decode(50_000.0, 4_096);
        assert_eq!(a.0, b.0);
        assert_eq!(a.1, b.1);
        assert_eq!(a.2, b.2);
    }

    #[test]
    fn refuses_a_channel_outside_the_band() {
        assert!(ProVoiceReceiver::new(100_000.0, 80_000.0).is_err());
    }
}
