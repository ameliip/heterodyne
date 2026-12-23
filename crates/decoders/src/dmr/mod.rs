//! DMR (ETSI TS 102 361, Tier I and II): from 4FSK symbols at 4800 baud to bursts and
//! level 2 events.
//!
//! 30 ms bursts (264 bits): 108 bits, 48-bit sync or EMB in the middle, 108 bits; on the
//! repeater every burst is preceded by the 24 CACH bits. [`DmrReceiver`] (from an IQ
//! channel) and [`DmrAudioReceiver`] (from discriminator audio) combine the modem
//! ([`heterodyne_dsp::modem::Fsk4Receiver`]) and [`DmrDecoder`], which finds the syncs
//! (repeater, terminal, direct mode; voice or data), chooses the polarity, reads slot type,
//! CACH (TACT and Short LC), the content of data bursts (voice header and terminator with
//! their LC, CSBK) and the B-F voice bursts of a superframe from their EMB, with the
//! embedded LC. [`CallTracker`] derives the [`Event`]s from them: a call, a CSBK, a Short LC.
//! The 216 voice bits of the A-F bursts are de-interleaved and decoded (`voice`) into three
//! AMBE+2 49-bit payloads per burst, with their Golay error count and the encrypted flag from
//! the EMB; native pure-Rust AMBE+2 speech synthesis is provided by [`AmbeNativeVocoder`].
//! Data bursts are decoded too: PI header, data header (all formats), USBD, multi-block CSBK
//! headers/continuations, and rate 1/2, 3/4 and 1 data blocks; clear application payloads
//! (text/SMS, UDT, defined short data, GPS/NMEA, LRRP and telemetry) become structured events.

pub mod ambe_native;
mod apps;
mod bptc;
mod cach;
mod calls;
mod crc;
mod csbk;
mod data;
mod decoder;
mod emb;
mod fec;
mod lc;
mod link;
mod receiver;
mod slot_type;
mod sync;
mod trellis;
mod voice;

pub use ambe_native::AmbeNativeVocoder;
pub use apps::{
    DataEvent, DataPacket, LocationReport, LocationSource, LrrpReport, PacketKind, SmsMessage,
    TelemetryReport,
};
pub use cach::{Cach, ShortLc, SystemParms, Tact};
pub use calls::{
    CALL_TIMEOUT_S, Call, CallEnd, CallTracker, CsbkEvent, Event, LcSource, MbcEvent, VoiceState,
};
pub use csbk::Csbk;
pub use csbk::{
    AbsoluteFrequency, AdjacentSite, BCAST_ABSOLUTE_FREQUENCY, BCAST_ADJACENT_SITE,
    BCAST_CHAN_FREQ, BroadcastAdjacentSite, BsDownAct, CallEndInfo, CapacityPlus, ConnectPlus,
    CsbkBody, CsbkCrcError, CsbkMessage, CsbkSystem, CsbkTier, Grant, GrantKind, NackRsp, PreCsbk,
    UuAnswer, UuVoiceRequest, decode_csbk_bits_masked, format_csbk_crc_failure,
    mbc_absolute_frequency, syscode_network_site,
};
pub use data::{
    ConfirmedBlock, DataBlock, DataFormat, DataHeader, DataRate, MbcContinuation, PiHeader,
    UdtFormat, Usbd,
};
pub use decoder::{Burst, CsbkDiagnostic, DmrDecoder, Polarity, Stats};
pub use emb::Emb;
pub use lc::{Lc, LcKind};
pub use link::Content;
pub use receiver::{
    DEFAULT_BANDWIDTH_HZ, DMR_BAUD, DMR_DEVIATION_HZ, DmrAudioReceiver, DmrReceiver, Received,
};
pub use slot_type::{DataType, MAX_CORRECTED, SlotType, golay_20_8_decode, golay_20_8_encode};
pub use sync::{
    MAX_SYNC_ERRORS, SYNC_SYMBOLS, Station, SyncMatch, dibit_level, find_sync, invert, level_dibit,
    sync_signs,
};
pub use voice::{
    NoVocoder, VOICE_BITS, VOICE_CHANNEL_BITS, VOICE_FRAME_SAMPLES, VOICE_FRAMES, VOICE_INFO_BITS,
    VOICE_RATE, Vocoder, VoiceFrame, decode_bits, decode_burst, decode_frame, deinterleave,
    extract_bits,
};
