//! Test IQ signal generator with "ground truth".
//!
//! A [`Scenario`] describes a band with several signals; [`generate`] produces the samples
//! in blocks and [`write_recording`] saves them as SigMF next to a `.truth.json` file that
//! states exactly what the file contains. The decoder tests rely on that.

mod acars;
mod adsb;
mod aprs;
mod dmr;
mod dmr_codes;
mod edacs;
mod flex;
mod generate;
mod ism;
mod mic_e;
mod pocsag;
mod presets;
mod provoice;
mod rng;
mod scenario;
mod tetra;
pub mod tetra_codes;
mod tetra_upper;
mod truth;

pub use acars::{
    ACARS_BAUD, ACARS_HIGH_HZ, ACARS_LOW_HZ, ACARS_MAX_TEXT, ACARS_PREKEY_BITS, AcarsBitError,
    AcarsMessage, MskAudio, acars_bcs, acars_bits, acars_duration_s, odd_parity,
};
pub use adsb::{BitError, ModeSMessage, SimFrame, cpr_encode, mode_s_chips, mode_s_parity};
pub use aprs::{
    APRS_BAUD, APRS_MARK_HZ, APRS_MAX_AUDIO_HZ, APRS_SPACE_HZ, AprsPacket, aprs_symbols, crc16_x25,
    hdlc_bits,
};
pub use dmr::{
    DMR_BAUD, DMR_DATA_TYPES, DMR_DEVIATION_HZ, DMR_ROLLOFF, DMR_SLOT_SYMBOLS, DmrBurstTruth,
    DmrCallTruth, DmrOptions, DmrTx, DmrWave, dmr_slot_type, dmr_tact, dmr_transmission,
};
pub use edacs::{
    EDACS_BAUD, EDACS_DEVIATION_HZ, EDACS_DISTINCT_WORDS, EDACS_FRAME_BITS, EDACS_FRAME_S,
    EDACS_INFO_BITS, EDACS_NARROW_BAUD, EDACS_NARROW_DEVIATION_HZ, EDACS_PAYLOAD_BITS, EDACS_SYNC,
    EDACS_SYNC_BITS, EDACS_WORD_BITS, EDACS_WORDS, EdacsFrame, EdacsMessage, EdacsService,
    ccw_word, edacs_bits, edacs_codeword, edacs_default_deviation, edacs_frame_bits,
    edacs_frames_from_messages, edacs_message_words, edacs_padded_messages, opcode,
};
pub use flex::{
    FLEX_BAUD, FLEX_DEVIATION_HZ, FLEX_FRAME_S, FLEX_MAX_CAPCODE, FLEX_MAX_SHORT_CAPCODE,
    FLEX_MIN_LONG_CAPCODE, FLEX_NUMERIC_DIGITS, FLEX_PHASE_WORDS, FlexFrame, FlexMessage, FlexMode,
    flex_codeword, flex_frame_symbols, flex_frames,
};
pub use generate::{BLOCK_SIZE, GenStats, generate};
pub use ism::{ISM_TAIL_US, IsmMessage, Pulse};
pub use mic_e::MicEReport;
pub use pocsag::{
    NUMERIC_DIGITS, POCSAG_IDLE, POCSAG_MAX_ADDRESS, POCSAG_PREAMBLE_BITS, POCSAG_SYNC,
    PocsagMessage, pocsag_bits, pocsag_codeword,
};
pub use presets::{PRESET_NAMES, preset};
pub use provoice::{
    ImbeFrame, PROVOICE_CODEWORD_BITS, PROVOICE_FRAME_BITS, PROVOICE_INFO_BITS,
    PROVOICE_PREAMBLE_BITS, PROVOICE_SYNC, PROVOICE_SYNC_BITS, PROVOICE_TAIL_BITS, expanded_frames,
    provoice_bits, provoice_codeword, provoice_frame_bits, provoice_signal_infos,
};
pub use scenario::provoice_infos;
pub use scenario::provoice_signal_frames;
pub use scenario::{
    ACARS_OCCUPIED_BW_HZ, CTCSS_DEFAULT_LEVEL, FskParams, ImpulseNoise, Modulation,
    OOK_OCCUPIED_BW_HZ, Scenario, ScenarioError, Signal, acars_bursts, bits_to_hex,
    dmr_signal_bursts, dmr_signal_calls, dmr_signal_short_lc, dmr_signal_tx, flex_mode,
    flex_signal_frames, hex_to_bits, mode_s_frames, ook_timeline, tetra_signal_bursts,
    tetra_signal_tx,
};
pub use scenario::{edacs_signal_frames, edacs_signal_messages};
pub use tetra::{
    TETRA_BAUD, TETRA_BURST_NAMES, TETRA_QUIET_BURSTS, TETRA_ROLLOFF, TETRA_SLOT_SYMBOLS,
    TetraBlockTruth, TetraBurstTruth, TetraCell, TetraTrunk, TetraTx, TetraWave,
    tetra_cell_transmission, tetra_transmission, tetra_trunk_transmission,
};
pub use tetra_upper::{TetraCallTruth, TetraL3Truth, TetraSduTruth, TetraSegmentTruth};
pub use truth::{Error, Output, SignalTruth, TRUTH_EXT, Truth, truth_path, write_recording};
