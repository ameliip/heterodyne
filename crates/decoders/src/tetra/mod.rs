//! TETRA (ETSI EN 300 392-2), continuous downlink: from the IQ samples to the bursts.
//!
//! π/4-DQPSK at 18 000 symbols/s with a root-raised-cosine filter (roll-off 0.35); timeslot
//! of 255 symbols (510 bits, 14.17 ms), four per frame. [`TetraReceiver`] combines the channel
//! filter, the modem ([`heterodyne_dsp::modem::DqpskReceiver`]) and [`BurstSync`], which finds
//! the bursts from their training sequences: synchronization (SB, with the y training) and
//! normal (NDB with n, NDB_SF with p).
//!
//! Above the bursts, [`LowerMac`] does the physical layer and the lower MAC: descrambling,
//! deinterleaving, Viterbi and CRC ([`coding`]), then BSCH (cell and TDMA time), AACH and the
//! control blocks with the MAC PDU type and the SYSINFO ([`pdu`]).
//!
//! Above the control blocks, [`UpperMac`] does the upper MAC (PDU association, complete
//! MAC-RESOURCE, ACCESS-DEFINE, reassembly of MAC-RESOURCE, MAC-FRAG and MAC-END) and hands
//! the TM-SDUs to the LLC ([`Llc`]) and to layer 3 ([`L3`]: MLE with the neighbour cells, MM,
//! CMCE); [`CallTracker`] derives one event per call from them.
//!
//! [`TrafficTracker`] follows the traffic of the carrier (AACH with the usage marker, slot
//! stealing, TCH blocks per call) and passes it to the calls.
//!
//! Not done yet (later blocks): voice (ACELP codec), the other carriers.

mod burst;
mod calls;
pub mod coding;
pub mod l3;
pub mod lip;
pub mod llc;
mod mac;
pub mod mle;
pub mod pdu;
mod reader;
mod receiver;
pub mod security;
pub mod sndcp;
mod sync;
pub mod traffic;
pub mod upper;
pub mod voice;

pub use burst::{
    Burst, BurstKind, FREQ_FIELD_AT, MAX_NORMAL_ERRORS, MAX_SYNC_ERRORS, NORMAL_TRAINING_AT,
    SLOT_BITS, SLOT_SYMBOLS, SYNC_TRAINING_AT, TETRA_BAUD, TETRA_ROLLOFF, TRAINING_N, TRAINING_P,
    TRAINING_Q, TRAINING_Y, classify, freq_field_bit, freq_field_errors, mismatches,
};
pub use calls::{Call, CallTracker};
pub use l3::{Cmce, L3, Mle, NeighbourCell, NetworkTime};
pub use llc::{Llc, LlcKind};
pub use mac::{Cell, Channel, Content, LowerMac, MacBlock, MacStats};
pub use pdu::{
    AccessAssign, Address, CellCapabilities, MacPdu, Resource, SERVICE_NAMES, SyncPdu, SysInfo,
    TdmaTime,
};
pub use receiver::{DEFAULT_BANDWIDTH_HZ, Stats, TetraReceiver};
pub use sndcp::{IpHeader, SnPdu, Sndcp};
pub use sync::{BurstSync, MAX_MISSES, SyncStats};
pub use traffic::{
    Allocation, Segment, TchBlock, TrafficEnd, TrafficEvent, TrafficStats, TrafficTracker,
};
pub use upper::{AccessDefine, ChanAlloc, TmSdu, UpperEvent, UpperMac, UpperStats};
