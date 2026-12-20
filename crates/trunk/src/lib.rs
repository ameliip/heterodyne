//! Multi-carrier trunking (blocks 43 and 49).
//!
//! The main (control) carrier of a TETRA cell signals the channel allocations: a call is
//! assigned a traffic channel on this carrier or on another one. The block 39 tracker already
//! follows the traffic on this carrier; here the tracker follows the calls assigned to
//! *another* carrier: it turns the allocation into a tuning request for a VFO
//! ([`Tracker`], the assignment state machine with talkgroup priority and VFO release), and
//! [`TrafficRun`] receives one traffic carrier and collects its traffic segments so the caller
//! can decode the ACELP voice of each call.
//!
//! EDACS does not allocate timeslots but whole carriers identified by an LCN: [`LcnTable`]
//! maps the site's LCNs to frequencies and [`EdacsTracker`] follows the grants, releasing the
//! channel on `Idle` or after a timeout. Analog grants are playable with an NFM demodulator;
//! ProVoice and encrypted ones are only tracked.
//!
//! All of this is pure logic on top of `heterodyne-decoders`; the DSP runs in the decoders.
//! The `cli` and the app wire the trackers to real receivers.

mod dmr;
mod dmr_learn;
mod edacs;
mod run;
mod tracker;

pub use dmr::{
    DEFAULT_MAX_CHANNELS as DMR_DEFAULT_MAX_CHANNELS, DEFAULT_TIMEOUT_S as DMR_DEFAULT_TIMEOUT_S,
    DmrAction, DmrCall, DmrChannelTable, DmrDataRevert, DmrFollow, DmrNeighbor, DmrPreamble,
    DmrSite, DmrTableError, DmrTracker, SITE_MATCH_HZ,
};
pub use dmr_learn::{
    DmrLearner, DmrLearnerScanner, DmrObservation, DmrTraffic, DmrWidebandScanner,
};
pub use edacs::{
    DEFAULT_MAX_CHANNELS, DEFAULT_TIMEOUT_S, EdacsAction, EdacsCall, EdacsFollow, EdacsTracker,
    LCN_MAX, LCN_MIN, LcnError, LcnTable,
};
pub use run::TrafficRun;
pub use tracker::{Action, Follow, Tracker};
