//! A receiver that follows one traffic carrier and hands out its traffic as it happens.
//!
//! The main (control) carrier stays on the MCCH; a traffic carrier carries only the traffic
//! of the calls assigned to it: the AACH marks the traffic timeslots with the call's usage
//! marker, the bursts carry TCH blocks (the voice). This receiver runs the same chain as the
//! control carrier (bursts → MAC low → traffic tracker) and forwards the traffic events in
//! order — the TCH blocks as they arrive, so the caller can decode the ACELP voice of the call
//! that owns the marker in streaming instead of waiting for the finished segment (which would
//! delay and possibly truncate the head of a transmission).

use heterodyne_core::Cf32;
use heterodyne_decoders::tetra::{
    Burst, LowerMac, MacBlock, TetraReceiver, TrafficEvent, TrafficTracker,
};

/// Decoding in flight on one traffic carrier.
pub struct TrafficRun {
    rx: TetraReceiver,
    mac: LowerMac,
    traffic: TrafficTracker,
    // Scratch buffers, reused at every block.
    bursts: Vec<Burst>,
    blocks: Vec<MacBlock>,
    events: Vec<TrafficEvent>,
}

impl TrafficRun {
    /// Channel 30 kHz wide on the carrier at `offset_hz` from the band centre.
    pub fn start(sample_rate: f64, offset_hz: f64) -> Result<TrafficRun, String> {
        let rx = TetraReceiver::standard(sample_rate, offset_hz)
            .map_err(|e| format!("TETRA did not start: {e}"))?;
        Ok(TrafficRun {
            rx,
            mac: LowerMac::new(),
            traffic: TrafficTracker::new(),
            bursts: Vec::new(),
            blocks: Vec::new(),
            events: Vec::new(),
        })
    }

    /// Processes a wideband block; the traffic events go to `out`, in order: the TCH blocks
    /// as they arrive and the finished segments when their transmission ends.
    pub fn process(&mut self, block: &[Cf32], out: &mut Vec<TrafficEvent>) {
        self.rx.process(block, &mut self.bursts);
        for burst in self.bursts.drain(..) {
            self.mac.push(&burst, &mut self.blocks);
        }
        self.drain(out);
    }

    /// End of the stream: delivers the last burst, the open traffic segments.
    pub fn finish(&mut self, out: &mut Vec<TrafficEvent>) {
        self.rx.finish(&mut self.bursts);
        for burst in self.bursts.drain(..) {
            self.mac.push(&burst, &mut self.blocks);
        }
        self.drain(out);
        self.mac.finish();
        self.traffic.finish(&mut self.events);
        self.emit(out);
    }

    /// Bursts → MAC low blocks → traffic events, in order.
    fn drain(&mut self, out: &mut Vec<TrafficEvent>) {
        for block in std::mem::take(&mut self.blocks) {
            self.traffic.block(&block, &mut self.events);
            self.emit(out);
        }
    }

    /// Hands the events collected in the scratch buffer to the caller, in order.
    fn emit(&mut self, out: &mut Vec<TrafficEvent>) {
        out.append(&mut self.events);
    }
}
