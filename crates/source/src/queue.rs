//! Queue between the thread that receives bytes from the receiver and the consumer.
//!
//! The receiving side never waits: if the queue is full the block is discarded and counted,
//! so slow processing turns into declared lost samples instead of growing delay.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender, TrySendError, sync_channel};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use heterodyne_core::Cf32;

use crate::{Error, Result};

#[derive(Default)]
struct Shared {
    dropped_samples: AtomicU64,
    /// Reason why the producer stopped.
    failure: Mutex<Option<String>>,
}

/// Receiver thread side.
pub struct ChunkSender {
    tx: SyncSender<Vec<u8>>,
    shared: Arc<Shared>,
}

/// Consumer side: converts the `cu8` bytes into samples.
pub struct ChunkReceiver {
    rx: Receiver<Vec<u8>>,
    shared: Arc<Shared>,
    current: Vec<u8>,
    /// Bytes of `current` already delivered.
    consumed: usize,
    /// Receiver name, for error messages.
    what: &'static str,
}

/// Creates a queue able to hold `seconds` of signal in blocks of `chunk_bytes`.
pub fn chunk_queue(
    what: &'static str,
    sample_rate: f64,
    chunk_bytes: usize,
    seconds: f64,
) -> (ChunkSender, ChunkReceiver) {
    let capacity = ((seconds * sample_rate * 2.0 / chunk_bytes as f64).ceil() as usize).max(4);
    let (tx, rx) = sync_channel(capacity);
    let shared = Arc::new(Shared::default());
    (
        ChunkSender {
            tx,
            shared: shared.clone(),
        },
        ChunkReceiver {
            rx,
            shared,
            current: Vec::new(),
            consumed: 0,
            what,
        },
    )
}

impl ChunkSender {
    /// Queues a block of bytes, I and Q alternating. An odd length is allowed: the last byte
    /// waits for the next block. Returns false
    /// when nobody is left on the other side and it is best to stop.
    pub fn send(&self, chunk: Vec<u8>) -> bool {
        let samples = chunk.len() as u64 / 2;
        match self.tx.try_send(chunk) {
            Ok(()) => true,
            Err(TrySendError::Full(_)) => {
                self.shared
                    .dropped_samples
                    .fetch_add(samples, Ordering::Relaxed);
                true
            }
            Err(TrySendError::Disconnected(_)) => false,
        }
    }

    /// Records the reason for stopping; the reader will receive it as an error.
    pub fn fail(&self, reason: String) {
        if let Ok(mut failure) = self.shared.failure.lock() {
            *failure = Some(reason);
        }
    }
}

impl ChunkReceiver {
    /// Fills the start of `out`, waiting at most `stall` for the next block.
    pub fn read(&mut self, out: &mut [Cf32], stall: Duration) -> Result<usize> {
        if out.is_empty() {
            return Ok(0);
        }
        // Fewer than two bytes left: no whole sample. An odd block leaves its last byte (an I
        // without its Q) behind, and it is joined to the next block so the pairs stay aligned;
        // returning 0 here would read as the end of the stream.
        while self.current.len() - self.consumed < 2 {
            let chunk = match self.rx.recv_timeout(stall) {
                Ok(chunk) => chunk,
                Err(RecvTimeoutError::Timeout) => return Err(Error::Stalled(stall.as_secs_f64())),
                Err(RecvTimeoutError::Disconnected) => {
                    let reason = self
                        .shared
                        .failure
                        .lock()
                        .ok()
                        .and_then(|f| f.clone())
                        .unwrap_or_else(|| "stream closed".into());
                    return Err(Error::Protocol(format!("{}: {reason}", self.what)));
                }
            };
            self.current = if self.consumed < self.current.len() {
                let mut joined = self.current[self.consumed..].to_vec();
                joined.extend_from_slice(&chunk);
                joined
            } else {
                chunk
            };
            self.consumed = 0;
        }
        let pairs = self.current[self.consumed..].as_chunks::<2>().0;
        let n = pairs.len().min(out.len());
        for (o, pair) in out.iter_mut().zip(pairs) {
            // Same conversion as the SigMF `cu8` format: zero at 127.5.
            *o = Cf32::new(
                (pair[0] as f32 - 127.5) / 127.5,
                (pair[1] as f32 - 127.5) / 127.5,
            );
        }
        self.consumed += 2 * n;
        Ok(n)
    }

    /// Discards the samples already queued and the rest of the current block, without
    /// counting them as dropped: after a retune they belong to the previous frequency.
    /// Returns how many samples were discarded.
    pub fn flush(&mut self) -> u64 {
        let mut bytes = self.current.len().saturating_sub(self.consumed);
        self.current.clear();
        self.consumed = 0;
        while let Ok(chunk) = self.rx.try_recv() {
            bytes += chunk.len();
        }
        bytes as u64 / 2
    }

    /// Samples discarded so far because the queue was full.
    pub fn dropped_samples(&self) -> u64 {
        self.shared.dropped_samples.load(Ordering::Relaxed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn converts_counts_drops_and_reports_the_failure() {
        // Minimum capacity: 4 blocks.
        let (tx, mut rx) = chunk_queue("test", 1.0, 4, 0.0);
        for i in 0..6u8 {
            assert!(tx.send(vec![i, 255 - i, 0, 255]));
        }
        assert_eq!(rx.dropped_samples(), 4, "two blocks of two samples");
        tx.fail("plug pulled".into());
        drop(tx);

        let mut out = [Cf32::default(); 3];
        let stall = Duration::from_millis(10);
        assert_eq!(rx.read(&mut out, stall).unwrap(), 2);
        assert_eq!(out[0], Cf32::new(-1.0, 1.0));
        assert_eq!(out[1], Cf32::new(-1.0, 1.0));
        let mut total = 2;
        let error = loop {
            match rx.read(&mut out[..1], stall) {
                Ok(n) => total += n,
                Err(e) => break e,
            }
        };
        assert_eq!(total, 8);
        assert_eq!(error.to_string(), "test: plug pulled");
    }

    #[test]
    fn flush_discards_the_queued_samples_without_counting_them() {
        let (tx, mut rx) = chunk_queue("test", 1.0, 4, 0.0);
        for _ in 0..3 {
            assert!(tx.send(vec![0, 0, 0, 0]));
        }
        let mut out = [Cf32::default(); 1];
        let stall = Duration::from_millis(10);
        assert_eq!(rx.read(&mut out, stall).unwrap(), 1);
        // One sample left of the current block, two whole blocks queued.
        assert_eq!(rx.flush(), 5);
        assert_eq!(rx.dropped_samples(), 0);
        assert!(tx.send(vec![255, 255, 255, 255]));
        assert_eq!(rx.read(&mut out, stall).unwrap(), 1);
        assert_eq!(out[0], Cf32::new(1.0, 1.0));
    }

    #[test]
    fn odd_blocks_keep_i_and_q_paired_and_do_not_end_the_stream() {
        let (tx, mut rx) = chunk_queue("test", 1.0, 4, 0.0);
        assert!(tx.send(vec![0, 255, 255]));
        assert!(tx.send(vec![]));
        assert!(tx.send(vec![0]));
        assert!(tx.send(vec![255, 0, 0]));
        let mut out = [Cf32::default(); 4];
        let stall = Duration::from_millis(10);
        let mut got = Vec::new();
        while got.len() < 3 {
            let n = rx.read(&mut out, stall).unwrap();
            assert!(n > 0, "0 would mean the end of the stream");
            got.extend_from_slice(&out[..n]);
        }
        assert_eq!(
            got,
            [
                Cf32::new(-1.0, 1.0),
                Cf32::new(1.0, -1.0),
                Cf32::new(1.0, -1.0)
            ]
        );
        // One byte left over: it waits, the read stalls instead of ending.
        assert!(matches!(rx.read(&mut out, stall), Err(Error::Stalled(_))));
        assert_eq!(rx.flush(), 0);
    }

    #[test]
    fn silence_is_a_stall() {
        let (_tx, mut rx) = chunk_queue("test", 1.0, 4, 0.0);
        let mut out = [Cf32::default(); 1];
        assert!(matches!(
            rx.read(&mut out, Duration::from_millis(5)),
            Err(Error::Stalled(_))
        ));
    }
}
