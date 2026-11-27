//! Queue between the engine, which produces audio in blocks, and the audio device, which
//! consumes it at its own rate. Logic only, no dependency on the audio system.

use std::collections::VecDeque;

/// One audio frame: left and right channel.
pub type Frame = [f32; 2];

/// Stereo queue with pre-buffering: after an underrun it waits for some margin before
/// playing again, to avoid stuttering.
pub struct AudioQueue {
    samples: VecDeque<Frame>,
    capacity: usize,
    prebuffer: usize,
    primed: bool,
    /// Times the audio device asked for audio with an empty queue.
    pub underruns: u64,
    /// Frames discarded because the queue was full.
    pub dropped: u64,
}

impl AudioQueue {
    /// `sample_rate` of the audio device. 120 ms margin, 500 ms capacity.
    pub fn new(sample_rate: u32) -> Self {
        let rate = sample_rate as usize;
        AudioQueue {
            samples: VecDeque::new(),
            capacity: rate / 2,
            prebuffer: rate * 12 / 100,
            primed: false,
            underruns: 0,
            dropped: 0,
        }
    }

    /// Frames waiting to be played.
    pub fn len(&self) -> usize {
        self.samples.len()
    }

    /// True while the queue is playing; false while it waits to reach the margin.
    pub fn is_primed(&self) -> bool {
        self.primed
    }

    /// Queues new audio, channel by channel (same length). If the queue overflows, the
    /// oldest frames are discarded: a skip is better than a growing delay.
    pub fn push(&mut self, left: &[f32], right: &[f32]) {
        self.samples
            .extend(left.iter().zip(right).map(|(l, r)| [*l, *r]));
        if self.samples.len() > self.capacity {
            let excess = self.samples.len() - self.capacity;
            self.samples.drain(..excess);
            self.dropped += excess as u64;
        }
    }

    /// Next frame to play; silence until the queue has reached the margin.
    pub fn pop(&mut self) -> Frame {
        if !self.primed {
            if self.samples.len() < self.prebuffer {
                return [0.0; 2];
            }
            self.primed = true;
        }
        match self.samples.pop_front() {
            Some(sample) => sample,
            None => {
                self.primed = false;
                self.underruns += 1;
                [0.0; 2]
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Queues `count` frames with `left` on the left and its opposite on the right.
    fn push(q: &mut AudioQueue, left: f32, count: usize) {
        q.push(&vec![left; count], &vec![-left; count]);
    }

    #[test]
    fn waits_for_the_prebuffer_then_plays_in_order() {
        let mut q = AudioQueue::new(1000); // margin 120, capacity 500
        push(&mut q, 1.0, 100);
        assert_eq!(q.pop(), [0.0, 0.0], "below the margin it stays silent");
        assert_eq!(q.len(), 100);
        push(&mut q, 2.0, 20);
        assert_eq!(q.pop(), [1.0, -1.0], "the two channels stay distinct");
        for _ in 0..99 {
            q.pop();
        }
        assert_eq!(q.pop(), [2.0, -2.0]);
    }

    #[test]
    fn underrun_goes_silent_and_needs_the_prebuffer_again() {
        let mut q = AudioQueue::new(1000);
        push(&mut q, 1.0, 120);
        for _ in 0..120 {
            assert_eq!(q.pop(), [1.0, -1.0]);
        }
        assert!(q.is_primed());
        assert_eq!(q.pop(), [0.0, 0.0]);
        assert_eq!(q.underruns, 1);
        assert!(!q.is_primed());
        push(&mut q, 3.0, 50);
        assert_eq!(q.pop(), [0.0, 0.0], "the margin is needed again");
        assert_eq!(
            q.underruns, 1,
            "waiting for the margin is not a new underrun"
        );
        push(&mut q, 3.0, 70);
        assert_eq!(q.pop(), [3.0, -3.0]);
    }

    #[test]
    fn overflow_drops_the_oldest_samples() {
        let mut q = AudioQueue::new(1000);
        push(&mut q, 1.0, 400);
        push(&mut q, 2.0, 300);
        assert_eq!(q.len(), 500);
        assert_eq!(q.dropped, 200);
        assert_eq!(q.pop(), [1.0, -1.0]);
        for _ in 0..199 {
            q.pop();
        }
        assert_eq!(q.pop(), [2.0, -2.0]);
    }
}
