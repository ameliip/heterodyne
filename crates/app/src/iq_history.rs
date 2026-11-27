//! The last few seconds of wideband samples, kept in a ring buffer.

use heterodyne_core::Cf32;

/// Most recent `cap` wideband samples. Adding a block costs only the copy of the block:
/// the oldest samples are overwritten in place, never shifted. Memory grows with the
/// samples received, up to `cap`.
pub struct IqHistory {
    buf: Vec<Cf32>,
    cap: usize,
    /// Position of the oldest sample once the buffer is full, which is also where the next
    /// sample is written.
    head: usize,
}

impl IqHistory {
    pub fn new(cap: usize) -> Self {
        IqHistory {
            buf: Vec::new(),
            cap,
            head: 0,
        }
    }

    /// Appends a block, dropping the oldest samples past the capacity.
    pub fn push(&mut self, mut block: &[Cf32]) {
        if self.cap == 0 {
            return;
        }
        if block.len() >= self.cap {
            self.buf.clear();
            self.buf.extend_from_slice(&block[block.len() - self.cap..]);
            self.head = 0;
            return;
        }
        if self.buf.len() < self.cap {
            let n = (self.cap - self.buf.len()).min(block.len());
            self.buf.extend_from_slice(&block[..n]);
            block = &block[n..];
        }
        while !block.is_empty() {
            let n = (self.cap - self.head).min(block.len());
            self.buf[self.head..self.head + n].copy_from_slice(&block[..n]);
            self.head = (self.head + n) % self.cap;
            block = &block[n..];
        }
    }

    /// The samples held, from the oldest to the newest, in two parts.
    pub fn as_slices(&self) -> (&[Cf32], &[Cf32]) {
        if self.buf.len() < self.cap {
            (&self.buf, &[])
        } else {
            let (newer, older) = self.buf.split_at(self.head);
            (older, newer)
        }
    }

    pub fn len(&self) -> usize {
        self.buf.len()
    }

    pub fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }

    /// Forgets the samples held and gives their memory back.
    pub fn clear(&mut self) {
        if self.buf.capacity() > 0 {
            *self = IqHistory::new(self.cap);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn samples(range: std::ops::Range<u32>) -> Vec<Cf32> {
        range.map(|n| Cf32::new(n as f32, 0.0)).collect()
    }

    fn held(history: &IqHistory) -> Vec<f32> {
        let (a, b) = history.as_slices();
        a.iter().chain(b).map(|x| x.re).collect()
    }

    #[test]
    fn keeps_the_newest_samples_in_order_across_any_split() {
        let input = samples(0..1000);
        for block in [1, 3, 7, 10, 64, 99, 100, 101, 1000] {
            let mut history = IqHistory::new(100);
            let mut reference: Vec<f32> = Vec::new();
            for chunk in input.chunks(block) {
                history.push(chunk);
                reference.extend(chunk.iter().map(|x| x.re));
                let keep = reference.len().saturating_sub(100);
                reference.drain(..keep);
                assert_eq!(held(&history), reference, "blocks of {block}");
            }
            assert_eq!(history.len(), 100);
        }
    }

    #[test]
    fn partial_fill_zero_capacity_and_clear() {
        let mut history = IqHistory::new(10);
        assert!(history.is_empty());
        history.push(&samples(0..4));
        assert_eq!(held(&history), [0.0, 1.0, 2.0, 3.0]);
        history.clear();
        assert!(history.is_empty());
        history.push(&samples(5..7));
        assert_eq!(held(&history), [5.0, 6.0]);

        let mut none = IqHistory::new(0);
        none.push(&samples(0..4));
        assert!(none.is_empty());
    }
}
