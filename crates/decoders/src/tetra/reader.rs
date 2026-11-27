//! Bits (one per byte, from the most significant), never reading past the end: a field that
//! is not there gives `None`.

#[derive(Debug, Clone)]
pub(crate) struct Reader<'a> {
    bits: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    pub fn new(bits: &'a [u8]) -> Self {
        Reader { bits, pos: 0 }
    }

    pub fn pos(&self) -> usize {
        self.pos
    }

    pub fn remaining(&self) -> usize {
        self.bits.len().saturating_sub(self.pos)
    }

    /// Field of `n` bits (up to 32).
    pub fn take(&mut self, n: usize) -> Option<u32> {
        debug_assert!(n <= 32);
        let end = self.pos.checked_add(n)?;
        let v = self
            .bits
            .get(self.pos..end)?
            .iter()
            .fold(0u32, |a, &b| a << 1 | u32::from(b & 1));
        self.pos = end;
        Some(v)
    }

    pub fn flag(&mut self) -> Option<bool> {
        self.take(1).map(|v| v == 1)
    }

    /// Optional field: a presence bit and, if it is 1, the field of `n` bits.
    pub fn optional(&mut self, n: usize) -> Option<Option<u32>> {
        if self.flag()? {
            self.take(n).map(Some)
        } else {
            Some(None)
        }
    }

    pub fn skip(&mut self, n: usize) -> Option<()> {
        (self.remaining() >= n).then(|| self.pos += n)
    }

    /// The bits that remain.
    pub fn rest(&self) -> &'a [u8] {
        &self.bits[self.pos.min(self.bits.len())..]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_fields_and_stops_at_the_end() {
        let b = [1, 0, 1, 1, 0, 0, 1];
        let mut r = Reader::new(&b);
        assert_eq!(r.take(3), Some(0b101));
        assert_eq!(r.optional(2), Some(Some(0b00)));
        assert_eq!(r.remaining(), 1);
        assert_eq!(r.take(2), None);
        assert_eq!(r.pos(), 6);
        assert_eq!(r.rest(), &[1]);
        assert_eq!(r.flag(), Some(true));
        assert_eq!(r.optional(4), None);
        assert_eq!(r.skip(1), None);
    }
}
