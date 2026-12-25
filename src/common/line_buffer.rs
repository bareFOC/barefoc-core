//! # line_buffer — zero-heap CRLF/LF line accumulator
//!
//! Shared command line framing helper used by RTT, UART, and host test harnesses.

/// Fixed-capacity, zero-heap line accumulator for `\r`/`\n`-terminated commands.
pub struct LineBuffer<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> LineBuffer<N> {
    /// Create a new empty line buffer.
    #[inline]
    pub const fn new() -> Self {
        Self {
            buf: [0u8; N],
            len: 0,
        }
    }

    /// Clear any accumulated bytes.
    #[inline]
    pub fn clear(&mut self) {
        self.len = 0;
    }

    /// Returns `true` if no bytes are buffered.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Feed one incoming byte, invoking `on_line` with the trimmed UTF-8 line
    /// when a non-empty `\r`/`\n`-terminated line completes.
    ///
    /// On overflow the partial line is discarded.
    pub fn feed_byte(&mut self, byte: u8, mut on_line: impl FnMut(&str)) {
        if byte == b'\r' || byte == b'\n' {
            if self.len > 0 {
                if let Ok(cmd_str) = core::str::from_utf8(&self.buf[..self.len]) {
                    on_line(cmd_str.trim());
                }
                self.len = 0;
            }
        } else if self.len < N {
            self.buf[self.len] = byte;
            self.len += 1;
        } else {
            self.len = 0;
        }
    }
}

impl<const N: usize> Default for LineBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_line_buffer_completes_on_lf_and_crlf() {
        let mut line: LineBuffer<16> = LineBuffer::new();
        let mut count = 0usize;
        for &b in b"  M1  \r\n" {
            line.feed_byte(b, |s| {
                assert_eq!(s, "M1");
                count += 1;
            });
        }
        assert_eq!(count, 1);
        assert!(line.is_empty());
    }

    #[test]
    fn test_line_buffer_clears_on_overflow() {
        let mut line: LineBuffer<4> = LineBuffer::new();
        let mut seen = false;
        for &b in b"12345\n" {
            line.feed_byte(b, |_| seen = true);
        }
        assert!(!seen);
        assert!(line.is_empty());
    }

    #[test]
    fn test_line_buffer_ignores_empty_lines() {
        let mut line: LineBuffer<8> = LineBuffer::new();
        let mut count = 0usize;
        for &b in b"\r\n\n\r" {
            line.feed_byte(b, |_| count += 1);
        }
        assert_eq!(count, 0);
    }
}
