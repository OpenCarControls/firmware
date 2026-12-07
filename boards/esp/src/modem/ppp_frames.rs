//! Keeps damaged PPP frames away from the PPP layer.
//!
//! `ppproto` 0.2.1 doesn't clear its buffer after a frame with a bad checksum: it appends
//! the next frames to it and rejects them all until its 2 KB buffer overflows. On a quiet
//! link one damaged frame then loses everything for a minute or more. [`PppFrames`] sits
//! between the serial port and PPP and only passes on frames whose checksum is right, so a
//! damaged one costs one packet, which TCP resends.

#[cfg(not(test))]
use alloc::vec::Vec;

use embedded_io_async::{BufRead, ErrorType, Read, Write};

const FLAG: u8 = 0x7e;
const ESCAPE: u8 = 0x7d;

/// The checksum over a whole good frame, its own checksum included (RFC 1662).
const GOOD_FCS: u16 = 0xf0b8;

/// Longest frame on the wire: 1500 bytes of IP, the PPP header and checksum, with every
/// byte escaped.
const MAX_FRAME: usize = 2 * 1508;

fn fcs(mut crc: u16, byte: u8) -> u16 {
    crc ^= byte as u16;
    for _ in 0..8 {
        crc = if crc & 1 != 0 {
            (crc >> 1) ^ 0x8408
        } else {
            crc >> 1
        };
    }
    crc
}

/// Reads PPP frames from `inner` and hands out the good ones, flags included. Writes go
/// straight through. All state is kept here, so a cancelled read loses nothing.
pub struct PppFrames<T> {
    inner: T,
    /// The opening flag and what has arrived of the current frame, as on the wire.
    frame: Vec<u8>,
    /// How much of a complete `frame` was read, `None` while it is incomplete.
    read: Option<usize>,
    crc: u16,
    escaped: bool,
    dropped: u32,
}

impl<T> PppFrames<T> {
    pub fn new(inner: T) -> Self {
        let mut frames = Self {
            inner,
            frame: Vec::new(),
            read: None,
            crc: 0,
            escaped: false,
            dropped: 0,
        };
        frames.start();
        frames
    }

    fn start(&mut self) {
        self.frame.clear();
        self.frame.push(FLAG);
        self.read = None;
        self.crc = 0xffff;
        self.escaped = false;
    }

    /// Takes one byte; `true` once it completed a good frame.
    fn push(&mut self, byte: u8) -> bool {
        if byte != FLAG {
            // One byte more than fits marks a frame that is too long.
            if self.frame.len() <= MAX_FRAME {
                self.frame.push(byte);
            }
            if byte == ESCAPE {
                self.escaped = true;
            } else {
                let byte = if core::mem::take(&mut self.escaped) {
                    byte ^ 0x20
                } else {
                    byte
                };
                self.crc = fcs(self.crc, byte);
            }
            return false;
        }
        if self.frame.len() == 1 {
            // Two flags in a row.
            return false;
        }
        if self.crc == GOOD_FCS && !self.escaped && self.frame.len() <= MAX_FRAME {
            self.frame.push(FLAG);
            self.read = Some(0);
            return true;
        }
        self.dropped = self.dropped.saturating_add(1);
        #[cfg(feature = "hardware")]
        log::warn!(
            "LTE: dropped a damaged PPP frame of {} B ({} so far)",
            self.frame.len() - 1,
            self.dropped
        );
        self.start();
        false
    }
}

impl<T: ErrorType> ErrorType for PppFrames<T> {
    type Error = T::Error;
}

impl<T: BufRead> BufRead for PppFrames<T> {
    async fn fill_buf(&mut self) -> Result<&[u8], Self::Error> {
        if self.read.is_some_and(|read| read >= self.frame.len()) {
            self.start();
        }
        while self.read.is_none() {
            // Byte by byte out of the inner buffer, so nothing is held across the wait.
            let byte = match self.inner.fill_buf().await?.first() {
                Some(byte) => *byte,
                None => return Ok(&[]),
            };
            self.inner.consume(1);
            self.push(byte);
        }
        Ok(&self.frame[self.read.unwrap_or(0)..])
    }

    fn consume(&mut self, amt: usize) {
        if let Some(read) = &mut self.read {
            *read = (*read + amt).min(self.frame.len());
        }
    }
}

impl<T: BufRead> Read for PppFrames<T> {
    async fn read(&mut self, out: &mut [u8]) -> Result<usize, Self::Error> {
        let data = self.fill_buf().await?;
        let n = data.len().min(out.len());
        out[..n].copy_from_slice(&data[..n]);
        self.consume(n);
        Ok(n)
    }
}

impl<T: Write> Write for PppFrames<T> {
    async fn write(&mut self, data: &[u8]) -> Result<usize, Self::Error> {
        self.inner.write(data).await
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        self.inner.flush().await
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embassy_futures::block_on;

    /// An LCP-like frame with `payload`, as on the wire.
    fn frame(payload: &[u8]) -> Vec<u8> {
        let mut raw = vec![0xff, 0x03, 0x00, 0x21];
        raw.extend_from_slice(payload);
        let crc = !raw.iter().fold(0xffff, |crc, b| fcs(crc, *b));
        raw.extend_from_slice(&crc.to_le_bytes());
        let mut wire = vec![FLAG];
        for byte in raw {
            if byte < 0x20 || byte == FLAG || byte == ESCAPE {
                wire.extend_from_slice(&[ESCAPE, byte ^ 0x20]);
            } else {
                wire.push(byte);
            }
        }
        wire.push(FLAG);
        wire
    }

    fn read_all(wire: &[u8]) -> Vec<u8> {
        let mut frames = PppFrames::new(wire);
        let mut out = Vec::new();
        block_on(async {
            loop {
                let data = frames.fill_buf().await.unwrap();
                if data.is_empty() {
                    return;
                }
                // In small pieces, like a reader with a small buffer.
                let n = data.len().min(7);
                out.extend_from_slice(&data[..n]);
                frames.consume(n);
            }
        });
        out
    }

    #[test]
    fn the_checksum_is_the_one_of_rfc_1662() {
        // CRC-16/X-25 check value.
        assert_eq!(!b"123456789".iter().fold(0xffff, |c, b| fcs(c, *b)), 0x906e);
    }

    #[test]
    fn good_frames_pass_unchanged() {
        let wire = [frame(b"hello"), frame(&[0x7e, 0x7d, 0x11, 0x13, 0x00])].concat();
        assert_eq!(read_all(&wire), wire);
    }

    #[test]
    fn frames_sharing_a_flag_pass() {
        let (a, b) = (frame(b"one"), frame(b"two"));
        let wire = [&a[..], &b[1..]].concat();
        assert_eq!(read_all(&wire), [a, b].concat());
    }

    #[test]
    fn a_damaged_frame_costs_only_itself() {
        let mut bad = frame(b"damaged");
        bad[8] ^= 1;
        let mut cut = frame(b"cut short");
        cut.drain(6..9);
        let (a, b, c) = (frame(b"before"), frame(b"between"), frame(b"after"));
        let wire = [&a[..], &bad, &b, &cut, &c].concat();
        assert_eq!(read_all(&wire), [a, b, c].concat());
    }

    #[test]
    fn text_and_endless_input_are_dropped() {
        let good = frame(b"still fine");
        let wire = [
            b"\r\nNO CARRIER\r\n".as_slice(),
            &good,
            &[0x55; 3 * MAX_FRAME],
            &good,
        ]
        .concat();
        assert_eq!(read_all(&wire), [&good[..], &good].concat());
    }
}
