//! Bounded raw RTPS data envelopes.
//!
//! The bridge never decodes a message without a schema.  It carries the CDR
//! payload unchanged and verifies the ROS RIHS01 hash at each edge.

use crate::dds::{DdsSample, valid_type_hash};
use std::fmt;

const MAX_PACKET_BYTES: usize = 64 * 1024 * 1024;
const MAGIC: [u8; 4] = *b"RTPS";

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CdrEncoding {
    Xcdr1Little,
    Xcdr1Big,
    Xcdr2Little,
    Xcdr2Big,
    Unknown(u16),
}

impl CdrEncoding {
    fn from_encapsulation(value: u16) -> Self {
        match value {
            0x0000 => Self::Xcdr1Big,
            0x0001 => Self::Xcdr1Little,
            0x0006 => Self::Xcdr2Big,
            0x0007 => Self::Xcdr2Little,
            other => Self::Unknown(other),
        }
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CdrPayload {
    pub encoding: CdrEncoding,
    pub bytes: Vec<u8>,
}

impl CdrPayload {
    pub fn parse(bytes: &[u8]) -> Result<Self, WireError> {
        if bytes.len() < 4 {
            return Err(WireError::Truncated);
        }
        let encapsulation = u16::from_be_bytes([bytes[0], bytes[1]]);
        Ok(Self {
            encoding: CdrEncoding::from_encapsulation(encapsulation),
            bytes: bytes.to_owned(),
        })
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RtpsData {
    pub topic: String,
    pub type_hash: String,
    pub writer_gid: u64,
    pub sequence: u64,
    pub payload: CdrPayload,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum WireError {
    Truncated,
    TooLarge,
    InvalidMagic,
    InvalidUtf8,
    InvalidTypeHash,
}

impl fmt::Display for WireError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Truncated => "truncated RTPS packet",
            Self::TooLarge => "RTPS packet exceeds the configured bound",
            Self::InvalidMagic => "invalid RTPS magic",
            Self::InvalidUtf8 => "invalid UTF-8 topic",
            Self::InvalidTypeHash => "invalid RIHS01 hash",
        })
    }
}
impl std::error::Error for WireError {}

impl RtpsData {
    pub fn from_sample(sample: DdsSample) -> Result<Self, WireError> {
        if !valid_type_hash(&sample.type_hash) {
            return Err(WireError::InvalidTypeHash);
        }
        Ok(Self {
            topic: sample.topic,
            type_hash: sample.type_hash,
            writer_gid: sample.writer_gid,
            sequence: sample.sequence,
            payload: CdrPayload::parse(&sample.payload)?,
        })
    }

    /// Encodes an internal, deterministic envelope used by mock relays.  A
    /// production RTPS reader supplies the same fields from the DATA submessage.
    pub fn encode(&self) -> Result<Vec<u8>, WireError> {
        let topic = self.topic.as_bytes();
        let hash = self.type_hash.as_bytes();
        if topic.len() > u16::MAX as usize
            || !valid_type_hash(&self.type_hash)
            || self.payload.bytes.len() > MAX_PACKET_BYTES
        {
            return Err(WireError::TooLarge);
        }
        let total = 4usize
            .saturating_add(2)
            .saturating_add(topic.len())
            .saturating_add(8 + 8 + 2 + hash.len() + 4 + self.payload.bytes.len());
        if total > MAX_PACKET_BYTES {
            return Err(WireError::TooLarge);
        }
        let mut output = Vec::with_capacity(total);
        output.extend_from_slice(&MAGIC);
        output.extend_from_slice(&(topic.len() as u16).to_be_bytes());
        output.extend_from_slice(topic);
        output.extend_from_slice(&self.writer_gid.to_be_bytes());
        output.extend_from_slice(&self.sequence.to_be_bytes());
        output.extend_from_slice(&(hash.len() as u16).to_be_bytes());
        output.extend_from_slice(hash);
        output.extend_from_slice(&(self.payload.bytes.len() as u32).to_be_bytes());
        output.extend_from_slice(&self.payload.bytes);
        Ok(output)
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, WireError> {
        if bytes.len() < 4 {
            return Err(WireError::Truncated);
        }
        if bytes[..4] != MAGIC {
            return Err(WireError::InvalidMagic);
        }
        let mut offset = 4usize;
        let topic_len = take_u16(bytes, &mut offset)? as usize;
        let topic = String::from_utf8(take(bytes, &mut offset, topic_len)?.to_owned())
            .map_err(|_| WireError::InvalidUtf8)?;
        let writer_gid = u64::from_be_bytes(take_array(bytes, &mut offset)?);
        let sequence = u64::from_be_bytes(take_array(bytes, &mut offset)?);
        let hash_len = take_u16(bytes, &mut offset)? as usize;
        if hash_len != 64 && hash_len != 71 {
            return Err(WireError::InvalidTypeHash);
        }
        let type_hash = String::from_utf8(take(bytes, &mut offset, hash_len)?.to_owned())
            .map_err(|_| WireError::InvalidTypeHash)?;
        if !valid_type_hash(&type_hash) {
            return Err(WireError::InvalidTypeHash);
        }
        let payload_len = take_u32(bytes, &mut offset)? as usize;
        if payload_len > MAX_PACKET_BYTES || offset.saturating_add(payload_len) > bytes.len() {
            return Err(WireError::Truncated);
        }
        let payload = CdrPayload::parse(take(bytes, &mut offset, payload_len)?)?;
        Ok(Self {
            topic,
            type_hash,
            writer_gid,
            sequence,
            payload,
        })
    }
}

fn take<'a>(bytes: &'a [u8], offset: &mut usize, length: usize) -> Result<&'a [u8], WireError> {
    let end = offset.checked_add(length).ok_or(WireError::TooLarge)?;
    if end > bytes.len() {
        return Err(WireError::Truncated);
    }
    let result = &bytes[*offset..end];
    *offset = end;
    Ok(result)
}
fn take_array<const N: usize>(bytes: &[u8], offset: &mut usize) -> Result<[u8; N], WireError> {
    take(bytes, offset, N)?
        .try_into()
        .map_err(|_| WireError::Truncated)
}
fn take_u16(bytes: &[u8], offset: &mut usize) -> Result<u16, WireError> {
    Ok(u16::from_be_bytes(take_array(bytes, offset)?))
}
fn take_u32(bytes: &[u8], offset: &mut usize) -> Result<u32, WireError> {
    Ok(u32::from_be_bytes(take_array(bytes, offset)?))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_cdr_round_trips_without_decode() {
        let packet = RtpsData {
            topic: "/cmd_vel".into(),
            type_hash: "a".repeat(64),
            writer_gid: 7,
            sequence: 2,
            payload: CdrPayload {
                encoding: CdrEncoding::Xcdr1Little,
                bytes: vec![0, 1, 0, 0, 9],
            },
        };
        let mut encoded = packet.encode().unwrap();
        assert_eq!(RtpsData::decode(&encoded).unwrap(), packet);
        let hash = encoded
            .windows(64)
            .position(|w| w == packet.type_hash.as_bytes())
            .unwrap();
        encoded[hash] = b'A';
        assert_eq!(RtpsData::decode(&encoded), Err(WireError::InvalidTypeHash));
    }
}
