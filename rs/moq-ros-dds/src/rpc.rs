//! The RPC wire and Rattle use complete encapsulated CDR. RustDDS passes the
//! representation separately to adapters and adds the header on transmission.
use super::RawCdrError;
use bytes::Bytes;
use rustdds::RepresentationIdentifier;
use rustdds::dds::adapters::no_key::{
    Decode, DefaultDecoder, DeserializerAdapter, SerializerAdapter,
};

pub const MAX_RPC_BYTES: usize = 4 * 1024 * 1024;
const HEADER: &[u8] = &[0, 1, 0, 0];
#[derive(Clone, Copy, Debug, Default)]
pub struct RpcCdr;
pub type Reader = rustdds::no_key::DataReader<Vec<u8>, RpcCdr>;
pub type Writer = rustdds::no_key::DataWriter<Vec<u8>, RpcCdr>;

impl DeserializerAdapter<Vec<u8>> for RpcCdr {
    type Error = RawCdrError;
    type Decoded = Vec<u8>;
    fn supported_encodings() -> &'static [RepresentationIdentifier] {
        &[RepresentationIdentifier::CDR_LE]
    }
    fn transform_decoded(data: Self::Decoded) -> Vec<u8> {
        data
    }
}
impl DefaultDecoder<Vec<u8>> for RpcCdr {
    type Decoder = Self;
    const DECODER: Self = Self;
}
impl<'de> Decode<'de, Vec<u8>> for RpcCdr {
    type Error = RawCdrError;
    fn decode_bytes(
        self,
        body: &'de [u8],
        encoding: RepresentationIdentifier,
    ) -> Result<Vec<u8>, Self::Error> {
        if encoding != RepresentationIdentifier::CDR_LE {
            return Err(RawCdrError::UnsupportedEncoding);
        }
        if body.len() > MAX_RPC_BYTES - HEADER.len() {
            return Err(RawCdrError::TooLarge);
        }
        Ok([HEADER, body].concat())
    }
}
impl SerializerAdapter<Vec<u8>> for RpcCdr {
    type Error = RawCdrError;
    fn output_encoding() -> RepresentationIdentifier {
        RepresentationIdentifier::CDR_LE
    }
    fn to_bytes(value: &Vec<u8>) -> Result<Bytes, Self::Error> {
        if value.len() > MAX_RPC_BYTES {
            return Err(RawCdrError::TooLarge);
        }
        let body = value
            .strip_prefix(HEADER)
            .ok_or(RawCdrError::UnsupportedEncoding)?;
        // rosidl generates a dummy uint8 member for a fieldless message.
        Ok(if body.is_empty() {
            Bytes::from_static(&[0])
        } else {
            Bytes::copy_from_slice(body)
        })
    }
}

/// ROS 2 rmw_cyclonedds_cpp echoes an in-band 64-bit client handle and
/// 64-bit sequence (cdds_request_header_t). Fast DDS uses RTPS metadata.
/// Both leave the CDR alignment of the message body unchanged.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Ord, PartialOrd)]
pub struct RequestId {
    pub identity: rustdds::SampleIdentity,
    pub header: Option<[u8; 16]>,
}

pub fn in_band_header(endpoint: rustdds::GUID) -> bool {
    // Vendor portion of generated Cyclone DDS GUIDs (OMG vendor 01:10).
    endpoint.to_bytes().starts_with(&[0x01, 0x10])
}

impl RequestId {
    pub fn from_request(sample: rustdds::no_key::DataSample<Vec<u8>>) -> Option<(Self, Vec<u8>)> {
        let identity = sample.sample_info().sample_identity();
        let mut data = sample.into_value();
        let header = if in_band_header(identity.writer_guid) {
            let bytes = data.get(4..20)?.try_into().ok()?;
            data.drain(4..20);
            Some(bytes)
        } else {
            None
        };
        Some((Self { identity, header }, data))
    }

    pub fn response(&self, sample: rustdds::no_key::DataSample<Vec<u8>>) -> Option<Vec<u8>> {
        if let Some(header) = self.header {
            let mut data = sample.into_value();
            if data.get(4..20)? != header {
                return None;
            }
            data.drain(4..20);
            Some(data)
        } else if sample.sample_info().related_sample_identity() == Some(self.identity) {
            Some(sample.into_value())
        } else {
            None
        }
    }

    pub fn encapsulate(&self, mut data: Vec<u8>) -> Result<Vec<u8>, RawCdrError> {
        if let Some(header) = self.header {
            if !data.starts_with(HEADER) {
                return Err(RawCdrError::UnsupportedEncoding);
            }
            if data.len() > MAX_RPC_BYTES - header.len() {
                return Err(RawCdrError::TooLarge);
            }
            if data.len() == HEADER.len() {
                data.push(0);
            }
            data.splice(4..4, header);
        }
        Ok(data)
    }
}
