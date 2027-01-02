//! The RPC wire and Rattle use complete encapsulated CDR. RustDDS passes the
//! representation separately to adapters and adds the header on transmission.
use super::{RawCdrError, ros_catalog};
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
    ros_catalog::in_band_header(&endpoint.to_bytes())
}

fn sample_identity(id: rustdds::SampleIdentity) -> Option<[u8; 24]> {
    ros_catalog::sample_identity(&id.writer_guid.to_bytes(), id.sequence_number.into())
}

impl RequestId {
    pub fn from_request(sample: rustdds::no_key::DataSample<Vec<u8>>) -> Option<(Self, Vec<u8>)> {
        let identity = sample.sample_info().sample_identity();
        let data = sample.into_value();
        if !in_band_header(identity.writer_guid) {
            return Some((
                Self {
                    identity,
                    header: None,
                },
                data,
            ));
        }
        let header = ros_catalog::request_header(&data)?;
        Some((
            Self {
                identity,
                header: Some(header),
            },
            ros_catalog::strip_header(&data, &header)?,
        ))
    }

    pub fn response(&self, sample: rustdds::no_key::DataSample<Vec<u8>>) -> Option<Vec<u8>> {
        if let Some(header) = self.header {
            return ros_catalog::strip_header(&sample.into_value(), &header);
        }
        let related = sample.sample_info().related_sample_identity()?;
        ros_catalog::matches_reply(&sample_identity(self.identity)?, &sample_identity(related)?)
            .then(|| sample.into_value())
    }

    pub fn encapsulate(&self, data: Vec<u8>) -> Result<Vec<u8>, RawCdrError> {
        let Some(header) = self.header else {
            return Ok(data);
        };
        ros_catalog::encapsulate(&data, &header).ok_or_else(|| {
            if data.starts_with(HEADER) {
                RawCdrError::TooLarge
            } else {
                RawCdrError::UnsupportedEncoding
            }
        })
    }
}

#[cfg(test)]
mod test;
