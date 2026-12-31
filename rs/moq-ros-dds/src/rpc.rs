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
        if encoding != RepresentationIdentifier::CDR_LE || body.len() > MAX_RPC_BYTES - HEADER.len()
        {
            return Err(RawCdrError);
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
            return Err(RawCdrError);
        }
        let body = value.strip_prefix(HEADER).ok_or(RawCdrError)?;
        // rosidl generates a dummy uint8 member for a fieldless message.
        Ok(if body.is_empty() {
            Bytes::from_static(&[0])
        } else {
            Bytes::copy_from_slice(body)
        })
    }
}

/// CycloneDDS (OMG vendor 01:10) uses an in-band request header in its
/// ROS RMW. It cannot be mixed with the RTPS related-sample-identity mapping.
/// This checks the vendor portion of its generated GUID, never a node id.
pub fn supports_identity_mapping(endpoint: rustdds::GUID) -> bool {
    !endpoint.to_bytes().starts_with(&[0x01, 0x10])
}
