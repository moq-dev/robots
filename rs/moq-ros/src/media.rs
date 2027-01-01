//! Media boundaries for the ROS bridge.
//!
//! ROS image and audio messages arrive as untrusted byte buffers.  This module
//! keeps their validation and conversion in one place, before a buffer reaches
//! a hardware encoder.  Encoded video is deliberately represented as access
//! units so H.264/H.265/AV1 can pass through without a decode/re-encode cycle.

use bytes::Bytes;
use jpeg_decoder::Decoder as JpegDecoder;
use moq_audio::Layout as AudioLayout;
use moq_video::capture;
use moq_video::{Color, Frame as VideoFrame, FrameRate, I420, Size, Surface};
use serde::{Deserialize, Serialize};
use std::fmt;
use std::io::Cursor;
use std::path::Path;
use std::str::FromStr;

pub(crate) const MAX_MEDIA_BYTES: usize = 64 * 1024 * 1024;
const MAX_NAME_BYTES: usize = 256;

/// A camera selector from `--camera name:device`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CameraSpec {
    pub name: String,
    pub device: String,
}

impl FromStr for CameraSpec {
    type Err = MediaError;

    fn from_str(value: &str) -> Result<Self, Self::Err> {
        let (name, device) = value
            .split_once(':')
            .ok_or_else(|| MediaError::InvalidCamera("expected <name>:<device>".into()))?;
        validate_name(name, "camera name")?;
        if device.is_empty() || device.len() > MAX_NAME_BYTES || device.bytes().any(|b| b < 0x20) {
            return Err(MediaError::InvalidCamera(
                "camera device is empty or invalid".into(),
            ));
        }
        if device
            .split('/')
            .any(|segment| segment == "." || segment == "..")
        {
            return Err(MediaError::InvalidCamera(
                "camera device contains navigation".into(),
            ));
        }
        Ok(Self {
            name: name.to_owned(),
            device: device.to_owned(),
        })
    }
}

impl CameraSpec {
    /// Build the published capture configuration. `publish_capture` owns the
    /// hardware lifetime and closes it while the track has no readers.
    pub fn capture_config(&self) -> capture::Config {
        let mut config = capture::Config::default();
        config.source = capture::Source::Camera(Some(self.device.clone()));
        config
    }

    pub fn device_path(&self) -> &Path {
        Path::new(&self.device)
    }
}

/// The encoded media formats accepted by the ROS bridge.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum VideoCodec {
    H264,
    H265,
    Av1,
}

impl VideoCodec {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::H264 => "h264",
            Self::H265 => "h265",
            Self::Av1 => "av1",
        }
    }
}

impl FromStr for VideoCodec {
    type Err = MediaError;

    fn from_str(value: &str) -> Result<Self, Self::Err> {
        // ffmpeg_image_transport sends `codec;pixel formats...`, and its older
        // releases name the libav encoder instead of the codec.
        let name = value.split(';').next().unwrap_or_default().trim();
        match name.to_ascii_lowercase().as_str() {
            "h264" | "avc" | "avc1" | "libx264" | "libx264rgb" | "libopenh264" => Ok(Self::H264),
            "h265" | "hevc" | "hev1" | "hvc1" | "libx265" => Ok(Self::H265),
            "av1" | "av01" | "libaom-av1" | "libsvtav1" | "librav1e" => Ok(Self::Av1),
            name if name.starts_with("h264_") => Ok(Self::H264),
            name if name.starts_with("hevc_") => Ok(Self::H265),
            name if name.starts_with("av1_") => Ok(Self::Av1),
            _ => Err(MediaError::Unsupported(format!(
                "unsupported video codec {value:?}"
            ))),
        }
    }
}

/// A compressed ROS video sample. `payload` remains byte-identical when it is
/// forwarded to a passthrough track.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct EncodedVideoFrame {
    pub timestamp_micros: u64,
    pub codec: VideoCodec,
    pub payload: Bytes,
    pub keyframe: bool,
}

/// A byte-preserving codec importer for ROS encoded video. The importer reads
/// codec metadata and packet boundaries, while leaving the encoded access unit
/// untouched and avoiding a local encoder probe.
pub enum EncodedVideoPublisher {
    H264 {
        split: moq_mux::codec::h264::Split,
        import: moq_mux::codec::h264::Import,
        length_prefixed: bool,
    },
    H265 {
        split: moq_mux::codec::h265::Split,
        import: moq_mux::codec::h265::Import,
        length_prefixed: bool,
    },
    Av1 {
        split: moq_mux::codec::av1::Split,
        import: moq_mux::codec::av1::Import,
    },
}

impl fmt::Debug for EncodedVideoPublisher {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let codec = match self {
            Self::H264 { .. } => "h264",
            Self::H265 { .. } => "h265",
            Self::Av1 { .. } => "av1",
        };
        formatter
            .debug_struct("EncodedVideoPublisher")
            .field("codec", &codec)
            .finish()
    }
}

impl EncodedVideoPublisher {
    pub(crate) fn new(
        catalog: &moq_mux::catalog::Producer<crate::RosCatalogExt>,
        track: moq_net::track::Producer,
        codec: VideoCodec,
        codec_data: Option<&[u8]>,
    ) -> Result<Self, MediaError> {
        let hint = moq_mux::catalog::VideoHint::default();
        match codec {
            VideoCodec::H264 => {
                let mut import = moq_mux::codec::h264::Import::new(track, catalog.reserve(), hint)
                    .map_err(|error| MediaError::Encode(error.to_string()))?;
                if let Some(codec_data) = codec_data {
                    import
                        .initialize(codec_data)
                        .map_err(|error| MediaError::Encode(error.to_string()))?;
                }
                Ok(Self::H264 {
                    split: moq_mux::codec::h264::Split::new(),
                    import,
                    length_prefixed: codec_data.is_some(),
                })
            }
            VideoCodec::H265 => {
                let mut import = moq_mux::codec::h265::Import::new(track, catalog.reserve(), hint)
                    .map_err(|error| MediaError::Encode(error.to_string()))?;
                if let Some(codec_data) = codec_data {
                    import
                        .initialize(codec_data)
                        .map_err(|error| MediaError::Encode(error.to_string()))?;
                }
                Ok(Self::H265 {
                    split: moq_mux::codec::h265::Split::new(),
                    import,
                    length_prefixed: codec_data.is_some(),
                })
            }
            VideoCodec::Av1 => {
                let import = moq_mux::codec::av1::Import::new(track, catalog.reserve(), hint)
                    .map_err(|error| MediaError::Encode(error.to_string()))?;
                Ok(Self::Av1 {
                    split: moq_mux::codec::av1::Split::new(),
                    import,
                })
            }
        }
    }

    pub fn publish(
        &mut self,
        timestamp_micros: u64,
        payload: &[u8],
        keyframe: bool,
    ) -> Result<(), MediaError> {
        let timestamp = moq_net::Timestamp::from_micros(timestamp_micros)
            .map_err(|error| MediaError::InvalidTimestamp(error.to_string()))?;
        let payload = Bytes::copy_from_slice(payload);
        // The splitter buffers input before parsing it. Reset it on failure so
        // a rejected sample is dropped instead of prefixing every later one.
        macro_rules! split {
            ($split:expr, $import:expr, $payload:expr) => {{
                let frames = $split.decode($payload, timestamp).and_then(|mut frames| {
                    frames.extend($split.flush(timestamp)?);
                    Ok(frames)
                });
                if frames.is_err() {
                    $split.reset();
                }
                frames.and_then(|frames| $import.decode(frames))
            }};
        }
        let frame = || moq_mux::container::Frame::new(timestamp, payload.clone());
        match self {
            Self::H264 {
                import,
                length_prefixed: true,
                ..
            } => import.decode([frame().with_keyframe(keyframe)]),
            Self::H265 {
                import,
                length_prefixed: true,
                ..
            } => import.decode([frame().with_keyframe(keyframe)]),
            Self::H264 { split, import, .. } => split!(split, import, &annex_b(&payload)),
            Self::H265 { split, import, .. } => split!(split, import, &annex_b(&payload)),
            Self::Av1 { split, import } => split!(split, import, &payload),
        }
        .map_err(|error| MediaError::Encode(error.to_string()))
    }

    /// Mark a break after the last viewer left, so the next one starts on a
    /// keyframe instead of joining the stale open group.
    pub fn discontinuity(&mut self) -> Result<(), MediaError> {
        match self {
            Self::H264 { split, import, .. } => {
                split.reset();
                import.discontinuity()
            }
            Self::H265 { split, import, .. } => {
                split.reset();
                import.discontinuity()
            }
            Self::Av1 { split, import } => {
                split.reset();
                import.discontinuity()
            }
        }
        .map_err(|error| MediaError::Encode(error.to_string()))
    }
}

/// Annex-B framing of an access unit. Without out-of-band `codec_data`, which
/// the ROS messages do not carry, length-prefixed units have to be reframed.
fn annex_b(payload: &Bytes) -> Bytes {
    let Ok(units) = length_prefixed_units(payload) else {
        return payload.clone();
    };
    let mut output = Vec::with_capacity(payload.len());
    for unit in units {
        output.extend_from_slice(&[0, 0, 0, 1]);
        output.extend_from_slice(&unit);
    }
    output.into()
}

/// Decode one ROS CDR payload through the proven schema codec. Media adapters
/// consume only the small set of fields they need and leave all other topics
/// on their original raw-CDR path. Byte fields stay in `payload`, and the value
/// has their spans for [`value_bytes`].
pub fn decode_message(
    schema: &moq_ros_rattle::CompiledSchema,
    payload: &[u8],
) -> Result<serde_json::Value, MediaError> {
    let text = schema
        .decode_metadata(payload)
        .map_err(|error| MediaError::Decode(error.to_string()))?;
    serde_json::from_str(&text).map_err(|error| MediaError::Decode(error.to_string()))
}

/// Lend the bytes of a field that [`decode_message`] left in `payload`, without
/// copying them.
pub fn value_bytes(value: &serde_json::Value, payload: &Bytes) -> Result<Bytes, MediaError> {
    const NOT_BYTES: MediaError = MediaError::InvalidPayload("media data is not bytes");
    let member = |name| {
        object_u64(value, name)
            .and_then(|value| usize::try_from(value).ok())
            .ok_or(NOT_BYTES)
    };
    if value.as_object().is_none_or(|object| object.len() != 2) {
        return Err(NOT_BYTES);
    }
    let (offset, length) = (member("offset")?, member("length")?);
    let end = offset
        .checked_add(length)
        .filter(|end| *end <= payload.len())
        .ok_or(MediaError::InvalidPayload("media data is out of bounds"))?;
    Ok(payload.slice(offset..end))
}

/// The transform frame of a media message, if it is usable in the catalog.
pub fn frame_id(value: &serde_json::Value) -> Option<&str> {
    value
        .get("frame_id")
        .or_else(|| value.get("header")?.get("frame_id"))?
        .as_str()
        .filter(|id| !id.is_empty() && id.len() <= MAX_NAME_BYTES)
}

fn object_u64(value: &serde_json::Value, name: &str) -> Option<u64> {
    value.get(name).and_then(serde_json::Value::as_u64)
}

fn header_timestamp(value: &serde_json::Value) -> Option<u64> {
    if let Some(timestamp) = value.get("timestamp") {
        if let Some(micros) = timestamp.as_u64() {
            return Some(micros);
        }
        if let (Some(sec), Some(nanosec)) = (
            object_u64(timestamp, "sec"),
            object_u64(timestamp, "nanosec"),
        ) {
            return Some(
                sec.saturating_mul(1_000_000)
                    .saturating_add(nanosec / 1_000),
            );
        }
    }
    let stamp = value.get("header")?.get("stamp")?;
    Some(
        object_u64(stamp, "sec")?
            .saturating_mul(1_000_000)
            .saturating_add(object_u64(stamp, "nanosec")? / 1_000),
    )
}

/// Convert a decoded `sensor_msgs/msg/Image` object at the media boundary.
pub fn decode_raw_image(
    value: &serde_json::Value,
    payload: &Bytes,
) -> Result<RawImageFrame, MediaError> {
    let width =
        u32::try_from(object_u64(value, "width").ok_or(MediaError::InvalidImage("missing width"))?)
            .map_err(|_| MediaError::InvalidImage("image width overflows"))?;
    let height = u32::try_from(
        object_u64(value, "height").ok_or(MediaError::InvalidImage("missing height"))?,
    )
    .map_err(|_| MediaError::InvalidImage("image height overflows"))?;
    let step =
        u32::try_from(object_u64(value, "step").ok_or(MediaError::InvalidImage("missing step"))?)
            .map_err(|_| MediaError::InvalidImage("image step overflows"))?;
    let encoding = value
        .get("encoding")
        .and_then(serde_json::Value::as_str)
        .ok_or(MediaError::InvalidImage("missing image encoding"))?;
    let data = value_bytes(
        value
            .get("data")
            .ok_or(MediaError::InvalidImage("missing image data"))?,
        payload,
    )?;
    RawImageFrame::new(
        header_timestamp(value).unwrap_or_default(),
        width,
        height,
        encoding,
        step,
        data,
    )
}

/// Convert a `sensor_msgs/msg/CompressedImage` JPEG object.
pub fn decode_jpeg_image(
    value: &serde_json::Value,
    payload: &Bytes,
) -> Result<RawImageFrame, MediaError> {
    let data = value_bytes(
        value
            .get("data")
            .ok_or(MediaError::InvalidImage("missing JPEG data"))?,
        payload,
    )?;
    if !data.starts_with(&[0xff, 0xd8, 0xff]) {
        return Err(MediaError::Unsupported(
            "compressed image is not a supported JPEG payload".into(),
        ));
    }
    RawImageFrame::from_jpeg(header_timestamp(value).unwrap_or_default(), &data)
}

/// Extract a pre-encoded ROS video payload while preserving its bytes.
pub fn decode_encoded_video(
    value: &serde_json::Value,
    payload: &Bytes,
    codec: VideoCodec,
) -> Result<EncodedVideoFrame, MediaError> {
    let data = value_bytes(
        value
            .get("data")
            .ok_or(MediaError::InvalidPayload("missing encoded video data"))?,
        payload,
    )?;
    let timestamp = header_timestamp(value).unwrap_or_default();
    let declared_keyframe = value
        .get("keyframe")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);
    let keyframe = declared_keyframe || video_payload_has_keyframe(codec, &data);
    EncodedVideoFrame::new(timestamp, codec, data, keyframe)
}

fn video_payload_has_keyframe(codec: VideoCodec, payload: &Bytes) -> bool {
    if codec == VideoCodec::Av1 {
        return av1_payload_has_keyframe(payload);
    }
    let Ok(units) = split_video_units(payload) else {
        return false;
    };
    units.iter().any(|unit| {
        let offset = find_start_code(unit, 0)
            .map(|start| start + start_code_len(&unit[start..]))
            .unwrap_or(0);
        let Some(&header) = unit.get(offset) else {
            return false;
        };
        match codec {
            VideoCodec::H264 => {
                header & 0x1f == 5
                    || (header & 0x1f == 6
                        && h264_sei_has_recovery_point(&unit[offset.saturating_add(1)..]))
            }
            VideoCodec::H265 => matches!((header >> 1) & 0x3f, 16..=21),
            VideoCodec::Av1 => false,
        }
    })
}

fn h264_sei_has_recovery_point(payload: &[u8]) -> bool {
    let mut rbsp = Vec::with_capacity(payload.len());
    let mut zeros: usize = 0;
    for &byte in payload {
        if zeros >= 2 && byte == 3 {
            zeros = 0;
            continue;
        }
        rbsp.push(byte);
        if byte == 0 {
            zeros = zeros.saturating_add(1);
        } else {
            zeros = 0;
        }
    }
    let mut offset = 0;
    while offset + 2 <= rbsp.len() {
        let mut kind = 0usize;
        while rbsp.get(offset) == Some(&0xff) {
            kind = kind.saturating_add(255);
            offset += 1;
        }
        let Some(&byte) = rbsp.get(offset) else {
            return false;
        };
        kind = kind.saturating_add(byte.into());
        offset += 1;
        let mut size = 0usize;
        while rbsp.get(offset) == Some(&0xff) {
            size = size.saturating_add(255);
            offset += 1;
        }
        let Some(&byte) = rbsp.get(offset) else {
            return false;
        };
        size = size.saturating_add(byte.into());
        offset += 1;
        let end = offset.saturating_add(size);
        if end > rbsp.len() {
            return false;
        }
        if kind == 6 && recovery_point_payload(&rbsp[offset..end]) {
            return true;
        }
        offset = end;
    }
    false
}

fn recovery_point_payload(payload: &[u8]) -> bool {
    let Some(first) = payload.first() else {
        return false;
    };
    let leading = first.leading_zeros() as usize;
    let bits = leading.saturating_mul(2).saturating_add(1);
    bits + 4 <= payload.len().saturating_mul(8)
}

fn av1_payload_has_keyframe(payload: &Bytes) -> bool {
    let mut offset = 0;
    while offset < payload.len() {
        let Some(&header) = payload.get(offset) else {
            return false;
        };
        if header & 0x80 != 0 {
            return false;
        }
        let obu_type = (header >> 3) & 0x0f;
        let has_extension = header & 0x04 != 0;
        let has_size = header & 0x02 != 0;
        offset += 1;
        if has_extension {
            offset = offset.saturating_add(1);
        }
        if offset > payload.len() {
            return false;
        }
        let size = if has_size {
            let mut value = 0usize;
            let mut shift = 0;
            loop {
                let Some(&byte) = payload.get(offset) else {
                    return false;
                };
                offset += 1;
                value |= usize::from(byte & 0x7f) << shift;
                if byte & 0x80 == 0 {
                    break;
                }
                shift += 7;
                if shift >= usize::BITS {
                    return false;
                }
            }
            value
        } else {
            payload.len().saturating_sub(offset)
        };
        let end = offset.saturating_add(size);
        if end > payload.len() {
            return false;
        }
        match obu_type {
            1 => return true,
            3 | 6
                if payload.get(offset).is_some_and(|first_byte| {
                    (first_byte & 0x80) == 0 && (first_byte >> 5) & 0x03 == 0
                }) =>
            {
                return true;
            }
            _ => {}
        }
        offset = end;
    }
    false
}

impl EncodedVideoFrame {
    pub fn new(
        timestamp_micros: u64,
        codec: VideoCodec,
        payload: Bytes,
        keyframe: bool,
    ) -> Result<Self, MediaError> {
        if payload.is_empty() || payload.len() > MAX_MEDIA_BYTES {
            return Err(MediaError::InvalidPayload(
                "encoded video payload is empty or too large",
            ));
        }
        Ok(Self {
            timestamp_micros,
            codec,
            payload,
            keyframe,
        })
    }

    /// Split Annex-B or AVCC/HVCC framing into access units while preserving
    /// each unit's bytes. AV1 is already packetized by the ROS transport.
    pub fn access_units(&self) -> Result<Vec<Bytes>, MediaError> {
        match self.codec {
            VideoCodec::Av1 => Ok(vec![self.payload.clone()]),
            VideoCodec::H264 | VideoCodec::H265 => split_video_units(&self.payload),
        }
    }
}

fn split_video_units(payload: &Bytes) -> Result<Vec<Bytes>, MediaError> {
    if payload.len() < 4 {
        return Err(MediaError::InvalidPayload(
            "encoded video payload is too short",
        ));
    }
    // Try lengths first: a 256-511 byte unit's prefix reads as a start code,
    // while Annex-B practically never tiles exactly as lengths.
    let length_prefixed = length_prefixed_units(payload);
    if length_prefixed.is_err() && find_start_code(payload, 0) == Some(0) {
        let mut starts = Vec::new();
        let mut at = 0;
        while let Some(start) = find_start_code(payload, at) {
            starts.push(start);
            at = start.saturating_add(start_code_len(&payload[start..]));
            if at >= payload.len() {
                break;
            }
        }
        let mut units = Vec::with_capacity(starts.len());
        for (index, start) in starts.iter().enumerate() {
            let prefix = *start + start_code_len(&payload[*start..]);
            let end = starts.get(index + 1).copied().unwrap_or(payload.len());
            if prefix >= end {
                continue;
            }
            // Keep the original Annex-B delimiter with each unit. This makes
            // the access unit safe to hand to a passthrough publisher without
            // rebuilding or copying the NAL bytes.
            units.push(payload.slice(*start..end));
        }
        if units.is_empty() {
            return Err(MediaError::InvalidPayload(
                "Annex-B payload has no NAL units",
            ));
        }
        return Ok(units);
    }
    length_prefixed
}

fn length_prefixed_units(payload: &Bytes) -> Result<Vec<Bytes>, MediaError> {
    let mut units = Vec::new();
    let mut at = 0;
    while at < payload.len() {
        let end = at
            .checked_add(4)
            .ok_or(MediaError::InvalidPayload("AVCC length overflow"))?;
        if end > payload.len() {
            return Err(MediaError::InvalidPayload("truncated AVCC length"));
        }
        let len = u32::from_be_bytes(payload[at..end].try_into().expect("checked length")) as usize;
        at = end;
        let end = at
            .checked_add(len)
            .ok_or(MediaError::InvalidPayload("AVCC unit overflow"))?;
        if len == 0 || end > payload.len() {
            return Err(MediaError::InvalidPayload("truncated AVCC unit"));
        }
        units.push(payload.slice(at..end));
        at = end;
    }
    if units.is_empty() {
        return Err(MediaError::InvalidPayload("AVCC payload has no units"));
    }
    Ok(units)
}

fn find_start_code(payload: &[u8], from: usize) -> Option<usize> {
    let bytes = payload.get(from..)?;
    (0..bytes.len()).find_map(|offset| {
        let rest = &bytes[offset..];
        (rest.starts_with(&[0, 0, 0, 1]) || rest.starts_with(&[0, 0, 1])).then_some(from + offset)
    })
}

fn start_code_len(payload: &[u8]) -> usize {
    if payload.starts_with(&[0, 0, 0, 1]) {
        4
    } else {
        3
    }
}

/// A validated raw `sensor_msgs/msg/Image` sample.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RawImageFrame {
    pub timestamp_micros: u64,
    pub width: u32,
    pub height: u32,
    pub encoding: String,
    pub step: u32,
    pub data: Bytes,
}

impl RawImageFrame {
    pub fn new(
        timestamp_micros: u64,
        width: u32,
        height: u32,
        encoding: impl Into<String>,
        step: u32,
        data: Bytes,
    ) -> Result<Self, MediaError> {
        let encoding = encoding.into().to_ascii_lowercase();
        let bytes_per_pixel = match encoding.as_str() {
            "rgb8" | "bgr8" => 3,
            "rgba8" | "bgra8" => 4,
            "mono8" => 1,
            "yuyv" | "yuy2" | "yuv422_yuy2" | "uyvy" | "yuv422" => 2,
            "nv12" => 1,
            _ => {
                return Err(MediaError::Unsupported(format!(
                    "unsupported image encoding {encoding:?}"
                )));
            }
        };
        let subsampled = match encoding.as_str() {
            "nv12" => !width.is_multiple_of(2) || !height.is_multiple_of(2),
            "yuyv" | "yuy2" | "yuv422_yuy2" | "uyvy" | "yuv422" => !width.is_multiple_of(2),
            _ => false,
        };
        if width < 2 || height < 2 || subsampled {
            return Err(MediaError::InvalidImage(
                "image dimensions are too small or split a chroma sample",
            ));
        }
        let minimum_step = match encoding.as_str() {
            "nv12" => width,
            _ => width
                .checked_mul(bytes_per_pixel)
                .ok_or(MediaError::InvalidImage("image row is too wide"))?,
        };
        if step < minimum_step {
            return Err(MediaError::InvalidImage("image step is smaller than a row"));
        }
        let rows = match encoding.as_str() {
            "nv12" => height.checked_mul(3).and_then(|value| value.checked_div(2)),
            _ => Some(height),
        }
        .ok_or(MediaError::InvalidImage("image dimensions overflow"))?;
        let required = usize::try_from(step)
            .ok()
            .and_then(|step| step.checked_mul(rows as usize))
            .ok_or(MediaError::InvalidImage("image buffer size overflow"))?;
        if required > MAX_MEDIA_BYTES || data.len() < required {
            return Err(MediaError::InvalidImage(
                "image buffer is truncated or too large",
            ));
        }
        // 4:2:0 encoders need even dimensions, so crop an odd last row or column.
        Ok(Self {
            timestamp_micros,
            width: width & !1,
            height: height & !1,
            encoding,
            step,
            data,
        })
    }

    pub fn size(&self) -> Size {
        Size::new(self.width, self.height)
    }

    /// Convert a ROS image into the encoder's CPU I420 surface.
    pub fn to_i420(&self) -> Result<I420, MediaError> {
        let size = self.size();
        let color = Color::infer(size);
        let data = self.data.as_ref();
        let step = self.step as usize;
        match self.encoding.as_str() {
            "rgb8" => I420::from_rgb(data, self.step, size, color).map_err(video_error),
            "bgr8" => bgr_to_i420(data, step, size, color),
            "rgba8" => I420::from_rgba(data, self.step, size, color).map_err(video_error),
            "bgra8" => I420::from_bgra(data, self.step, size, color).map_err(video_error),
            "mono8" => mono_to_i420(data, step, size),
            "yuyv" | "yuy2" | "yuv422_yuy2" => packed_422_to_i420(data, step, size, false),
            "uyvy" | "yuv422" => packed_422_to_i420(data, step, size, true),
            "nv12" => nv12_to_i420(data, step, size),
            _ => Err(MediaError::Unsupported(format!(
                "unsupported image encoding {:?}",
                self.encoding
            ))),
        }
    }

    pub fn to_video_frame(&self) -> Result<VideoFrame, MediaError> {
        let timestamp = moq_net::Timestamp::from_micros(self.timestamp_micros)
            .map_err(|error| MediaError::InvalidTimestamp(error.to_string()))?;
        Ok(VideoFrame::new(timestamp, Surface::I420(self.to_i420()?)))
    }

    pub fn from_jpeg(timestamp_micros: u64, jpeg: &[u8]) -> Result<Self, MediaError> {
        if jpeg.is_empty() || jpeg.len() > MAX_MEDIA_BYTES {
            return Err(MediaError::InvalidImage("JPEG is empty or too large"));
        }
        let mut decoder = JpegDecoder::new(Cursor::new(jpeg));
        decoder.set_max_decoding_buffer_size(MAX_MEDIA_BYTES);
        decoder
            .read_info()
            .map_err(|error| MediaError::Decode(error.to_string()))?;
        let info = decoder
            .info()
            .ok_or(MediaError::InvalidImage("JPEG has no dimensions"))?;
        let bytes_per_pixel = match info.pixel_format {
            jpeg_decoder::PixelFormat::L8 => 1,
            jpeg_decoder::PixelFormat::RGB24 => 3,
            _ => {
                return Err(MediaError::Unsupported(
                    "JPEG must be grayscale or RGB".into(),
                ));
            }
        };
        let required = usize::from(info.width)
            .checked_mul(usize::from(info.height))
            .and_then(|pixels| pixels.checked_mul(bytes_per_pixel))
            .ok_or(MediaError::InvalidImage("JPEG dimensions overflow"))?;
        if required > MAX_MEDIA_BYTES {
            return Err(MediaError::InvalidImage("decoded JPEG is too large"));
        }
        let rgb = decoder
            .decode()
            .map_err(|error| MediaError::Decode(error.to_string()))?;
        let width = u32::from(info.width);
        let height = u32::from(info.height);
        let (encoding, step) = match info.pixel_format {
            jpeg_decoder::PixelFormat::L8 => ("mono8", width),
            jpeg_decoder::PixelFormat::RGB24 => (
                "rgb8",
                width
                    .checked_mul(3)
                    .ok_or(MediaError::InvalidImage("JPEG row overflow"))?,
            ),
            _ => unreachable!("pixel format validated above"),
        };
        Self::new(
            timestamp_micros,
            width,
            height,
            encoding,
            step,
            Bytes::from(rgb),
        )
    }
}

fn bgr_to_i420(data: &[u8], step: usize, size: Size, color: Color) -> Result<I420, MediaError> {
    let row = usize::try_from(size.width)
        .map_err(|_| MediaError::InvalidImage("width overflow"))?
        .checked_mul(3)
        .ok_or(MediaError::InvalidImage("row overflow"))?;
    let mut rgb = vec![
        0u8;
        row.checked_mul(size.height as usize)
            .ok_or(MediaError::InvalidImage("image overflow"))?
    ];
    for y in 0..size.height as usize {
        let source = &data[y * step..y * step + row];
        let target = &mut rgb[y * row..(y + 1) * row];
        let (source, _) = source.as_chunks::<3>();
        let (target, _) = target.as_chunks_mut::<3>();
        for (src, dst) in source.iter().zip(target.iter_mut()) {
            dst.copy_from_slice(&[src[2], src[1], src[0]]);
        }
    }
    I420::from_rgb(&rgb, size.width * 3, size, color).map_err(video_error)
}

fn mono_to_i420(data: &[u8], step: usize, size: Size) -> Result<I420, MediaError> {
    let pixels = (size.width as usize)
        .checked_mul(size.height as usize)
        .ok_or(MediaError::InvalidImage("image overflow"))?;
    let mut output = vec![
        0u8;
        pixels
            .checked_mul(3)
            .and_then(|v| v.checked_div(2))
            .ok_or(MediaError::InvalidImage("I420 overflow"))?
    ];
    for y in 0..size.height as usize {
        output[y * size.width as usize..(y + 1) * size.width as usize]
            .copy_from_slice(&data[y * step..y * step + size.width as usize]);
    }
    output[pixels..].fill(128);
    I420::new(size, output).map_err(video_error)
}

fn packed_422_to_i420(
    data: &[u8],
    step: usize,
    size: Size,
    uyvy: bool,
) -> Result<I420, MediaError> {
    let width = size.width as usize;
    let height = size.height as usize;
    let pixels = width
        .checked_mul(height)
        .ok_or(MediaError::InvalidImage("image overflow"))?;
    let chroma = pixels / 4;
    let mut output = vec![0u8; pixels + chroma * 2];
    for y in 0..height {
        let row = &data[y * step..y * step + width * 2];
        for x in (0..width).step_by(2) {
            let at = x * 2;
            let (u, y0, v, y1) = if uyvy {
                (row[at], row[at + 1], row[at + 2], row[at + 3])
            } else {
                (row[at + 1], row[at], row[at + 3], row[at + 2])
            };
            output[y * width + x] = y0;
            output[y * width + x + 1] = y1;
            if y % 2 == 0 {
                let chroma_at = (y / 2) * (width / 2) + x / 2;
                output[pixels + chroma_at] = u;
                output[pixels + chroma + chroma_at] = v;
            } else {
                let chroma_at = (y / 2) * (width / 2) + x / 2;
                output[pixels + chroma_at] =
                    ((u16::from(output[pixels + chroma_at]) + u16::from(u)) / 2) as u8;
                output[pixels + chroma + chroma_at] =
                    ((u16::from(output[pixels + chroma + chroma_at]) + u16::from(v)) / 2) as u8;
            }
        }
    }
    I420::new(size, output).map_err(video_error)
}

fn nv12_to_i420(data: &[u8], step: usize, size: Size) -> Result<I420, MediaError> {
    let width = size.width as usize;
    let height = size.height as usize;
    let pixels = width
        .checked_mul(height)
        .ok_or(MediaError::InvalidImage("image overflow"))?;
    let chroma = pixels / 4;
    let mut output = vec![0u8; pixels + chroma * 2];
    for y in 0..height {
        output[y * width..(y + 1) * width].copy_from_slice(&data[y * step..y * step + width]);
    }
    let chroma_start = step
        .checked_mul(height)
        .ok_or(MediaError::InvalidImage("NV12 overflow"))?;
    for y in 0..height / 2 {
        let row = &data[chroma_start + y * step..chroma_start + y * step + width];
        for x in 0..width / 2 {
            output[pixels + y * (width / 2) + x] = row[x * 2];
            output[pixels + chroma + y * (width / 2) + x] = row[x * 2 + 1];
        }
    }
    I420::new(size, output).map_err(video_error)
}

/// A small on-demand gate shared by ROS image and compressed-video publishers.
/// It is intentionally independent of a transport so it can be exercised in CI
/// without a camera or a relay.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct OnDemandGate {
    subscribers: usize,
    encoded_frames: u64,
}

impl OnDemandGate {
    pub fn set_subscribers(&mut self, subscribers: usize) {
        self.subscribers = subscribers;
    }
    pub fn subscribers(&self) -> usize {
        self.subscribers
    }
    pub fn encoded_frames(&self) -> u64 {
        self.encoded_frames
    }
    pub fn should_encode(&self) -> bool {
        self.subscribers > 0
    }
    pub fn record_encoded(&mut self) -> bool {
        if !self.should_encode() {
            return false;
        }
        self.encoded_frames = self.encoded_frames.saturating_add(1);
        true
    }
}

/// Tracks resolution generations so an encoder can be reopened cleanly when a
/// ROS camera changes geometry mid-stream.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct ResolutionTracker {
    current: Option<Size>,
    generation: u64,
}

impl ResolutionTracker {
    pub fn observe(&mut self, size: Size) -> bool {
        if self.current == Some(size) {
            return false;
        }
        self.current = Some(size);
        self.generation = self.generation.saturating_add(1);
        true
    }
    pub fn current(&self) -> Option<Size> {
        self.current
    }
    pub fn generation(&self) -> u64 {
        self.generation
    }
}

/// Audio track metadata used to configure `moq-audio`'s Opus producer.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct AudioTrackConfig {
    pub sample_rate: u32,
    pub channels: u8,
    pub priority: u8,
}

/// A bounded interleaved PCM buffer from `foxglove_msgs/msg/RawAudio`.
#[derive(Clone, Debug, PartialEq)]
pub struct AudioPcmFrame {
    pub timestamp_micros: u64,
    pub sample_rate: u32,
    pub channels: u8,
    pub samples: Vec<f32>,
}

/// Extract interleaved float PCM from the common RawAudio representations.
pub fn decode_audio_pcm(
    value: &serde_json::Value,
    payload: &Bytes,
) -> Result<AudioPcmFrame, MediaError> {
    let sample_rate = object_u64(value, "sample_rate")
        .or_else(|| object_u64(value, "sampleRate"))
        .and_then(|value| u32::try_from(value).ok())
        .unwrap_or(48_000);
    let channels = object_u64(value, "number_of_channels")
        .or_else(|| object_u64(value, "channels"))
        .or_else(|| object_u64(value, "num_channels"))
        .and_then(|value| u8::try_from(value).ok())
        .unwrap_or(1);
    let format = value
        .get("format")
        .and_then(serde_json::Value::as_str)
        .unwrap_or("pcm-f32");
    let samples = match value.get("data") {
        Some(serde_json::Value::Array(values)) => values
            .iter()
            .map(|value| {
                value
                    .as_f64()
                    .map(|value| value as f32)
                    .ok_or(MediaError::InvalidAudio("PCM sample is not numeric"))
            })
            .collect::<Result<Vec<_>, _>>()?,
        Some(value) => {
            let bytes = value_bytes(value, payload)?;
            match format.to_ascii_lowercase().as_str() {
                "pcm-s16" | "s16" | "pcm16" => {
                    if bytes.len() % 2 != 0 {
                        return Err(MediaError::InvalidAudio("PCM s16 data is not aligned"));
                    }
                    let (chunks, remainder) = bytes.as_chunks::<2>();
                    debug_assert!(remainder.is_empty());
                    chunks
                        .iter()
                        .map(|bytes| f32::from(i16::from_le_bytes(*bytes)) / 32_768.0)
                        .collect()
                }
                _ => {
                    if bytes.len() % 4 != 0 {
                        return Err(MediaError::InvalidAudio("PCM f32 data is not aligned"));
                    }
                    let (chunks, remainder) = bytes.as_chunks::<4>();
                    debug_assert!(remainder.is_empty());
                    chunks
                        .iter()
                        .map(|bytes| f32::from_le_bytes(*bytes))
                        .collect()
                }
            }
        }
        None => return Err(MediaError::InvalidAudio("missing PCM data")),
    };
    AudioPcmFrame::new(
        header_timestamp(value).unwrap_or_default(),
        sample_rate,
        channels,
        samples,
    )
}

/// Adapter for raw ROS image topics. Conversion is demand-gated before any
/// pixel allocation, and a geometry change gets a fresh encoder generation.
pub struct RawVideoProducer {
    inner: moq_video::encode::Producer,
    broadcast: moq_net::broadcast::Producer,
    catalog: moq_mux::catalog::Producer<crate::RosCatalogExt>,
    allocator: moq_net::bandwidth::Allocator,
    track: String,
    codec: moq_video::encode::Codec,
    framerate: FrameRate,
    resolution: ResolutionTracker,
    gate: OnDemandGate,
}

impl fmt::Debug for RawVideoProducer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RawVideoProducer")
            .field("track", &self.track)
            .field("codec", &self.codec)
            .field("resolution", &self.resolution)
            .field("gate", &self.gate)
            .finish()
    }
}

impl RawVideoProducer {
    pub(crate) async fn new(
        broadcast: &moq_net::broadcast::Producer,
        catalog: moq_mux::catalog::Producer<crate::RosCatalogExt>,
        track: impl Into<String>,
        size: Size,
        framerate: FrameRate,
        codec: moq_video::encode::Codec,
        allocator: moq_net::bandwidth::Allocator,
    ) -> Result<Self, MediaError> {
        let track = track.into();
        let mut config = moq_video::encode::Config::new(size.width, size.height, framerate);
        config.codec = codec;
        let mut options = moq_video::encode::Options::new(config);
        options.track = Some(track.clone());
        options.bandwidth = allocator.clone();
        let inner = moq_video::encode::Producer::new(broadcast, catalog.clone(), options)
            .await
            .map_err(|error| MediaError::Encode(error.to_string()))?;
        let mut resolution = ResolutionTracker::default();
        let _ = resolution.observe(size);
        Ok(Self {
            inner,
            broadcast: broadcast.clone(),
            catalog,
            allocator,
            track,
            codec,
            framerate,
            resolution,
            gate: OnDemandGate::default(),
        })
    }

    pub fn demand(&self) -> moq_net::track::Demand {
        self.inner.demand()
    }

    pub fn encoded_frames(&self) -> u64 {
        self.gate.encoded_frames()
    }

    pub fn generation(&self) -> u64 {
        self.resolution.generation()
    }

    pub async fn write(&mut self, image: &RawImageFrame) -> Result<bool, MediaError> {
        let wanted = self.inner.demand().wanted();
        self.gate.set_subscribers(usize::from(wanted));
        if !wanted {
            return Ok(false);
        }
        if self.resolution.current() != Some(image.size()) {
            self.reopen(image.size()).await?;
            // The new track has no viewer until it is found in the catalog.
            if !self.inner.demand().wanted() {
                self.gate.set_subscribers(0);
                return Ok(false);
            }
        }
        let frame = image.to_video_frame()?;
        self.inner
            .write(frame)
            .await
            .map_err(|error| MediaError::Encode(error.to_string()))?;
        let _ = self.gate.record_encoded();
        Ok(true)
    }

    /// Release the encoder after the last viewer left. The next one gets a
    /// fresh encoder and a keyframe.
    pub async fn idle(&mut self) -> Result<(), MediaError> {
        self.inner
            .discontinuity()
            .await
            .map_err(|error| MediaError::Encode(error.to_string()))
    }

    async fn reopen(&mut self, size: Size) -> Result<(), MediaError> {
        let generation = self.resolution.generation().saturating_add(1);
        let options = VideoGenerationOptions {
            broadcast: &self.broadcast,
            catalog: &self.catalog,
            track: &self.track,
            size,
            framerate: self.framerate,
            codec: self.codec,
            allocator: self.allocator.clone(),
            generation,
        };
        let _finished = std::mem::replace(&mut self.inner, open_video_generation(options).await?)
            .finish()
            .await
            .map_err(|error| MediaError::Encode(error.to_string()))?;
        let _ = self.resolution.observe(size);
        Ok(())
    }
}

struct VideoGenerationOptions<'a> {
    broadcast: &'a moq_net::broadcast::Producer,
    catalog: &'a moq_mux::catalog::Producer<crate::RosCatalogExt>,
    track: &'a str,
    size: Size,
    framerate: FrameRate,
    codec: moq_video::encode::Codec,
    allocator: moq_net::bandwidth::Allocator,
    generation: u64,
}

async fn open_video_generation(
    options: VideoGenerationOptions<'_>,
) -> Result<moq_video::encode::Producer, MediaError> {
    let VideoGenerationOptions {
        broadcast,
        catalog,
        track,
        size,
        framerate,
        codec,
        allocator,
        generation,
    } = options;
    let mut config = moq_video::encode::Config::new(size.width, size.height, framerate);
    config.codec = codec;
    let mut options = moq_video::encode::Options::new(config);
    options.track = Some(format!("{track}.g{generation}"));
    options.bandwidth = allocator;
    moq_video::encode::Producer::new(broadcast, catalog.clone(), options)
        .await
        .map_err(|error| MediaError::Encode(error.to_string()))
}

/// Adapter for `foxglove_msgs/msg/RawAudio` PCM samples. The underlying
/// producer handles Opus packetization, resampling, and group discontinuities.
pub struct OpusAudioProducer {
    inner: moq_audio::encode::Producer,
    gate: OnDemandGate,
    input_rate: u32,
    channels: u8,
    was_watched: bool,
}

impl fmt::Debug for OpusAudioProducer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("OpusAudioProducer")
            .field("gate", &self.gate)
            .finish()
    }
}

impl OpusAudioProducer {
    pub(crate) fn new(
        broadcast: &moq_net::broadcast::Producer,
        catalog: moq_mux::catalog::Producer<crate::RosCatalogExt>,
        track: impl Into<String>,
        config: &AudioTrackConfig,
        allocator: moq_net::bandwidth::Allocator,
    ) -> Result<Self, MediaError> {
        let input = config.input()?;
        let mut options = moq_audio::encode::Options::default();
        options.track = Some(track.into());
        options.config = config.opus_config()?;
        options.bandwidth = allocator;
        // Samples are stamped on the bridge clock, so follow it across gaps.
        options.clock = Some(moq_audio::encode::Clock::Host);
        let inner = moq_audio::encode::Producer::new(broadcast, catalog, input, &options)
            .map_err(|error| MediaError::Encode(error.to_string()))?;
        Ok(Self {
            inner,
            gate: OnDemandGate::default(),
            input_rate: config.sample_rate,
            channels: config.channels,
            was_watched: false,
        })
    }

    pub fn demand(&self) -> moq_net::track::Demand {
        self.inner.demand()
    }

    pub fn encoded_frames(&self) -> u64 {
        self.gate.encoded_frames()
    }

    pub fn write(&mut self, frame: &AudioPcmFrame) -> Result<bool, MediaError> {
        let wanted = self.inner.demand().wanted();
        self.gate.set_subscribers(usize::from(wanted));
        if !wanted {
            self.idle()?;
            return Ok(false);
        }
        // The track's layout is fixed, so remix a source that changed its own.
        let frame = &frame.remix(self.channels);
        let frame = if frame.sample_rate == self.input_rate {
            frame.clone()
        } else {
            frame.resample(self.input_rate)?
        };
        if !self.was_watched {
            self.inner.reanchor();
        }
        self.inner
            .write(&frame.to_moq_frame()?)
            .map_err(|error| MediaError::Encode(error.to_string()))?;
        let _ = self.gate.record_encoded();
        self.was_watched = true;
        Ok(true)
    }

    /// Mark a break after the last viewer left.
    pub fn idle(&mut self) -> Result<(), MediaError> {
        if std::mem::take(&mut self.was_watched) {
            self.inner
                .discontinuity()
                .map_err(|error| MediaError::Encode(error.to_string()))?;
        }
        Ok(())
    }
}

impl AudioPcmFrame {
    pub fn new(
        timestamp_micros: u64,
        sample_rate: u32,
        channels: u8,
        samples: Vec<f32>,
    ) -> Result<Self, MediaError> {
        let config = AudioTrackConfig::new(sample_rate, channels)?;
        let channels = usize::from(config.channels);
        if samples.is_empty()
            || !samples.len().is_multiple_of(channels)
            || samples.len() > MAX_MEDIA_BYTES / 4
        {
            return Err(MediaError::InvalidAudio(
                "PCM sample count is invalid or too large",
            ));
        }
        if samples.iter().any(|sample| !sample.is_finite()) {
            return Err(MediaError::InvalidAudio("PCM contains a non-finite sample"));
        }
        Ok(Self {
            timestamp_micros,
            sample_rate,
            channels: config.channels,
            samples,
        })
    }

    /// Duplicate mono or average stereo to reach `channels`.
    fn remix(&self, channels: u8) -> Self {
        let samples = match (self.channels, channels) {
            (1, 2) => self.samples.iter().flat_map(|s| [*s, *s]).collect(),
            (2, 1) => {
                let (pairs, _) = self.samples.as_chunks::<2>();
                pairs.iter().map(|[l, r]| (l + r) / 2.0).collect()
            }
            _ => self.samples.clone(),
        };
        Self {
            channels,
            samples,
            ..*self
        }
    }

    /// Resample interleaved PCM with a bounded linear interpolator. The Opus
    /// producer applies its own high-quality resampler too, but doing this at
    /// the ROS boundary gives compressed and raw audio the same contract.
    pub fn resample(&self, output_rate: u32) -> Result<Self, MediaError> {
        AudioTrackConfig::new(output_rate, self.channels)?;
        if output_rate == self.sample_rate {
            return Ok(self.clone());
        }
        let channels = usize::from(self.channels);
        let input_frames = self.samples.len() / channels;
        let output_frames: usize = ((input_frames as u128 * u128::from(output_rate))
            .div_ceil(u128::from(self.sample_rate)))
        .try_into()
        .map_err(|_| MediaError::InvalidAudio("resampled frame count overflows"))?;
        let output_samples = output_frames
            .checked_mul(channels)
            .ok_or(MediaError::InvalidAudio("resampled sample count overflows"))?;
        if output_samples > MAX_MEDIA_BYTES / std::mem::size_of::<f32>() {
            return Err(MediaError::InvalidAudio("resampled audio is too large"));
        }
        let mut samples = Vec::with_capacity(output_samples);
        for output in 0..output_frames {
            let position = (output as f64) * f64::from(self.sample_rate) / f64::from(output_rate);
            let left = position.floor() as usize;
            let right = (left + 1).min(input_frames.saturating_sub(1));
            let fraction = (position - left as f64) as f32;
            for channel in 0..channels {
                let a = self.samples[left.min(input_frames.saturating_sub(1)) * channels + channel];
                let b = self.samples[right * channels + channel];
                samples.push(a + (b - a) * fraction);
            }
        }
        Self::new(self.timestamp_micros, output_rate, self.channels, samples)
    }

    pub fn to_moq_frame(&self) -> Result<moq_audio::Frame, MediaError> {
        let timestamp = moq_net::Timestamp::from_micros(self.timestamp_micros)
            .map_err(|error| MediaError::InvalidTimestamp(error.to_string()))?;
        let mut bytes = Vec::with_capacity(self.samples.len() * 4);
        for sample in &self.samples {
            bytes.extend_from_slice(&sample.to_le_bytes());
        }
        Ok(moq_audio::Frame::new(timestamp, Bytes::from(bytes)))
    }
}

impl AudioTrackConfig {
    pub fn new(sample_rate: u32, channels: u8) -> Result<Self, MediaError> {
        if !(8_000..=192_000).contains(&sample_rate) {
            return Err(MediaError::Unsupported(format!(
                "unsupported Opus sample rate {sample_rate}"
            )));
        }
        if !matches!(channels, 1 | 2) {
            return Err(MediaError::Unsupported(
                "Opus bridge supports mono or stereo audio".into(),
            ));
        }
        Ok(Self {
            sample_rate,
            channels,
            priority: 100,
        })
    }

    pub fn input(&self) -> Result<moq_audio::encode::Input, MediaError> {
        let layout = match self.channels {
            1 => AudioLayout::Mono,
            2 => AudioLayout::Stereo,
            _ => unreachable!("validated above"),
        };
        Ok(moq_audio::encode::Input::new(self.sample_rate, layout))
    }

    /// Opus's nearest supported output configuration. The input remains at
    /// its declared rate and `moq-audio` performs the bounded resampling.
    pub fn opus_config(&self) -> Result<moq_audio::encode::Config, MediaError> {
        let input = self.input()?;
        Ok(moq_audio::encode::Config::from_input(
            moq_audio::encode::Codec::Opus,
            &input,
        ))
    }
}

#[derive(Debug)]
pub enum MediaError {
    InvalidCamera(String),
    InvalidImage(&'static str),
    InvalidPayload(&'static str),
    InvalidTimestamp(String),
    Decode(String),
    Unsupported(String),
    InvalidAudio(&'static str),
    Encode(String),
}

fn video_error(error: moq_video::Error) -> MediaError {
    MediaError::Decode(error.to_string())
}

impl fmt::Display for MediaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidCamera(message) => write!(f, "invalid camera: {message}"),
            Self::InvalidImage(message) => f.write_str(message),
            Self::InvalidPayload(message) => f.write_str(message),
            Self::InvalidTimestamp(message) => write!(f, "invalid media timestamp: {message}"),
            Self::Decode(message) => write!(f, "media decode failed: {message}"),
            Self::Unsupported(message) => f.write_str(message),
            Self::InvalidAudio(message) => f.write_str(message),
            Self::Encode(message) => write!(f, "media encode failed: {message}"),
        }
    }
}

impl std::error::Error for MediaError {}

/// A camera name becomes one token of the ROS topic `/cam/<name>` on a joined host.
fn validate_name(value: &str, what: &str) -> Result<(), MediaError> {
    if value.len() > MAX_NAME_BYTES
        || value.as_bytes().first().is_none_or(u8::is_ascii_digit)
        || !value
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_')
    {
        return Err(MediaError::InvalidCamera(format!(
            "{what} must use only letters, digits and underscores, and not start with a digit"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_camera_and_rejects_navigation() {
        assert_eq!(
            "front:/dev/video0".parse::<CameraSpec>().unwrap().name,
            "front"
        );
        assert!("front".parse::<CameraSpec>().is_err());
        assert!("front:/dev/../video0".parse::<CameraSpec>().is_err());
        assert!("/front:/dev/video0".parse::<CameraSpec>().is_err());
        assert!("front-left:/dev/video0".parse::<CameraSpec>().is_err());
    }

    #[test]
    fn passthrough_preserves_annex_b_units() {
        let frame = EncodedVideoFrame::new(
            7,
            VideoCodec::H264,
            Bytes::from_static(b"\x00\x00\x00\x01abc\x00\x00\x01def"),
            true,
        )
        .unwrap();
        assert_eq!(
            frame.access_units().unwrap(),
            vec![
                Bytes::from_static(b"\x00\x00\x00\x01abc"),
                Bytes::from_static(b"\x00\x00\x01def")
            ]
        );
    }

    #[test]
    fn annex_b_finds_mixed_start_codes_in_order() {
        let frame = EncodedVideoFrame::new(
            0,
            VideoCodec::H264,
            Bytes::from_static(b"\x00\x00\x01sps\x00\x00\x00\x01idr"),
            true,
        )
        .unwrap();
        assert_eq!(frame.access_units().unwrap().len(), 2);
    }

    #[test]
    fn avcc_rejects_truncation() {
        let frame = EncodedVideoFrame::new(
            0,
            VideoCodec::H264,
            Bytes::from_static(b"\x00\x00\x00\x04abc"),
            false,
        )
        .unwrap();
        assert!(frame.access_units().is_err());
    }

    #[test]
    fn avcc_keyframe_detection_reads_length_prefixed_nals() {
        let frame = EncodedVideoFrame::new(
            0,
            VideoCodec::H264,
            Bytes::from_static(b"\0\0\0\x02\x65\x80"),
            false,
        )
        .unwrap();
        assert!(frame.keyframe || video_payload_has_keyframe(frame.codec, &frame.payload));
    }

    #[test]
    fn raw_resolution_change_is_tracked_and_idle_does_no_work() {
        let mut gate = OnDemandGate::default();
        assert!(!gate.record_encoded());
        gate.set_subscribers(1);
        assert!(gate.record_encoded());
        assert_eq!(gate.encoded_frames(), 1);
        let mut sizes = ResolutionTracker::default();
        assert!(sizes.observe(Size::new(320, 240)));
        assert!(!sizes.observe(Size::new(320, 240)));
        assert!(sizes.observe(Size::new(640, 480)));
        assert_eq!(sizes.generation(), 2);
    }

    #[test]
    fn converts_supported_sensor_encodings() {
        let data = Bytes::from(vec![128; 320 * 240 * 3]);
        let image = RawImageFrame::new(0, 320, 240, "rgb8", 320 * 3, data).unwrap();
        assert_eq!(image.to_i420().unwrap().size(), Size::new(320, 240));
        let mono = RawImageFrame::new(0, 320, 240, "mono8", 320, Bytes::from(vec![64; 320 * 240]))
            .unwrap();
        assert_eq!(mono.to_i420().unwrap().data().len(), 320 * 240 * 3 / 2);
    }

    #[test]
    fn byte_fields_are_slices_of_the_payload() {
        let payload = Bytes::from_static(&[9, 255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255]);
        let image = decode_raw_image(
            &serde_json::json!({
                "height": 2,
                "width": 2,
                "encoding": "rgb8",
                "step": 6,
                "data": {"offset": 1, "length": 12}
            }),
            &payload,
        )
        .unwrap();
        assert_eq!(image.size(), Size::new(2, 2));
        assert_eq!(image.data, payload[1..]);
        assert_eq!(image.data.as_ptr(), payload[1..].as_ptr());
        assert_eq!(image.to_i420().unwrap().size(), Size::new(2, 2));
        let payload = Bytes::from_static(b"\0\0\x01abcdef");
        let encoded = decode_encoded_video(
            &serde_json::json!({"data": {"length": 6, "offset": 0}, "keyframe": true}),
            &payload,
            VideoCodec::H264,
        )
        .unwrap();
        assert_eq!(encoded.payload, Bytes::from_static(b"\0\0\x01abc"));
        assert_eq!(encoded.payload.as_ptr(), payload.as_ptr());

        let empty = value_bytes(&serde_json::json!({"offset": 9, "length": 0}), &payload);
        assert!(empty.unwrap().is_empty());
        for value in [
            serde_json::json!({"offset": 0, "length": 10}),
            serde_json::json!({"offset": 10, "length": 0}),
            serde_json::json!({"offset": u64::MAX, "length": 1}),
            serde_json::json!({"offset": -1, "length": 1}),
            serde_json::json!({"offset": 0.5, "length": 1}),
            serde_json::json!({"offset": "0", "length": 1}),
            serde_json::json!({"offset": 0}),
            serde_json::json!({"offset": 0, "length": 1, "more": 1}),
            serde_json::json!("AAAB"),
            serde_json::json!([0, 0, 1]),
            serde_json::json!(null),
        ] {
            assert!(value_bytes(&value, &payload).is_err(), "{value}");
        }
    }

    #[test]
    fn parses_ffmpeg_transport_encodings() {
        for (name, codec) in [
            ("h264;yuv420p;bgr8;bgr8", VideoCodec::H264),
            ("libx264", VideoCodec::H264),
            ("hevc_nvenc", VideoCodec::H265),
            ("av1_vaapi", VideoCodec::Av1),
        ] {
            assert_eq!(name.parse::<VideoCodec>().unwrap(), codec);
        }
        assert!("mpeg4;yuv420p".parse::<VideoCodec>().is_err());
    }

    #[test]
    fn length_prefix_that_looks_like_a_start_code_is_reframed() {
        // 0x0000_0165 bytes: the prefix starts with 00 00 01.
        let mut unit = vec![0x65];
        unit.resize(0x165, 0xaa);
        let mut avcc = vec![0, 0, 1, 0x65];
        avcc.extend_from_slice(&unit);
        let avcc = Bytes::from(avcc);
        assert_eq!(
            split_video_units(&avcc).unwrap(),
            vec![Bytes::from(unit.clone())]
        );
        let mut expected = vec![0, 0, 0, 1];
        expected.extend_from_slice(&unit);
        assert_eq!(annex_b(&avcc), expected);
        let annex = Bytes::from_static(b"\0\0\x01\x65\x80");
        assert_eq!(annex_b(&annex), annex);
    }

    #[test]
    fn odd_images_are_cropped_and_yuv_aliases_accepted() {
        for (encoding, bpp) in [("rgb8", 3), ("bgr8", 3), ("rgba8", 4), ("mono8", 1)] {
            let data = Bytes::from(vec![9; 321 * bpp * 241]);
            let image = RawImageFrame::new(0, 321, 241, encoding, 321 * bpp as u32, data).unwrap();
            assert_eq!(image.to_i420().unwrap().size(), Size::new(320, 240));
        }
        for encoding in ["yuv422_yuy2", "yuv422"] {
            let data = Bytes::from(vec![9; 320 * 2 * 241]);
            let image = RawImageFrame::new(0, 320, 241, encoding, 640, data).unwrap();
            assert_eq!(image.to_i420().unwrap().size(), Size::new(320, 240));
            let data = Bytes::from(vec![9; 322 * 2 * 240]);
            assert!(RawImageFrame::new(0, 321, 240, encoding, 644, data).is_err());
        }
    }

    #[test]
    fn audio_remixes_to_the_track_layout() {
        let stereo = AudioPcmFrame::new(0, 48_000, 2, vec![0.0, 1.0, 0.5, 0.5]).unwrap();
        let mono = stereo.remix(1);
        assert_eq!(
            (mono.channels, mono.samples.as_slice()),
            (1, &[0.5, 0.5][..])
        );
        assert_eq!(mono.remix(2).samples, [0.5; 4]);
    }

    #[test]
    fn rejects_resampling_beyond_the_media_budget() {
        let samples = vec![0.0; MAX_MEDIA_BYTES / std::mem::size_of::<f32>() / 2];
        let pcm = AudioPcmFrame::new(0, 8_000, 1, samples).unwrap();
        assert!(pcm.resample(192_000).is_err());
    }

    #[test]
    fn audio_priority_is_reserved() {
        assert_eq!(AudioTrackConfig::new(48_000, 2).unwrap().priority, 100);
        let pcm = AudioPcmFrame::new(0, 44_100, 1, vec![0.0; 441]).unwrap();
        assert_eq!(pcm.resample(48_000).unwrap().sample_rate, 48_000);
        assert!(AudioTrackConfig::new(0, 2).is_err());
    }

    #[test]
    #[ignore = "requires a host hardware encoder or software codec backend"]
    fn hardware_encoder_probe() {
        let mut config = moq_video::encode::Config::new(
            320,
            240,
            FrameRate::new(30, 1).expect("valid frame rate"),
        );
        config.codec = moq_video::encode::Codec::H264;
        let runtime = tokio::runtime::Runtime::new().expect("test runtime");
        runtime
            .block_on(config.probe())
            .expect("H.264 encoder probe should succeed on a smoke-test host");
    }
}
