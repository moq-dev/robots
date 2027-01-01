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
    /// Whether the message says it is a keyframe, whatever its bitstream holds.
    pub declared_keyframe: bool,
}

/// Cuts ROS encoded video into container frames. `moq-mux` reads the packet
/// boundaries and keyframes, so the bridge parses no bitstream of its own.
pub(crate) struct EncodedVideoSplitter {
    split: Split,
    /// The length prefix of each unit, once the source has sent an out-of-band
    /// codec record. Its samples are then published exactly as they arrive.
    length_size: Option<usize>,
    /// Bytes split since the last completed frame.
    held: usize,
}

enum Split {
    H264(moq_mux::codec::h264::Split),
    H265(moq_mux::codec::h265::Split),
    Av1(moq_mux::codec::av1::Split),
}

impl EncodedVideoSplitter {
    pub fn new(codec: VideoCodec, codec_data: Option<&[u8]>) -> Result<Self, MediaError> {
        let record = codec_data.filter(|data| !is_annex_b(data));
        let (split, length_size) = match codec {
            VideoCodec::H264 => (
                Split::H264(moq_mux::codec::h264::Split::new()),
                record
                    .map(moq_mux::codec::h264::Avcc::parse)
                    .transpose()
                    .map_err(encode_error)?
                    .map(|record| record.length_size),
            ),
            VideoCodec::H265 => (
                Split::H265(moq_mux::codec::h265::Split::new()),
                record
                    .map(moq_mux::codec::h265::Hvcc::parse)
                    .transpose()
                    .map_err(encode_error)?
                    .map(|record| record.length_size),
            ),
            VideoCodec::Av1 => (Split::Av1(moq_mux::codec::av1::Split::new()), None),
        };
        Ok(Self {
            split,
            length_size,
            held: 0,
        })
    }

    pub fn codec(&self) -> VideoCodec {
        match self.split {
            Split::H264(_) => VideoCodec::H264,
            Split::H265(_) => VideoCodec::H265,
            Split::Av1(_) => VideoCodec::Av1,
        }
    }

    /// The container frames one sample completes, each flagged if it is a keyframe.
    pub fn split(
        &mut self,
        sample: &EncodedVideoFrame,
    ) -> Result<Vec<moq_mux::container::Frame>, MediaError> {
        let timestamp = moq_net::Timestamp::from_micros(sample.timestamp_micros)
            .map_err(|error| MediaError::InvalidTimestamp(error.to_string()))?;
        let Some(length_size) = self.length_size else {
            return match self.split {
                Split::Av1(_) => self.decode(&sample.payload, timestamp),
                _ => self.decode(&annex_b(&sample.payload), timestamp),
            };
        };
        let units =
            moq_mux::codec::annexb::from_length_prefixed(&sample.payload, length_size, None)
                .map_err(encode_error)?;
        let keyframe = self
            .decode(&units, timestamp)?
            .iter()
            .any(|frame| frame.keyframe);
        Ok(vec![
            moq_mux::container::Frame::new(timestamp, sample.payload.clone())
                .with_keyframe(keyframe || sample.declared_keyframe),
        ])
    }

    fn decode(
        &mut self,
        payload: &[u8],
        timestamp: moq_net::Timestamp,
    ) -> Result<Vec<moq_mux::container::Frame>, MediaError> {
        macro_rules! split {
            ($split:expr) => {
                $split.decode(payload, timestamp).and_then(|mut frames| {
                    frames.extend($split.flush(timestamp)?);
                    Ok(frames)
                })
            };
        }
        let frames = match &mut self.split {
            Split::H264(split) => split!(split),
            Split::H265(split) => split!(split),
            Split::Av1(split) => split!(split),
        };
        // A splitter keeps what it could not finish. Drop a rejected sample
        // instead of prefixing every later one with it, and do not let samples
        // that never complete a picture pile up.
        self.held = match &frames {
            Ok(frames) if frames.is_empty() => self.held.saturating_add(payload.len()),
            _ => 0,
        };
        if frames.is_err() {
            self.reset();
        } else if self.held > MAX_MEDIA_BYTES {
            self.reset();
            return Err(MediaError::InvalidPayload(
                "encoded video never completes a picture",
            ));
        }
        frames.map_err(encode_error)
    }

    /// Forget any unfinished picture.
    pub fn reset(&mut self) {
        self.held = 0;
        match &mut self.split {
            Split::H264(split) => split.reset(),
            Split::H265(split) => split.reset(),
            Split::Av1(split) => split.reset(),
        }
    }
}

/// A byte-preserving codec importer for ROS encoded video. The importer reads
/// codec metadata, while leaving the encoded access unit untouched and avoiding
/// a local encoder probe.
pub(crate) enum EncodedVideoPublisher {
    H264(moq_mux::codec::h264::Import),
    H265(moq_mux::codec::h265::Import),
    Av1(moq_mux::codec::av1::Import),
}

/// Call the same method on whichever importer is open.
macro_rules! each_import {
    ($publisher:expr, $import:ident => $call:expr) => {
        match $publisher {
            EncodedVideoPublisher::H264($import) => $call,
            EncodedVideoPublisher::H265($import) => $call,
            EncodedVideoPublisher::Av1($import) => $call,
        }
    };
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
                    .map_err(encode_error)?;
                if let Some(codec_data) = codec_data {
                    import.initialize(codec_data).map_err(encode_error)?;
                }
                Ok(Self::H264(import))
            }
            VideoCodec::H265 => {
                let mut import = moq_mux::codec::h265::Import::new(track, catalog.reserve(), hint)
                    .map_err(encode_error)?;
                if let Some(codec_data) = codec_data {
                    import.initialize(codec_data).map_err(encode_error)?;
                }
                Ok(Self::H265(import))
            }
            VideoCodec::Av1 => moq_mux::codec::av1::Import::new(track, catalog.reserve(), hint)
                .map(Self::Av1)
                .map_err(encode_error),
        }
    }

    /// Publish the frames an [`EncodedVideoSplitter`] cut.
    pub fn publish(&mut self, frames: Vec<moq_mux::container::Frame>) -> Result<(), MediaError> {
        each_import!(self, import => import.decode(frames)).map_err(encode_error)
    }

    /// Mark a break after the last viewer left, so the next one starts on a
    /// keyframe instead of joining the stale open group.
    pub fn discontinuity(&mut self) -> Result<(), MediaError> {
        each_import!(self, import => import.discontinuity()).map_err(encode_error)
    }

    /// End the track cleanly and retire its rendition.
    pub fn finish(self) -> Result<(), MediaError> {
        each_import!(self, import => import.finish().map(drop)).map_err(encode_error)
    }
}

fn is_annex_b(data: &[u8]) -> bool {
    data.starts_with(&[0, 0, 1]) || data.starts_with(&[0, 0, 0, 1])
}

/// Annex-B framing of an access unit. Without out-of-band `codec_data`, which
/// the ROS messages do not carry, length-prefixed units have to be reframed.
///
/// Lengths are tried first: a 256-511 byte unit's prefix reads as a start code,
/// while Annex-B practically never tiles exactly as lengths.
fn annex_b(payload: &Bytes) -> Bytes {
    moq_mux::codec::annexb::from_length_prefixed(payload, 4, None)
        .unwrap_or_else(|_| payload.clone())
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
    EncodedVideoFrame::new(timestamp, codec, data, declared_keyframe)
}

impl EncodedVideoFrame {
    pub fn new(
        timestamp_micros: u64,
        codec: VideoCodec,
        payload: Bytes,
        declared_keyframe: bool,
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
            declared_keyframe,
        })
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
    let s16 = match format.to_ascii_lowercase().as_str() {
        "pcm-s16" | "s16" | "pcm16" => true,
        "pcm-f32" | "f32" => false,
        _ => {
            return Err(MediaError::Unsupported(format!(
                "unsupported audio format {format:?}"
            )));
        }
    };
    let samples = match value.get("data") {
        Some(serde_json::Value::Array(values)) => values
            .iter()
            .map(|value| {
                if s16 {
                    let sample = value.as_i64().and_then(|value| i16::try_from(value).ok());
                    sample.map(s16_sample)
                } else {
                    value.as_f64().map(|value| value as f32)
                }
                .ok_or(MediaError::InvalidAudio("PCM sample is not in its format"))
            })
            .collect::<Result<Vec<_>, _>>()?,
        Some(value) => {
            let bytes = value_bytes(value, payload)?;
            if s16 {
                let (samples, []) = bytes.as_chunks::<2>() else {
                    return Err(MediaError::InvalidAudio("PCM s16 data is not aligned"));
                };
                samples
                    .iter()
                    .map(|sample| s16_sample(i16::from_le_bytes(*sample)))
                    .collect()
            } else {
                let (samples, []) = bytes.as_chunks::<4>() else {
                    return Err(MediaError::InvalidAudio("PCM f32 data is not aligned"));
                };
                samples
                    .iter()
                    .map(|sample| f32::from_le_bytes(*sample))
                    .collect()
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

fn s16_sample(sample: i16) -> f32 {
    f32::from(sample) / 32_768.0
}

/// Run CPU-heavy media work off the async executor, so decoding an image cannot
/// stall control tracks or lease ticks. Each media topic awaits its one job
/// before it takes another sample, which bounds the work in flight.
pub(crate) async fn offload<T: Send + 'static>(
    work: impl FnOnce() -> T + Send + 'static,
) -> Result<T, MediaError> {
    tokio::task::spawn_blocking(work)
        .await
        .map_err(|error| MediaError::Encode(format!("media worker failed: {error}")))
}

/// Adapter for raw ROS image topics, encoding one image size on one track.
/// Conversion is demand-gated before any pixel allocation.
pub(crate) struct RawVideoProducer {
    inner: moq_video::encode::Producer,
    size: Size,
}

impl RawVideoProducer {
    pub(crate) async fn new(
        broadcast: &moq_net::broadcast::Producer,
        catalog: moq_mux::catalog::Producer<crate::RosCatalogExt>,
        track: String,
        size: Size,
        framerate: FrameRate,
        codec: moq_video::encode::Codec,
        allocator: moq_net::bandwidth::Allocator,
    ) -> Result<Self, MediaError> {
        let mut config = moq_video::encode::Config::new(size.width, size.height, framerate);
        config.codec = codec;
        let mut options = moq_video::encode::Options::new(config);
        options.track = Some(track);
        options.bandwidth = allocator;
        let inner = moq_video::encode::Producer::new(broadcast, catalog, options)
            .await
            .map_err(encode_error)?;
        Ok(Self { inner, size })
    }

    pub fn demand(&self) -> moq_net::track::Demand {
        self.inner.demand()
    }

    pub fn size(&self) -> Size {
        self.size
    }

    /// Encode one image of [`size`](Self::size), returning `false` without
    /// converting it while nobody watches.
    pub async fn write(&mut self, image: RawImageFrame) -> Result<bool, MediaError> {
        if !self.inner.demand().wanted() {
            return Ok(false);
        }
        let frame = offload(move || image.to_video_frame()).await??;
        self.inner.write(frame).await.map_err(encode_error)?;
        Ok(true)
    }

    /// Release the encoder, end the track cleanly and retire its rendition.
    pub async fn finish(self) -> Result<(), MediaError> {
        self.inner.finish().await.map(drop).map_err(encode_error)
    }
}

/// Adapter for `foxglove_msgs/msg/RawAudio` PCM samples. The underlying
/// producer handles Opus packetization, resampling, and group discontinuities.
pub(crate) struct OpusAudioProducer {
    inner: moq_audio::encode::Producer,
    track: AudioTrackConfig,
    /// Brings a source that changed its format back to the track's.
    converter: Option<PcmConverter>,
    was_watched: bool,
}

impl OpusAudioProducer {
    pub(crate) fn new(
        broadcast: &moq_net::broadcast::Producer,
        catalog: moq_mux::catalog::Producer<crate::RosCatalogExt>,
        track: String,
        config: AudioTrackConfig,
        allocator: moq_net::bandwidth::Allocator,
    ) -> Result<Self, MediaError> {
        let input = config.input()?;
        let mut options = moq_audio::encode::Options::default();
        options.track = Some(track);
        options.config = config.opus_config()?;
        options.bandwidth = allocator;
        // Samples are stamped on the bridge clock, so follow it across gaps.
        options.clock = Some(moq_audio::encode::Clock::Host);
        let inner = moq_audio::encode::Producer::new(broadcast, catalog, input, &options)
            .map_err(encode_error)?;
        Ok(Self {
            inner,
            track: config,
            converter: None,
            was_watched: false,
        })
    }

    /// Resample and encode one PCM frame. This is CPU work, so call it off the
    /// async executor.
    pub fn write(&mut self, frame: AudioPcmFrame) -> Result<bool, MediaError> {
        if !self.inner.demand().wanted() {
            if std::mem::take(&mut self.was_watched) {
                self.converter = None;
                self.inner.discontinuity().map_err(encode_error)?;
            }
            return Ok(false);
        }
        if !self.was_watched {
            self.inner.reanchor();
        }
        let source = AudioTrackConfig::new(frame.sample_rate, frame.channels)?;
        let frame = if source == self.track {
            self.converter = None;
            frame
        } else {
            let converter = match self.converter.take() {
                Some(converter) if converter.source == source => converter,
                _ => PcmConverter::new(source, self.track.clone())?,
            };
            self.converter.insert(converter).convert(frame)?
        };
        // A short frame can sit in the resampler until the next one.
        if !frame.samples.is_empty() {
            self.inner
                .write(&frame.to_moq_frame()?)
                .map_err(encode_error)?;
        }
        self.was_watched = true;
        Ok(true)
    }

    /// Release the encoder, end the track cleanly and retire its rendition.
    pub fn finish(self) -> Result<(), MediaError> {
        self.inner.finish().map(drop).map_err(encode_error)
    }
}

/// Converts contiguous PCM to a track's rate and layout.
struct PcmConverter {
    inner: moq_audio::Converter,
    source: AudioTrackConfig,
    track: AudioTrackConfig,
    /// Sample frames taken and returned, whose difference is still held.
    taken: u64,
    returned: u64,
}

impl PcmConverter {
    fn new(source: AudioTrackConfig, track: AudioTrackConfig) -> Result<Self, MediaError> {
        let inner = moq_audio::Converter::new(
            source.sample_rate,
            source.layout()?,
            track.sample_rate,
            track.layout()?,
        )
        .map_err(encode_error)?;
        Ok(Self {
            inner,
            source,
            track,
            taken: 0,
            returned: 0,
        })
    }

    fn convert(&mut self, frame: AudioPcmFrame) -> Result<AudioPcmFrame, MediaError> {
        let frames = frame.samples.len() / usize::from(self.source.channels);
        let output = frames as u128 * u128::from(self.track.sample_rate)
            / u128::from(self.source.sample_rate)
            * u128::from(self.track.channels);
        if output > (MAX_MEDIA_BYTES / size_of::<f32>()) as u128 {
            return Err(MediaError::InvalidAudio("resampled audio is too large"));
        }
        // What is returned starts with the samples held from earlier frames.
        let micros = |frames: u64, rate: u32| frames as f64 * 1e6 / f64::from(rate);
        let held = micros(self.taken, self.source.sample_rate)
            - micros(self.returned, self.track.sample_rate);
        let samples = self
            .inner
            .process(&frame.samples)
            .map_err(encode_error)?
            .into_owned();
        self.taken += frames as u64;
        self.returned += (samples.len() / usize::from(self.track.channels)) as u64;
        Ok(AudioPcmFrame {
            timestamp_micros: frame.timestamp_micros.saturating_sub(held.max(0.0) as u64),
            sample_rate: self.track.sample_rate,
            channels: self.track.channels,
            samples,
        })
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
        Ok(moq_audio::encode::Input::new(
            self.sample_rate,
            self.layout()?,
        ))
    }

    fn layout(&self) -> Result<AudioLayout, MediaError> {
        match self.channels {
            1 => Ok(AudioLayout::Mono),
            2 => Ok(AudioLayout::Stereo),
            _ => Err(MediaError::Unsupported(
                "Opus bridge supports mono or stereo audio".into(),
            )),
        }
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

fn encode_error(error: impl fmt::Display) -> MediaError {
    MediaError::Encode(error.to_string())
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

    /// Split each payload as one sample, as the live bridge does.
    fn split(
        codec: VideoCodec,
        codec_data: Option<&[u8]>,
        payloads: &[&[u8]],
    ) -> Vec<Result<Vec<moq_mux::container::Frame>, MediaError>> {
        let mut splitter = EncodedVideoSplitter::new(codec, codec_data).unwrap();
        (payloads.iter())
            .map(|payload| {
                let payload = Bytes::copy_from_slice(payload);
                splitter.split(&EncodedVideoFrame::new(7, codec, payload, false).unwrap())
            })
            .collect()
    }

    /// Whether the single picture in `payload` is a keyframe.
    fn is_keyframe(codec: VideoCodec, payload: &[u8]) -> bool {
        let frames = split(codec, None, &[payload]).remove(0).unwrap();
        assert_eq!(frames.len(), 1, "{payload:02x?}");
        assert_eq!(frames[0].payload, payload);
        frames[0].keyframe
    }

    #[test]
    fn keyframes_are_found_in_every_codec() {
        use VideoCodec::{Av1, H264, H265};
        assert!(is_keyframe(H264, b"\0\0\0\x01\x65\x88"));
        assert!(!is_keyframe(H264, b"\0\0\0\x01\x41\x9a"));
        assert!(is_keyframe(H265, b"\0\0\0\x01\x26\x01\x80"));
        assert!(!is_keyframe(H265, b"\0\0\0\x01\x02\x01\x80"));
        assert!(is_keyframe(Av1, b"\x12\0\x32\x01\x10"));
        assert!(!is_keyframe(Av1, b"\x12\0\x32\x01\x30"));
    }

    /// An intra-refresh encoder has no IDR, only a recovery point, and may pack
    /// other messages before it in the same SEI.
    #[test]
    fn a_recovery_point_counts_after_other_sei_messages() {
        let sei = |messages: &[u8]| {
            let nal = [b"\0\0\0\x01\x06", messages, b"\x80"].concat();
            [&nal[..], b"\0\0\0\x01\x41\x9a"].concat()
        };
        let timing: &[u8] = &[1, 2, 0xaa, 0xbb];
        // Five bytes of user data, whose start code is escaped on the wire.
        let user: &[u8] = &[5, 5, 0, 0, 3, 1, 0xcc, 0xdd];
        // 300 bytes, whose size takes the 0xff continuation.
        let long = [&[4, 0xff, 45][..], &[0x55; 300]].concat();
        let recovery: &[u8] = &[6, 1, 0x84];
        for before in [
            &[][..],
            timing,
            user,
            &long,
            &[timing, user, &long].concat(),
        ] {
            let with = sei(&[before, recovery].concat());
            assert!(is_keyframe(VideoCodec::H264, &with), "{before:02x?}");
            if !before.is_empty() {
                assert!(
                    !is_keyframe(VideoCodec::H264, &sei(before)),
                    "{before:02x?}"
                );
            }
        }
        let truncated = sei(&[6, 9, 0x84]);
        assert!(!is_keyframe(VideoCodec::H264, &truncated));
    }

    #[test]
    fn a_rejected_sample_does_not_prefix_the_next() {
        let good = b"\0\0\0\x01\x65\x88";
        let frames = split(VideoCodec::H264, None, &[b"not video", good]);
        assert!(frames[0].is_err());
        assert_eq!(frames[1].as_ref().unwrap()[0].payload, good[..]);
    }

    #[test]
    fn samples_without_a_picture_do_not_pile_up() {
        let mut filler = vec![0xff; MAX_MEDIA_BYTES / 2];
        filler[..5].copy_from_slice(b"\0\0\0\x01\x0c");
        let frames = split(
            VideoCodec::H264,
            None,
            &[&filler, &filler, &filler, b"\0\0\x01\x65\x88"],
        );
        let held = frames
            .iter()
            .map(|frames| frames.as_ref().map(Vec::len).ok());
        assert_eq!(held.collect::<Vec<_>>(), [Some(0), Some(0), None, Some(1)]);
    }

    /// With a codec record, samples are published as they came.
    #[test]
    fn a_codec_record_keeps_length_prefixes() {
        let sps: &[u8] = &[
            0x67, 0x42, 0xc0, 0x1f, 0xda, 0x01, 0x40, 0x16, 0xe8, 0x06, 0xd0, 0xa1, 0x35,
        ];
        let pps: &[u8] = &[0x68, 0xce, 0x06, 0xe2];
        let record = [
            &[1, 0x42, 0xc0, 0x1f, 0xfd, 0xe1, 0, sps.len() as u8][..],
            sps,
            &[1, 0, pps.len() as u8],
            pps,
        ]
        .concat();
        // Two-byte lengths, as the record declares.
        let (key, delta) = (b"\0\x02\x65\x88", b"\0\x02\x41\x9a");
        let frames = split(
            VideoCodec::H264,
            Some(&record),
            &[key, delta, b"\0\x09\x65"],
        );
        for (frames, (payload, keyframe)) in frames.iter().zip([(key, true), (delta, false)]) {
            let frame = &frames.as_ref().unwrap()[0];
            assert_eq!(
                (&frame.payload[..], frame.keyframe),
                (&payload[..], keyframe)
            );
        }
        assert!(frames[2].is_err());
        assert!(EncodedVideoSplitter::new(VideoCodec::H264, Some(&[1, 2])).is_err());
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

    fn raw_audio(format: serde_json::Value, data: serde_json::Value) -> serde_json::Value {
        serde_json::json!({"format": format, "data": data, "number_of_channels": 1})
    }

    #[test]
    fn only_known_audio_formats_are_decoded() {
        let payload = Bytes::from_static(&[0, 0x40, 0, 0xc0]);
        let bytes = serde_json::json!({"offset": 0, "length": 4});
        let decode = |format: &str, data: &serde_json::Value| {
            decode_audio_pcm(&raw_audio(format.into(), data.clone()), &payload)
        };
        for format in ["pcm-s16", "S16", "pcm16"] {
            assert_eq!(decode(format, &bytes).unwrap().samples, [0.5, -0.5]);
            let numbers = serde_json::json!([16_384, -16_384]);
            assert_eq!(decode(format, &numbers).unwrap().samples, [0.5, -0.5]);
            assert!(decode(format, &serde_json::json!([40_000])).is_err());
        }
        for format in ["pcm-f32", "F32"] {
            let expected = f32::from_le_bytes([0, 0x40, 0, 0xc0]);
            assert_eq!(decode(format, &bytes).unwrap().samples, [expected]);
        }
        for format in [
            "", "pcm-s24", "pcm-u8", "pcm-s32", "pcm-f64", "flac", "opus",
        ] {
            for data in [&bytes, &serde_json::json!([0.5])] {
                let result = decode(format, data);
                assert!(
                    matches!(result, Err(MediaError::Unsupported(_))),
                    "{format}: {result:?}"
                );
            }
        }
    }

    /// 200 frames of 10 ms of a sine at `hertz`, converted one by one.
    fn convert_tone(source: (u32, u8), track: (u32, u8), hertz: f32) -> Vec<AudioPcmFrame> {
        let config = |(rate, channels)| AudioTrackConfig::new(rate, channels).unwrap();
        let mut converter = PcmConverter::new(config(source), config(track)).unwrap();
        let (rate, frames) = (source.0 as f32, source.0 / 100);
        (0..200)
            .map(|index| {
                let samples = (index * frames..(index + 1) * frames)
                    .map(|at| (at as f32 / rate * hertz * std::f32::consts::TAU).sin())
                    .flat_map(|sample| std::iter::repeat_n(sample, source.1.into()))
                    .collect();
                let at = 1_000_000 + u64::from(index) * 10_000;
                let frame = AudioPcmFrame::new(at, source.0, source.1, samples).unwrap();
                converter.convert(frame).unwrap()
            })
            .collect()
    }

    /// The converter holds samples between frames, which its timestamps follow.
    #[test]
    fn converted_audio_stays_on_the_clock_it_was_captured_on() {
        for (source, track) in [
            ((44_100, 2), (48_000, 1)),
            ((48_000, 1), (16_000, 2)),
            ((8_000, 1), (192_000, 2)),
            ((48_000, 2), (48_000, 1)),
        ] {
            let mut returned = 0;
            for frame in convert_tone(source, track, 440.0) {
                assert_eq!((frame.sample_rate, frame.channels), track);
                let expected = 1_000_000 + returned * 1_000_000 / u64::from(track.0);
                let drift = frame.timestamp_micros.abs_diff(expected);
                assert!(drift <= 2, "{source:?} {track:?} drifted {drift} us");
                returned += frame.samples.len() as u64 / u64::from(track.1);
            }
            // All two seconds arrive, but for what the filter still holds.
            let missing = u64::from(track.0) * 2 - returned;
            assert!(
                missing <= u64::from(track.0) / 20,
                "{source:?} {track:?}: {missing}"
            );
        }
    }

    /// 10 kHz cannot exist at 16 kHz. Interpolating aliased it to 6 kHz.
    #[test]
    fn converted_audio_is_filtered_before_it_is_decimated() {
        let power = |hertz| {
            let frames = convert_tone((48_000, 1), (16_000, 1), hertz);
            let samples = frames.iter().skip(20).flat_map(|frame| &frame.samples);
            let (sum, count) = samples.fold((0.0, 0), |(sum, n), s| (sum + s * s, n + 1));
            sum / count as f32
        };
        assert!(power(1_000.0) > 0.4);
        assert!(power(10_000.0) < 0.001);
    }

    #[test]
    fn rejects_resampling_beyond_the_media_budget() {
        let samples = vec![0.0; MAX_MEDIA_BYTES / std::mem::size_of::<f32>() / 2];
        let pcm = AudioPcmFrame::new(0, 8_000, 1, samples).unwrap();
        let config = |rate| AudioTrackConfig::new(rate, 1).unwrap();
        let mut converter = PcmConverter::new(config(8_000), config(192_000)).unwrap();
        assert!(converter.convert(pcm).is_err());
    }

    #[test]
    fn audio_priority_is_reserved() {
        assert_eq!(AudioTrackConfig::new(48_000, 2).unwrap().priority, 100);
        assert!(AudioTrackConfig::new(0, 2).is_err());
    }

    /// The only async thread stays free, or the work would never be released.
    #[tokio::test(flavor = "current_thread")]
    async fn offloaded_work_leaves_the_executor_free() {
        let (release, released) = std::sync::mpsc::channel();
        let limit = std::time::Duration::from_secs(10);
        let (result, ()) =
            tokio::join!(offload(move || released.recv_timeout(limit)), async move {
                release.send(()).unwrap()
            });
        assert_eq!(result.unwrap(), Ok(()));
        let panicked: Result<(), _> = offload(|| panic!("expected")).await;
        assert!(panicked.is_err());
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
