//! The DDS writer of decoded media, bounded by the bytes that RustDDS holds.
//!
//! A reliable RustDDS writer keeps each sample that a reliable reader matched
//! for up to one period of its cleaning timer, even after every reader has
//! acknowledged it and whatever the history depth is. A best-effort reader
//! beside that one never acknowledges, and then the timer only frees what is
//! over `max_samples`. So each frame counts its bytes until RustDDS drops them,
//! a frame that would hold too much is skipped, and a low `max_samples` lets
//! the timer free most of them whoever reads.

use bytes::Bytes;
use moq_ros_dds::RawCdrError;
use rustdds::dds::adapters::no_key::SerializerAdapter;
use rustdds::dds::qos::policy;
use rustdds::dds::result::WriteError;
use rustdds::{RTPSEntity as _, RepresentationIdentifier};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use crate::{CliError, session_error};

/// The period of RustDDS 0.15's cleaning timer, `Writer::cache_cleaning_period`.
const CLEANING_PERIOD: Duration = Duration::from_secs(6);

/// The most bytes that one writer's samples may hold. 1080p `rgba8` at 30 fps
/// fills 1.39 GiB in a cleaning period, so it is never throttled.
const MAX_HELD_BYTES: usize = 1536 * 1024 * 1024;

/// What a writer may always hold, as much as it may add in a second. Best-effort
/// readers stay below it, since RustDDS then keeps only the newest sample.
const MIN_ALLOWANCE: usize = MAX_HELD_BYTES / CLEANING_PERIOD.as_secs() as usize;

/// How many times its history depth a writer may send ahead of the slowest
/// reliable reader, and keep when the timer fires: 8 images, or 512 packets,
/// which are over 10 s of audio or video.
const SAMPLES_PER_DEPTH: i32 = 8;

fn media_qos(history_depth: u16) -> rustdds::QosPolicies {
    let depth = i32::from(history_depth);
    rustdds::QosPolicyBuilder::new()
        // A full send window skips the frame at once, and blocks no other task.
        .reliable(Duration::ZERO.into())
        .durability(policy::Durability::Volatile)
        .history(policy::History::KeepLast { depth })
        .resource_limits(policy::ResourceLimits {
            max_samples: depth * SAMPLES_PER_DEPTH,
            max_instances: 1,
            max_samples_per_instance: depth,
        })
        .build()
}

#[derive(Debug)]
struct Held {
    bytes: usize,
    /// How many frames were admitted so far.
    admitted: u64,
    /// When RustDDS last freed a sample, or had no more than one.
    freed: Instant,
}

/// Counts the bytes of a writer's samples until RustDDS drops them.
#[derive(Clone, Debug)]
struct Budget(Arc<Mutex<Held>>);

impl Budget {
    fn new(now: Instant) -> Self {
        Self(Arc::new(Mutex::new(Held {
            bytes: 0,
            admitted: 0,
            freed: now,
        })))
    }

    fn lock(&self) -> MutexGuard<'_, Held> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Count a frame, or return `None` if it has to be skipped. The allowance
    /// grows until the next cleaning is due, which spaces skipped frames evenly
    /// where a fixed one would stop the video until then.
    fn admit(&self, frame: Vec<u8>, now: Instant) -> Option<MediaFrame> {
        let mut held = self.lock();
        if held.bytes <= frame.len() {
            held.freed = now;
        }
        let elapsed = now
            .saturating_duration_since(held.freed)
            .min(CLEANING_PERIOD);
        let most = (MAX_HELD_BYTES - MIN_ALLOWANCE) as f64;
        let grown = most * elapsed.div_duration_f64(CLEANING_PERIOD);
        let bytes = held.bytes.checked_add(frame.len())?;
        if bytes > MIN_ALLOWANCE + grown as usize {
            return None;
        }
        held.bytes = bytes;
        held.admitted += 1;
        let index = held.admitted;
        drop(held);
        Some(MediaFrame(Bytes::from_owner(Counted {
            frame,
            index,
            budget: self.clone(),
        })))
    }
}

/// The owner of a frame's memory, which outlives every slice that RustDDS has.
struct Counted {
    frame: Vec<u8>,
    index: u64,
    budget: Budget,
}

impl AsRef<[u8]> for Counted {
    fn as_ref(&self) -> &[u8] {
        &self.frame
    }
}

impl Drop for Counted {
    fn drop(&mut self) {
        let mut held = self.budget.lock();
        held.bytes -= self.frame.len();
        // RustDDS frees the oldest samples and keeps the newest, so the newest
        // is only dropped when RustDDS refused it, which frees nothing.
        if self.index != held.admitted {
            held.freed = Instant::now();
        }
    }
}

/// A whole CDR frame, encapsulation header included.
#[derive(Debug)]
struct MediaFrame(Bytes);

/// Hands RustDDS the frame's own memory instead of a copy of it.
#[derive(Debug)]
struct MediaFrameAdapter;

impl SerializerAdapter<MediaFrame> for MediaFrameAdapter {
    type Error = RawCdrError;

    fn output_encoding() -> RepresentationIdentifier {
        RepresentationIdentifier::CDR_LE
    }

    fn to_bytes(frame: &MediaFrame) -> Result<Bytes, RawCdrError> {
        if !frame.0.starts_with(&[0, 1]) || frame.0.len() < 4 {
            return Err(RawCdrError::UnsupportedEncoding);
        }
        Ok(frame.0.slice(4..))
    }
}

pub(crate) struct MediaWriter {
    writer: rustdds::no_key::DataWriter<MediaFrame, MediaFrameAdapter>,
    budget: Budget,
    /// The last frame was skipped, so those that depend on it can't be decoded.
    gap: bool,
}

impl MediaWriter {
    pub(crate) fn new(
        participant: &rustdds::DomainParticipant,
        publisher: &rustdds::Publisher,
        dds_name: String,
        dds_type: String,
        history_depth: u16,
    ) -> Result<Self, CliError> {
        let qos = media_qos(history_depth);
        let topic = participant
            .create_topic(dds_name, dds_type, &qos, rustdds::TopicKind::NoKey)
            .map_err(session_error)?;
        Ok(Self {
            writer: publisher
                .create_datawriter_no_key(&topic, Some(qos))
                .map_err(session_error)?,
            budget: Budget::new(Instant::now()),
            gap: false,
        })
    }

    pub(crate) fn guid(&self) -> rustdds::GUID {
        self.writer.guid()
    }

    /// Write a CDR frame, or return `false` if it was skipped. Behind a skipped
    /// one, the next to be written is a `keyframe`, which depends on no other.
    pub(crate) fn write(&mut self, frame: Vec<u8>, keyframe: bool) -> Result<bool, CliError> {
        if self.gap && !keyframe {
            return Ok(false);
        }
        self.gap = true;
        let Some(frame) = self.budget.admit(frame, Instant::now()) else {
            return Ok(false);
        };
        match self.writer.write(frame, None) {
            Ok(()) => self.gap = false,
            Err(WriteError::WouldBlock { .. }) => {}
            Err(error) => return Err(session_error(error)),
        }
        Ok(!self.gap)
    }
}

#[cfg(test)]
#[path = "media_writer_test.rs"]
mod test;
