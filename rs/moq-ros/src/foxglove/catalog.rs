//! Foxglove caches schemas by ID. Keep an ID across DDS discovery updates
//! only while its route and wire contract stay the same.
use super::*;
use moq_ros_dds::{CatalogCamera, CatalogClock, CatalogDocument, CatalogService, CatalogTopic};

#[derive(Clone, Debug, PartialEq)]
pub(super) enum Source {
    Topic(CatalogTopic),
    Video(CatalogCamera, String),
}

impl Source {
    fn name(&self) -> String {
        match self {
            Self::Topic(topic) => topic.name.clone(),
            Self::Video(_, name) => name.clone(),
        }
    }
}

#[derive(Default)]
pub(super) struct Graph {
    next: u32,
    pub clock: Option<CatalogClock>,
    pub channels: HashMap<u32, Source>,
    pub services: HashMap<u32, CatalogService>,
    pub document: Option<CatalogDocument>,
    /// Entries this bridge can't describe, each reported once.
    skipped: HashSet<String>,
}

fn ros2msg(root: &str, refs: &str) -> String {
    let mut text = root.to_owned();
    for reference in refs.split("\n===\n").filter(|s| !s.is_empty()) {
        text.push_str("\n================================================================================\nMSG: ");
        text.push_str(reference);
    }
    text
}

struct Schemas<'a> {
    doc: &'a CatalogDocument,
    verified: HashMap<(&'a str, &'a str), String>,
    remaining: usize,
}

impl Schemas<'_> {
    fn describe(&mut self, name: &str, hash: &str) -> Result<Value> {
        let entry = self
            .doc
            .types
            .iter()
            .find(|entry| entry.type_name == name && entry.type_hash == hash)
            .ok_or_else(|| session_error("missing ROS catalog definition"))?;
        let key = (entry.type_name.as_str(), entry.type_hash.as_str());
        if let std::collections::hash_map::Entry::Vacant(slot) = self.verified.entry(key) {
            let (root, refs) = cli::verified_schema_text(entry, &entry.definition)?;
            slot.insert(ros2msg(&root, &refs));
        }
        self.message(name, &self.verified[&key])
    }

    fn message(&self, name: &str, schema: &str) -> Result<Value> {
        if schema.len() > self.remaining {
            return Err(session_error(
                "expanded Foxglove schemas exceed message limit",
            ));
        }
        Ok(json!({"encoding":"cdr","schemaEncoding":"ros2msg","schemaName":name,"schema":schema}))
    }

    // Many topics can point at a single large type. Charge the expanded
    // wire size before retaining each advertisement in the batch.
    fn charge(&mut self, value: &Value) -> Result<()> {
        self.remaining = self
            .remaining
            .checked_sub(value.to_string().len() + 1)
            .ok_or_else(|| {
                session_error("expanded Foxglove advertisements exceed message limit")
            })?;
        Ok(())
    }
}

impl Graph {
    /// Everything advertised, which decides where a recording starts playing.
    pub fn recording(&self, bridge: &Bridge) -> bag::Sources {
        let mut volatile = std::collections::BTreeSet::new();
        let mut cameras = Vec::new();
        for source in self.channels.values() {
            match source {
                Source::Topic(topic) if latched(topic) => {}
                Source::Topic(topic) => {
                    volatile.insert(crate::topic_track_name(&topic.name));
                }
                Source::Video(camera, _) => cameras.push(camera.clone()),
            }
        }
        bag::Sources {
            ros: bridge.ros.clone(),
            volatile,
            origin: bridge.remote.clone(),
            cameras,
            rendition: None,
        }
    }

    fn allocate(&mut self) -> Result<u32> {
        self.next = self
            .next
            .checked_add(1)
            .ok_or_else(|| session_error("channel IDs exhausted"))?;
        Ok(self.next)
    }

    pub fn update(&mut self, doc: CatalogDocument, write: bool) -> Result<Vec<Message>> {
        let initial = self.document.is_none();
        let mut messages = Vec::new();
        let mut schemas = Schemas {
            doc: &doc,
            verified: HashMap::new(),
            remaining: MAX_CDR,
        };
        let mut names = HashSet::new();
        let mut skipped = HashMap::new();
        let mut channels = Vec::new();
        let mut previous = self
            .channels
            .drain()
            .map(|(id, source)| (source.name(), (id, source)))
            .collect::<HashMap<_, _>>();
        for topic in &doc.topics {
            if !names.insert(topic.name.clone()) {
                return Err(session_error("duplicate Foxglove topic"));
            }
        }
        let videos = doc.cameras.iter().map(|camera| {
            let base = crate::camera_topic_name(camera, false);
            let mut name = base.clone();
            let mut suffix = 1;
            while !names.insert(name.clone()) {
                name = format!("{base}/moq_video_{suffix}");
                suffix += 1;
            }
            Source::Video(camera.clone(), name)
        });
        for source in doc.topics.iter().cloned().map(Source::Topic).chain(videos) {
            let name = source.name();
            if previous
                .get(&name)
                .is_some_and(|(_, old)| old == &source && self.clock == doc.clock)
            {
                if let Some((id, old)) = previous.remove(&name) {
                    self.channels.insert(id, old);
                }
                continue;
            }
            let described = match &source {
                Source::Topic(t) => schemas.describe(&t.type_name, &t.type_hash),
                Source::Video(..) => schemas.message(VIDEO_TYPE, &ros2msg(VIDEO_MSG, VIDEO_REFS)),
            };
            // One unusable type must not hide the rest of the robot.
            let mut channel = match described {
                Ok(channel) => channel,
                Err(error) => {
                    skipped.insert(name, error);
                    continue;
                }
            };
            let id = self.allocate()?;
            channel["id"] = id.into();
            channel["topic"] = name.into();
            schemas.charge(&channel)?;
            channels.push(channel);
            self.channels.insert(id, source);
        }
        if !previous.is_empty() {
            let ids: Vec<_> = previous.values().map(|(id, _)| *id).collect();
            messages.push(text(json!({"op":"unadvertise","channelIds":ids})));
        }
        if initial || !channels.is_empty() {
            messages.push(text(json!({"op":"advertise","channels":channels})));
        }
        if write {
            names.clear();
            let mut services = Vec::new();
            let mut previous = self
                .services
                .drain()
                .map(|(id, s)| (s.name.clone(), (id, s)))
                .collect::<HashMap<_, _>>();
            for service in &doc.services {
                if !names.insert(service.name.clone()) {
                    return Err(session_error("duplicate Foxglove service"));
                }
                if previous
                    .get(&service.name)
                    .is_some_and(|(_, old)| old == service)
                {
                    if let Some((id, old)) = previous.remove(&service.name) {
                        self.services.insert(id, old);
                    }
                    continue;
                }
                let described = schemas
                    .describe(&service.request_type, &service.request_hash)
                    .and_then(|request| {
                        let response =
                            schemas.describe(&service.response_type, &service.response_hash)?;
                        Ok((request, response))
                    });
                let (request, response) = match described {
                    Ok(described) => described,
                    Err(error) => {
                        skipped.insert(format!("{} service", service.name), error);
                        continue;
                    }
                };
                let id = self.allocate()?;
                let advertisement = json!({
                    "id": id, "name":service.name,
                    "type":service.request_type.trim_end_matches("_Request"),
                    "request":request, "response":response,
                });
                schemas.charge(&advertisement)?;
                services.push(advertisement);
                self.services.insert(id, service.clone());
            }
            if !previous.is_empty() {
                let ids: Vec<_> = previous.values().map(|(id, _)| *id).collect();
                messages.push(text(json!({"op":"unadvertiseServices","serviceIds":ids})));
            }
            if initial || !services.is_empty() {
                messages.push(text(json!({"op":"advertiseServices","services":services})));
            }
        }
        for (name, error) in &skipped {
            if !self.skipped.contains(name) {
                messages.push(text(
                    json!({"op":"status","level":1,"message":format!("skipping {name}: {error}")}),
                ));
            }
        }
        self.skipped = skipped.into_keys().collect();
        self.clock = doc.clock;
        self.document = Some(doc);
        Ok(messages)
    }
}
