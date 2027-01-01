use moq_ros_dds::rpc::{Reader, RequestId, RpcCdr, Writer};
use moq_ros_dds::{DdsConfig, SchemaCatalog, open_rtps_participant};
use rustdds::dds::qos::policy::{Durability, History};
use rustdds::dds::statusevents::DataWriterStatus;
use rustdds::{DomainParticipant, QosPolicies, QosPolicyBuilder, StatusEvented, TopicKind};
use std::collections::BTreeMap;
use std::time::{Duration, Instant};

const HEADER: [u8; 4] = [0, 1, 0, 0];

/// One endpoint pair of a service.
struct Service {
    requests: Reader,
    replies: Writer,
    matched: bool,
}

struct Goal {
    target: i32,
    current: i32,
    reject_next_cancel: bool,
    waiting_for_disarm: bool,
    next: Instant,
    /// A `GoalStatus` of 4 (succeeded), 5 (canceled), or 6 (aborted) once it ended.
    status: Option<u8>,
    waiting: Vec<RequestId>,
}

fn qos(latched: bool) -> QosPolicies {
    let durability = if latched {
        Durability::TransientLocal
    } else {
        Durability::Volatile
    };
    QosPolicyBuilder::new()
        .reliable(Duration::from_millis(100).into())
        .durability(durability)
        .history(History::KeepLast { depth: 16 })
        .build()
}

fn reader(node: &DomainParticipant, topic: String, ty: &str) -> Reader {
    let qos = qos(false);
    let topic = node
        .create_topic(topic, ty.into(), &qos, TopicKind::NoKey)
        .expect("topic");
    node.create_subscriber(&qos)
        .expect("subscriber")
        .create_datareader_no_key::<Vec<u8>, RpcCdr>(&topic, None)
        .expect("reader")
}

fn writer(node: &DomainParticipant, topic: String, ty: &str, latched: bool) -> Writer {
    let qos = qos(latched);
    let topic = node
        .create_topic(topic, ty.into(), &qos, TopicKind::NoKey)
        .expect("topic");
    node.create_publisher(&qos)
        .expect("publisher")
        .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&topic, None)
        .expect("writer")
}

// A volatile writer skips pre-match samples even when it is reliable.
fn has_reader(writer: &Writer, matched: &mut bool) -> bool {
    while let Some(status) = writer.try_recv_status() {
        if let DataWriterStatus::PublicationMatched { current, .. } = status {
            *matched = current.count() > 0;
        }
    }
    *matched
}

impl Service {
    fn new(node: &DomainParticipant, name: &str, ty: &str) -> Self {
        Self {
            requests: reader(node, format!("rq{name}Request"), &format!("{ty}_Request_")),
            replies: writer(
                node,
                format!("rr{name}Reply"),
                &format!("{ty}_Response_"),
                false,
            ),
            matched: false,
        }
    }

    fn request(&mut self) -> Option<(RequestId, Vec<u8>)> {
        // Discovery in the two directions is independent. The bridge can
        // send a request before this writer sees any of its reply readers.
        if !has_reader(&self.replies, &mut self.matched) {
            return None;
        }
        RequestId::from_request(self.requests.take_next_sample().expect("request")?)
    }

    fn reply(&self, id: RequestId, body: &[u8]) {
        let options = rustdds::WriteOptionsBuilder::new()
            .related_sample_identity(id.identity)
            .build();
        let data = id.encapsulate([&HEADER, body].concat()).expect("reply");
        self.replies
            .write_with_options(data, options)
            .expect("reply");
    }
}

fn int(data: &[u8], at: usize) -> i32 {
    i32::from_le_bytes(data[at..at + 4].try_into().expect("int32"))
}

fn result(goal: &Goal, status: u8) -> Vec<u8> {
    [&[status, 0, 0, 0][..], &goal.current.to_le_bytes()].concat()
}

pub fn run(
    domain_id: u32,
    schemas: SchemaCatalog,
    closed: std::sync::mpsc::Receiver<()>,
    mut emit: impl FnMut(serde_json::Value),
) {
    let node = open_rtps_participant(&DdsConfig {
        domain_id,
        localhost_only: true,
        ..Default::default()
    })
    .expect("participant");
    let string = schemas
        .compiled("std_msgs/msg/String")
        .expect("String schema");
    let twist = schemas
        .compiled("geometry_msgs/msg/Twist")
        .expect("Twist schema");
    let cloud = schemas
        .compiled("sensor_msgs/msg/PointCloud2")
        .expect("PointCloud2 schema");
    let string = |text: String| {
        string
            .encode(&serde_json::json!({ "data": text }).to_string())
            .expect("String")
    };

    let chatter = writer(
        &node,
        "rt/chatter".into(),
        "std_msgs::msg::dds_::String_",
        false,
    );
    let state = writer(
        &node,
        "rt/state".into(),
        "std_msgs::msg::dds_::String_",
        true,
    );
    let clouds = writer(
        &node,
        "rt/cloud".into(),
        "sensor_msgs::msg::dds_::PointCloud2_",
        false,
    );
    let mut motion = reader(
        &node,
        "rt/cmd_vel".into(),
        "geometry_msgs::msg::dds_::Twist_",
    );
    let mut arm = Service::new(&node, "/arm", "std_srvs::srv::dds_::SetBool");
    let action = "robot_test::action::dds_::Count";
    let mut send_goal = Service::new(
        &node,
        "/count/_action/send_goal",
        &format!("{action}_SendGoal"),
    );
    let mut get_result = Service::new(
        &node,
        "/count/_action/get_result",
        &format!("{action}_GetResult"),
    );
    let mut cancel_goal = Service::new(
        &node,
        "/count/_action/cancel_goal",
        "action_msgs::srv::dds_::CancelGoal",
    );
    let feedback = writer(
        &node,
        "rt/count/_action/feedback".into(),
        &format!("{action}_FeedbackMessage_"),
        false,
    );
    let mut feedback_matched = false;
    // The bridge only lists an action that has this writer too.
    let _status = writer(
        &node,
        "rt/count/_action/status".into(),
        "action_msgs::msg::dds_::GoalStatusArray_",
        true,
    );
    for value in ["booting", "ready"] {
        state.write(string(value.into()), None).expect("state");
    }

    let mut goals = BTreeMap::<Vec<u8>, Goal>::new();
    let mut count = 0u32;
    let mut next = Instant::now();
    emit(serde_json::json!({ "ready": true }));
    while matches!(closed.try_recv(), Err(std::sync::mpsc::TryRecvError::Empty)) {
        if Instant::now() >= next {
            next += Duration::from_millis(50);
            count += 1;
            chatter
                .write(string(format!("hello {count}")), None)
                .expect("chatter");
            // Two points of x, y, z, whose bytes the test checks one by one.
            let points: Vec<u8> = (0..24).collect();
            let field = |name: &str, offset: u32| serde_json::json!({ "name": name, "offset": offset, "datatype": 7, "count": 1 });
            let message = serde_json::json!({
                "header": { "stamp": { "sec": count, "nanosec": 0 }, "frame_id": "lidar" },
                "height": 1, "width": 2,
                "fields": [field("x", 0), field("y", 4), field("z", 8)],
                "is_bigendian": false, "point_step": 12, "row_step": 24,
                "data": points, "is_dense": true,
            });
            clouds
                .write(
                    cloud.encode(&message.to_string()).expect("PointCloud2"),
                    None,
                )
                .expect("cloud");
        }

        while let Some(sample) = motion.take_next_sample().expect("cmd_vel") {
            let value = twist.decode(&sample.into_value()).expect("Twist");
            emit(
                serde_json::json!({"cmd_vel":serde_json::from_str::<serde_json::Value>(&value).expect("Twist JSON")}),
            );
        }

        while let Some((id, data)) = arm.request() {
            let armed = data[4] != 0;
            emit(serde_json::json!({ "arm": armed }));
            if !armed {
                for goal in goals.values_mut().filter(|g| g.waiting_for_disarm) {
                    goal.status = Some(5);
                    goal.waiting_for_disarm = false;
                }
            }
            let message: &[u8] = if armed { b"armed\0" } else { b"safe\0" };
            let length = u32::try_from(message.len()).expect("length").to_le_bytes();
            arm.reply(id, &[&[1, 0, 0, 0], &length, message].concat());
        }

        while let Some((id, data)) = send_goal.request() {
            let target = int(&data, 20);
            emit(serde_json::json!({ "goal": target }));
            send_goal.reply(id, &[&[u8::from(target != 0)][..], &[0; 11]].concat());
            if target != 0 {
                goals.insert(
                    data[4..20].to_vec(),
                    Goal {
                        target,
                        current: 0,
                        reject_next_cancel: target == i32::MAX,
                        waiting_for_disarm: false,
                        next: Instant::now(),
                        status: None,
                        waiting: Vec::new(),
                    },
                );
            }
        }
        while let Some((id, data)) = get_result.request() {
            let Some(goal) = goals.get_mut(&data[4..20]) else {
                get_result.reply(id, &[0; 8]);
                continue;
            };
            match goal.status {
                Some(status) => get_result.reply(id, &result(goal, status)),
                None => goal.waiting.push(id),
            }
        }
        while let Some((id, data)) = cancel_goal.request() {
            let uuid = &data[4..20];
            let found = goals.get_mut(uuid).filter(|goal| goal.status.is_none());
            let Some(goal) = found else {
                cancel_goal.reply(id, &[2, 0, 0, 0, 0, 0, 0, 0]);
                continue;
            };
            emit(serde_json::json!({ "cancel": goal.target }));
            if std::mem::take(&mut goal.reject_next_cancel) {
                cancel_goal.reply(id, &[1, 0, 0, 0, 0, 0, 0, 0]);
                continue;
            }
            if goal.target == i32::MAX {
                goal.waiting_for_disarm = true;
            } else {
                goal.status = Some(5);
            }
            cancel_goal.reply(id, &[&[0, 0, 0, 0, 1, 0, 0, 0][..], uuid, &[0; 8]].concat());
        }
        // SendGoal can succeed before discovery of the separate feedback reader.
        let ready = has_reader(&feedback, &mut feedback_matched);
        for (uuid, goal) in &mut goals {
            if ready && goal.status.is_none() && Instant::now() >= goal.next {
                goal.next += Duration::from_millis(20);
                goal.current += 1;
                let mut message = [&HEADER, &uuid[..], &goal.current.to_le_bytes()].concat();
                if goal.target == i32::MAX {
                    message.truncate(HEADER.len() + uuid.len());
                }
                feedback.write(message, None).expect("feedback");
                if goal.target < 0 {
                    goal.status = Some(6);
                } else if goal.current == goal.target {
                    goal.status = Some(4);
                }
            }
            if let Some(status) = goal.status {
                for id in std::mem::take(&mut goal.waiting) {
                    get_result.reply(id, &result(goal, status));
                }
            }
        }
        std::thread::sleep(Duration::from_millis(2));
    }
}
