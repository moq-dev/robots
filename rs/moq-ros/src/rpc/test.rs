use super::*;
use std::time::Duration;
use tokio::time::timeout;

const HASH: &str = "RIHS01_0000000000000000000000000000000000000000000000000000000000000000";

fn lease() -> LeaseSnapshot {
    LeaseSnapshot {
        broadcast_identity: "robot-1".into(),
        lease_epoch: 7,
        grant_id: 0,
        owner: 0,
        rank: 0,
        estop_rank: 0,
        changed_at: 100,
        ttl_ms: 500,
        estop: false,
    }
}
fn frame(kind: RpcKind, value: u8) -> RpcFrame {
    RpcFrame::new(
        kind,
        HASH,
        CausalFence::new("robot-1", 7).unwrap(),
        vec![value],
    )
    .unwrap()
}

#[test]
fn framing_rejects_every_truncation_and_oversize_length() {
    let value = frame(RpcKind::ServiceRequest, 42);
    let mut bytes = value.encode().unwrap();
    assert_eq!(RpcFrame::decode(&bytes).unwrap(), value);
    for i in 0..bytes.len() {
        assert!(RpcFrame::decode(&bytes[..i]).is_err());
    }
    bytes[..4].copy_from_slice(&u32::MAX.to_be_bytes());
    assert_eq!(RpcFrame::decode(&bytes), Err(RpcError::TooLarge));
}

/// `js/ros/test/mrpc.test.ts` holds the browser client to the same frames.
#[test]
fn golden_frames_decode_and_encode_exactly() {
    let golden: serde_json::Value =
        serde_json::from_str(include_str!("../../../../tests/fixtures/ros_rpc/mrpc.json")).unwrap();
    let bytes = |value: &serde_json::Value| {
        let text = value.as_str().unwrap();
        (0..text.len())
            .step_by(2)
            .map(|at| u8::from_str_radix(&text[at..at + 2], 16).unwrap())
            .collect::<Vec<_>>()
    };
    let valid = golden["valid"].as_array().unwrap();
    assert!(!valid.is_empty());
    for case in valid {
        let name = &case["name"];
        let input = bytes(&case["hex"]);
        let frame = RpcFrame::decode(&input).unwrap_or_else(|error| panic!("{name}: {error}"));
        assert_eq!(format!("{:?}", frame.kind), case["kind"], "{name}");
        assert_eq!(frame.type_hash, case["type_hash"], "{name}");
        assert_eq!(
            frame.fence.expected_broadcast_identity, case["identity"],
            "{name}"
        );
        assert_eq!(
            frame.fence.expected_lease_epoch.to_string(),
            case["epoch"],
            "{name}"
        );
        assert_eq!(frame.payload, bytes(&case["payload"]), "{name}");
        let status = frame.status.as_ref().map_or(serde_json::Value::Null, |s| {
            serde_json::json!({
                "code": s.code,
                "message": s.message,
                "lease_epoch": s.lease.as_ref().map(|lease| lease.lease_epoch.to_string()),
                "owner": s.lease.as_ref().map(|lease| lease.owner.to_string()),
            })
        });
        assert_eq!(status, case["status"], "{name}");
        assert_eq!(frame.encode().unwrap(), input, "{name}");
    }
    let invalid = golden["invalid"].as_array().unwrap();
    assert!(!invalid.is_empty());
    for case in invalid {
        assert!(
            RpcFrame::decode(&bytes(&case["hex"])).is_err(),
            "{}",
            case["name"]
        );
    }
}

// Two independent clients connected over loopback TCP/qmux to a shared relay
// origin. Their outgoing origins cannot resolve their own incoming paths.
struct Peer {
    local: moq_net::origin::Producer,
    remote: moq_net::origin::Consumer,
    _connection: moq_tokio::Connection,
    _session: moq_net::Session,
    relay: origin::Producer,
}
async fn connect(server: &mut moq_tokio::Listener, relay: &moq_net::origin::Producer) -> Peer {
    let url: url::Url = format!("tcp://{}", server.tcp_local_addr().unwrap())
        .parse()
        .unwrap();
    let local = moq_tokio::origin::spawn();
    let incoming = moq_tokio::origin::spawn();
    let remote = incoming.consume();
    let client = moq_tokio::connect::Config::default()
        .init(Default::default())
        .unwrap()
        .with_publisher(local.consume().with_hidden(true))
        .with_subscriber(incoming);
    let accept = async {
        server
            .accept()
            .await
            .unwrap()
            .with_publisher(relay)
            .with_subscriber(relay.clone())
            .ok()
            .await
            .unwrap()
    };
    let (session, connection) = tokio::join!(accept, client.connect(url));
    Peer {
        local,
        remote,
        _connection: connection.unwrap(),
        _session: session,
        relay: relay.clone(),
    }
}

async fn peers() -> (Peer, Peer, moq_tokio::Listener) {
    let mut listen = moq_tokio::listen::Config::default();
    listen.tcp.bind = Some("127.0.0.1:0".parse().unwrap());
    let mut server = listen
        .init(Default::default())
        .unwrap()
        .listen()
        .await
        .unwrap();
    let mut config = moq_net::origin::Config::default();
    config.proxy = true;
    let relay = moq_tokio::origin::spawn_config(config);
    let robot = connect(&mut server, &relay).await;
    let client = connect(&mut server, &relay).await;
    (robot, client, server)
}

#[tokio::test]
async fn relay_service_and_action_round_trip() {
    let (robot, client, mut relay) = peers().await;
    let other = connect(&mut relay, &robot.relay).await;
    let other_transport =
        MoqSocketTransport::new(other.local, other.remote, "team/operator").unwrap();
    let srv = service_track_path("", "/reset").unwrap();
    let act = action_track_path("", "/rotate").unwrap();
    let mut server = RpcServer::new(
        robot.local,
        robot.remote,
        FenceGate::new(lease()),
        Arc::new(|req, tx, _| {
            Box::pin(async move {
                assert_eq!(req.operator_id, "team/operator");
                let send = async |kind, value| {
                    tx.send(frame(kind, value))
                        .await
                        .map_err(|_| RpcError::Closed)
                };
                if req.frame.kind == RpcKind::ServiceRequest {
                    return send(RpcKind::ServiceResponse, req.frame.payload[0]).await;
                }
                send(RpcKind::ActionAccepted, 0).await?;
                for sequence in 0..4100 {
                    send(RpcKind::ActionFeedback, sequence as u8).await?;
                }
                send(RpcKind::ActionResult, 3).await
            })
        }),
    )
    .unwrap();
    server
        .update(BTreeSet::from([srv.clone(), act.clone()]))
        .unwrap();
    let transport = MoqSocketTransport::new(client.local, client.remote, "team/operator").unwrap();
    let first = transport
        .dial(&srv, frame(RpcKind::ServiceRequest, 7))
        .unwrap();
    let second = transport
        .dial(&srv, frame(RpcKind::ServiceRequest, 8))
        .unwrap();
    let third = other_transport
        .dial(&srv, frame(RpcKind::ServiceRequest, 9))
        .unwrap();
    let (a, b, c) = tokio::join!(first.single(), second.single(), third.single());
    assert_eq!(c.unwrap(), frame(RpcKind::ServiceResponse, 9));
    assert_eq!(a.unwrap(), frame(RpcKind::ServiceResponse, 7));
    assert_eq!(b.unwrap(), frame(RpcKind::ServiceResponse, 8));
    let mut call = transport.dial(&act, frame(RpcKind::ActionGoal, 1)).unwrap();
    assert_eq!(
        call.next().await.unwrap(),
        Some(frame(RpcKind::ActionAccepted, 0))
    );
    for i in 0..4100 {
        assert_eq!(
            call.next().await.unwrap(),
            Some(frame(RpcKind::ActionFeedback, i as u8))
        );
    }
    assert_eq!(
        call.next().await.unwrap(),
        Some(frame(RpcKind::ActionResult, 3))
    );
    assert_eq!(call.next().await.unwrap(), None);
    assert_eq!(call.next().await.unwrap(), None);
}

#[tokio::test]
async fn relay_action_cancel_disconnect_estop_and_takeover() {
    use crate::rpc::{dispatch::Dispatch, proxy::test::accept_and_check_cancellation};
    use moq_ros_dds::{CatalogAction, CatalogType, open_rtps_participant};
    let (robot, client, _server) = peers().await;
    let domain = crate::test_dds::claim_dds_domain();
    let config = domain.dds_config();
    let dds = open_rtps_participant(&config).unwrap();
    let node = open_rtps_participant(&config).unwrap();
    let result_canonical = moq_ros_dds::ros_schema::canonical_json_with_references_text(
        "demo/action/Rotate_Result",
        "uint8 value\n",
        "",
    );
    let result_hash = moq_ros_rattle::ros_cdr::hash_type_description(&result_canonical).unwrap();
    let action = CatalogAction {
        name: format!("/rotate_{}", std::process::id()),
        goal_type: "demo/action/Rotate_Goal".into(),
        result_type: "demo/action/Rotate_Result".into(),
        feedback_type: "demo/action/Rotate_Feedback".into(),
        goal_hash: HASH.into(),
        result_hash: result_hash.clone(),
        feedback_hash: HASH.into(),
    };
    let result = CatalogType {
        type_name: action.result_type.clone(),
        type_hash: result_hash,
        definition: serde_json::from_str(&result_canonical).unwrap(),
    };
    let act = action_track_path("", &action.name).unwrap();
    let gate = FenceGate::new(lease());
    let dispatch = Dispatch::new(dds);
    let mut server = RpcServer::new(
        robot.local,
        robot.remote,
        gate.clone(),
        dispatch.handler(gate.clone()),
    )
    .unwrap();
    server
        .update(
            dispatch
                .replace(&[], std::slice::from_ref(&action), &[], &[result])
                .unwrap(),
        )
        .unwrap();
    let transport = MoqSocketTransport::new(client.local, client.remote, "pilot").unwrap();
    let node_task = accept_and_check_cancellation(&node, &action);
    let client_task = async {
        for i in 0..7 {
            gate.update(lease());
            let mut goal = frame(RpcKind::ActionGoal, i);
            goal.payload = vec![0, 1, 0, 0, i];
            let mut call = transport.dial(&act, goal).unwrap();
            let accepted = call.next().await.unwrap().unwrap();
            assert_eq!(accepted.kind, RpcKind::ActionAccepted, "{accepted:?}");
            match i {
                0 | 4..=6 => call.cancel(),
                1 => {
                    drop(call);
                    continue;
                }
                2 => gate.update(LeaseSnapshot {
                    estop: true,
                    ..lease()
                }),
                _ => gate.update(LeaseSnapshot {
                    owner: moq_ros_dds::operator_key("human"),
                    rank: 3,
                    lease_epoch: 8,
                    ..lease()
                }),
            }
            let ack = call.next().await.unwrap().unwrap();
            assert_eq!(ack.kind, RpcKind::ActionCancel);
            assert_eq!(
                ack.status.unwrap().code,
                if i >= 4 {
                    RpcStatusCode::Rejected
                } else {
                    RpcStatusCode::Ok
                }
            );
            if i >= 5 {
                // A refusal is not terminal. A safety transition or another
                // user request must reach the still-active goal.
                if i == 5 {
                    gate.update(LeaseSnapshot {
                        estop: true,
                        ..lease()
                    });
                } else {
                    call.cancel();
                }
                let ack = call.next().await.unwrap().unwrap();
                assert_eq!(ack.kind, RpcKind::ActionCancel);
                assert_eq!(ack.status.unwrap().code, RpcStatusCode::Ok);
            }
            let result = call.single().await.unwrap();
            assert_eq!(result.kind, RpcKind::ActionResult);
            assert_eq!(result.payload, [0, 1, 0, 0, 42]);
            let status = result.status.unwrap();
            assert_eq!(
                status.code,
                if i == 4 {
                    RpcStatusCode::Aborted
                } else {
                    RpcStatusCode::Cancelled
                },
                "goal {i}"
            );
            assert_eq!(status.lease, Some(gate.snapshot()));
        }
    };
    timeout(Duration::from_secs(30), async {
        let (_server, ()) = tokio::join!(node_task, client_task);
    })
    .await
    .unwrap();
}

#[test]
fn admissions_reject_duplicates_stale_sessions_rollbacks_and_overflow() {
    let inc = "0123456789abcdef";
    let path = service_track_path("", "/reset").unwrap();
    let track = |t: u64, n: usize| format!("ros-rpc/pilot/robot/{inc}/{t:x}-{n:032x}");
    let mut set = Admissions::default();
    let t = 1000;
    for i in 0..MAX_RPC_ACCEPTED_INCARNATIONS {
        assert_eq!(set.admit(&path, &track(t, i), inc, t), Ok("pilot"));
    }
    assert_eq!(
        set.admit(&path, &track(t, 0), inc, t),
        Err(RpcError::Replay)
    );
    assert_eq!(
        set.admit(&path, &track(t, usize::MAX), inc, t),
        Err(RpcError::Busy)
    );
    let later = t + DIAL_AGE + 1;
    assert_eq!(
        set.admit(&path, &track(t, 0), inc, later),
        Err(RpcError::Replay)
    );
    assert_eq!(set.admit(&path, &track(later, 0), inc, later), Ok("pilot"));
    assert_eq!(
        set.admit(&path, &track(t, 0), inc, t),
        Err(RpcError::Replay)
    );
    assert_eq!(
        set.admit(&path, &track(later, 1), "1111111111111111", later),
        Err(RpcError::Replay)
    );
}

#[test]
fn full_rate_topic_writes_preserve_service_capacity_and_cross_endpoint_replay_protection() {
    let inc = "0123456789abcdef";
    let topic = publish_track_path("", "/joy").unwrap();
    let service = service_track_path("", "/reset").unwrap();
    let mut set = Admissions::default();
    let start = 1000;
    for t in start..=start + 4 * DIAL_AGE {
        // Model a fast client clock at the maximum allowed skew.
        let stamp = t + DIAL_AGE;
        let track = |i: usize| format!("ros-rpc/pilot/robot/{inc}/{stamp:x}-{i:032x}");
        let burst = if t == start { MAX_RPC_CONCURRENCY } else { 0 };
        for i in 0..MAX_RPC_CONCURRENCY + burst {
            assert_eq!(set.admit(&topic, &track(i), inc, t), Ok("pilot"));
        }
        assert_eq!(
            set.admit(&service, &track(0), inc, t),
            Err(RpcError::Replay)
        );
        if t == start + 2 * DIAL_AGE {
            assert_eq!(set.admit(&topic, &track(1000), inc, t), Err(RpcError::Busy));
        }
        assert_eq!(set.admit(&service, &track(1000), inc, t), Ok("pilot"));
        assert_eq!(
            set.admit(&topic, &track(1000), inc, t),
            Err(RpcError::Replay)
        );
        assert!(set.topics <= MAX_TOPIC_DIALS);
    }
}

#[tokio::test]
async fn relay_rejects_old_incarnation_and_replayed_track_before_callback() {
    let (robot, client, _relay) = peers().await;
    let path = service_track_path("", "/reset").unwrap();
    let mut server = RpcServer::new(
        robot.local,
        robot.remote,
        FenceGate::new(lease()),
        Arc::new(|_, _, _| panic!("stale dial reached dispatch")),
    )
    .unwrap();
    server.update(BTreeSet::from([path.clone()])).unwrap();
    let inc = &server.shared.incarnation;
    let scope = client
        .remote
        .scope(format!("{path}/.server/robot"), &Prefixes::all())
        .unwrap();
    let mut announcements = scope.announced();
    assert!(matches!(
        announcements.next().await,
        Some(announce::Event::Present(_))
    ));
    let remote = scope.request(inc.as_str(), None).await.unwrap();
    let replay = name("pilot", inc).unwrap();
    server
        .shared
        .admissions
        .lock()
        .unwrap()
        .admit(&path, &replay, inc, now())
        .unwrap();
    for track in [name("pilot", "obsolete").unwrap(), replay] {
        let result = timeout(Duration::from_secs(5), Reader::subscribe(&remote, &track))
            .await
            .unwrap();
        assert!(result.is_err());
    }
}

#[tokio::test]
async fn relay_all_endpoints_enforce_the_verified_operator_and_fresh_fence() {
    let (robot, client, _relay) = peers().await;
    let gate = FenceGate::new(lease());
    let endpoints = [
        (
            service_track_path("", "/reset").unwrap(),
            RpcKind::ServiceRequest,
        ),
        (
            action_track_path("", "/rotate").unwrap(),
            RpcKind::ActionGoal,
        ),
        (
            publish_track_path("", "/lamp").unwrap(),
            RpcKind::TopicPublish,
        ),
    ];
    let mut server = RpcServer::new(
        robot.local,
        robot.remote,
        gate.clone(),
        Arc::new(|_, _, _| panic!("invalid fence reached dispatch")),
    )
    .unwrap();
    server
        .update(endpoints.iter().map(|(p, _)| p.clone()).collect())
        .unwrap();
    let transport = MoqSocketTransport::new(client.local, client.remote, "pilot").unwrap();
    for (path, kind) in endpoints {
        gate.update(lease());
        let mut request = frame(kind, 1);
        let mut outbound = Outbound::try_from(request.clone()).unwrap();
        request.fence.expected_broadcast_identity.clear();
        assert_eq!(request.encode(), Err(RpcError::InvalidFence));

        // The shared encoder refuses invalid fences. Corrupt a valid identity
        // on the wire to exercise the server's refusal and fresh fence echo.
        let layout = mrpc::decode_frame(&outbound.bytes).unwrap();
        outbound.bytes[layout.identity_start] = 0;
        outbound.fence = request.fence;
        let client = transport.clone();
        let endpoint = path.clone();
        let call = RpcCall::spawn(move |tx, rx| async move {
            client.exchange(endpoint, outbound, tx, rx).await
        });
        let refusal = call.single().await.unwrap();
        assert_eq!(refusal.fence, CausalFence::new("robot-1", 7).unwrap());
        let status = refusal.status.unwrap();
        assert_eq!(status.code, RpcStatusCode::MissingFence);
        assert_eq!(status.lease, Some(lease()));

        for code in [
            RpcStatusCode::StaleFence,
            RpcStatusCode::RobotRestarted,
            RpcStatusCode::EstopActive,
            RpcStatusCode::LeaseHeld,
        ] {
            let mut current = lease();
            let request = frame(kind, 1);
            match code {
                RpcStatusCode::StaleFence => current.lease_epoch += 1,
                RpcStatusCode::RobotRestarted => current.broadcast_identity = "robot-2".into(),
                RpcStatusCode::EstopActive => current.estop = true,
                RpcStatusCode::LeaseHeld => current.owner = moq_ros_dds::operator_key("other"),
                _ => unreachable!(),
            }
            gate.update(current.clone());
            let status = transport
                .dial(&path, request)
                .unwrap()
                .single()
                .await
                .unwrap()
                .status
                .unwrap();
            assert_eq!(status.code, code);
            assert_eq!(status.lease, Some(current));
        }
    }
}

#[tokio::test]
async fn relay_to_rustdds_publish_policy_and_service_errors() {
    use crate::rpc::dispatch::Dispatch;
    use moq_ros_dds::{CatalogService, CatalogTopic, open_rtps_participant, rpc::RpcCdr};
    let (robot, client, _relay) = peers().await;
    let domain = crate::test_dds::claim_dds_domain();
    let config = domain.dds_config();
    let dds = open_rtps_participant(&config).unwrap();
    let listener = open_rtps_participant(&config).unwrap();
    let qos = crate::remote_topic_qos(Some("transient_local"), Some("reliable"), Some(8));
    let topic_name = format!("/rpc_test_lamp_{}", std::process::id());
    let topic = listener
        .create_topic(
            format!("rt{topic_name}"),
            "std_msgs::msg::dds_::Bool_".into(),
            &qos,
            rustdds::TopicKind::NoKey,
        )
        .unwrap();
    let subscriber = listener.create_subscriber(&qos).unwrap();
    let mut reader = subscriber
        .create_datareader_no_key::<Vec<u8>, RpcCdr>(&topic, Some(qos.clone()))
        .unwrap();
    let mut lamp = CatalogTopic {
        name: topic_name,
        type_name: "std_msgs/msg/Bool".into(),
        type_hash: HASH.into(),
        qos_profile: "best_effort|transient_local|8".into(),
        publishable: false,
    };
    // The bridge's own topic reader must not count as an external match.
    let local = CatalogTopic {
        name: format!("{}_local", lamp.name),
        publishable: true,
        ..lamp.clone()
    };
    let local_topic = dds
        .create_topic(
            format!("rt{}", local.name),
            "std_msgs::msg::dds_::Bool_".into(),
            &qos,
            rustdds::TopicKind::NoKey,
        )
        .unwrap();
    let local_sub = dds.create_subscriber(&qos).unwrap();
    let mut local_reader = local_sub
        .create_datareader_no_key::<Vec<u8>, RpcCdr>(&local_topic, Some(qos))
        .unwrap();
    let local_path = publish_track_path("", &local.name).unwrap();
    let service = CatalogService {
        name: "/rpc_no_server".into(),
        request_type: "std_srvs/srv/Empty_Request".into(),
        response_type: "std_srvs/srv/Empty_Response".into(),
        request_hash: HASH.into(),
        response_hash: HASH.into(),
    };
    let missing = service_track_path("", "/removed").unwrap();
    let unavailable = service_track_path("", &service.name).unwrap();
    let path = publish_track_path("", &lamp.name).unwrap();
    let gate = FenceGate::new(LeaseSnapshot {
        owner: moq_ros_dds::operator_key("pilot"),
        ..lease()
    });
    let dispatch = Dispatch::new(dds);
    let mut server = RpcServer::new(
        robot.local,
        robot.remote,
        gate.clone(),
        dispatch.handler(gate),
    )
    .unwrap();
    let mut paths = dispatch
        .replace(
            std::slice::from_ref(&service),
            &[],
            &[lamp.clone(), local.clone()],
            &[],
        )
        .unwrap();
    // A dial admitted before discovery withdrew this name must fail closed.
    paths.insert(missing.clone());
    server.update(paths).unwrap();
    let transport = MoqSocketTransport::new(client.local, client.remote, "pilot").unwrap();
    let status = |path: &str, kind| {
        let mut request = frame(kind, 1);
        request.payload = vec![0, 1, 0, 0, 1];
        let call = transport.dial(path, request).unwrap();
        async move { call.single().await.unwrap().status.unwrap().code }
    };
    assert_eq!(
        status(&missing, RpcKind::ServiceRequest).await,
        RpcStatusCode::UnknownService
    );
    let pending = status(&unavailable, RpcKind::ServiceRequest);
    assert_eq!(
        status(&path, RpcKind::TopicPublish).await,
        RpcStatusCode::TopicNotPublishable
    );
    assert!(reader.take_next_sample().unwrap().is_none());
    lamp.publishable = true;
    dispatch
        .replace(&[service], &[], &[lamp, local], &[])
        .unwrap();
    let only_self = status(&local_path, RpcKind::TopicPublish);
    for invalid in [vec![255; 4], vec![0, 1, 0], vec![0, 1, 0, 1]] {
        let mut request = frame(RpcKind::TopicPublish, 1);
        request.payload = invalid;
        let response = transport
            .dial(&path, request)
            .unwrap()
            .single()
            .await
            .unwrap();
        assert_eq!(response.status.unwrap().code, RpcStatusCode::Malformed);
    }
    assert_eq!(
        status(&path, RpcKind::TopicPublish).await,
        RpcStatusCode::Ok
    );
    assert_eq!(
        status(&unavailable, RpcKind::TopicPublish).await,
        RpcStatusCode::TopicNotPublishable
    );
    assert_eq!(pending.await, RpcStatusCode::Timeout);
    assert_eq!(only_self.await, RpcStatusCode::Timeout);
    assert!(local_reader.take_next_sample().unwrap().is_none());
    assert_eq!(
        reader.take_next_sample().unwrap().unwrap().into_value(),
        // RTPS rounds the one-byte boolean up to a four-byte boundary.
        vec![0, 1, 0, 0, 1, 0, 0, 0]
    );
    assert!(reader.take_next_sample().unwrap().is_none());
}

#[test]
fn oversized_rpc_catalog_preserves_ordinary_topics() {
    use moq_ros_dds::{CatalogDocument, CatalogService, CatalogTopic, SchemaCatalog};
    let mut document = CatalogDocument {
        version: 1,
        clock: None,
        types: vec![],
        topics: vec![CatalogTopic {
            name: "/lamp".into(),
            type_name: "std_msgs/msg/Bool".into(),
            type_hash: HASH.into(),
            publishable: false,
            qos_profile: "reliable".into(),
        }],
        services: vec![
            CatalogService {
                name: "/parameter".into(),
                request_type: "rcl_interfaces/srv/SetParameters_Request".into(),
                response_type: "rcl_interfaces/srv/SetParameters_Response".into(),
                request_hash: HASH.into(),
                response_hash: HASH.into()
            };
            4096
        ],
        actions: vec![],
        cameras: vec![],
        audio: vec![],
        qos_profiles: vec![],
    };
    assert!(document.to_json_bytes().is_err());
    crate::fit_rpc_catalog(&mut document, &SchemaCatalog::new()).unwrap();
    assert!(document.services.is_empty());
    assert_eq!(document.topics.len(), 1);
    document.to_json_bytes().unwrap();
}

#[test]
fn pending_queue_reclaims_resolved_callbacks_then_evicts_oldest() {
    use tokio::sync::oneshot::error::TryRecvError;
    let mut pending = PendingDials::default();
    let mut unresolved: Vec<_> = (0..MAX_RPC_CONCURRENCY)
        .map(|_| pending.reserve())
        .collect();
    unresolved.pop().unwrap().close();
    let mut next = pending.reserve();
    assert_eq!(unresolved[0].try_recv(), Err(TryRecvError::Empty));
    let mut last = pending.reserve();
    assert_eq!(unresolved[0].try_recv(), Err(TryRecvError::Closed));
    assert_eq!(next.try_recv(), Err(TryRecvError::Empty));
    assert_eq!(last.try_recv(), Err(TryRecvError::Empty));
    assert_eq!(pending.0.len(), MAX_RPC_CONCURRENCY);
}

#[tokio::test]
async fn unsupported_action_result_fails_only_its_own_calls() {
    use crate::rpc::dispatch::Dispatch;
    use moq_ros_dds::{CatalogAction, CatalogType, open_rtps_participant};
    let (robot, client, _server) = peers().await;
    let domain = crate::test_dds::claim_dds_domain();
    let dds = open_rtps_participant(&domain.dds_config()).unwrap();
    let wide_canonical = moq_ros_dds::ros_schema::canonical_json_with_references_text(
        "demo/action/Wide_Result",
        "wstring label\n",
        "",
    );
    let wide_hash = moq_ros_rattle::ros_cdr::hash_type_description(&wide_canonical).unwrap();
    let action = CatalogAction {
        name: "/wide".into(),
        goal_type: "demo/action/Wide_Goal".into(),
        result_type: "demo/action/Wide_Result".into(),
        feedback_type: "demo/action/Wide_Feedback".into(),
        goal_hash: HASH.into(),
        result_hash: wide_hash.clone(),
        feedback_hash: HASH.into(),
    };
    let result = CatalogType {
        type_name: action.result_type.clone(),
        type_hash: wide_hash,
        definition: serde_json::from_str(&wide_canonical).unwrap(),
    };
    let gate = FenceGate::new(lease());
    let dispatch = Dispatch::new(dds);
    let mut server = RpcServer::new(
        robot.local,
        robot.remote,
        gate.clone(),
        dispatch.handler(gate),
    )
    .unwrap();
    let paths = dispatch
        .replace(&[], std::slice::from_ref(&action), &[], &[result])
        .unwrap();
    server.update(paths).unwrap();
    let transport = MoqSocketTransport::new(client.local, client.remote, "pilot").unwrap();
    let mut goal = frame(RpcKind::ActionGoal, 1);
    goal.payload = vec![0, 1, 0, 0, 1];
    let path = action_track_path("", &action.name).unwrap();
    let call = transport.dial(&path, goal).unwrap();
    // Without a DDS server, a goal that got past the codec would time out.
    let refused = timeout(Duration::from_secs(10), call.single())
        .await
        .unwrap()
        .unwrap();
    assert_eq!(refused.status.unwrap().code, RpcStatusCode::Malformed);
}

/// Keep the same Dispatch and feedback reader while replacing the ROS server.
/// The second goal outlives its catalog entry.
async fn feedback_after_restart(
    graph: crate::graph::RpcGraph,
    dds_config: Option<&moq_ros_dds::DdsConfig>,
    router: Option<&zenoh::Session>,
) {
    use crate::rpc::{
        dispatch::Dispatch,
        proxy::test::{action, immediate_feedback, move_schemas},
    };
    let (robot, client, _relay) = peers().await;
    let mut action = action();
    let types = move_schemas()
        .catalog_rpc_types_for(std::slice::from_ref(&action.result_type))
        .unwrap();
    action.result_hash = types
        .iter()
        .find(|entry| entry.type_name == action.result_type)
        .unwrap()
        .type_hash
        .clone();
    let path = action_track_path("", &action.name).unwrap();
    let gate = FenceGate::new(lease());
    let dispatch = Dispatch::new(graph.clone());
    let mut server = RpcServer::new(
        robot.local,
        robot.remote,
        gate.clone(),
        dispatch.handler(gate),
    )
    .unwrap();
    server
        .update(
            dispatch
                .replace(&[], std::slice::from_ref(&action), &[], &types)
                .unwrap(),
        )
        .unwrap();
    let transport = MoqSocketTransport::new(client.local, client.remote, "pilot").unwrap();

    // The first burst exceeds the entire configured DDS topic history.
    for (restart, burst) in [(false, 12), (true, 4)] {
        let (finish, wait) = tokio::sync::oneshot::channel();
        let client = async {
            let mut goal = frame(RpcKind::ActionGoal, 0);
            goal.payload = vec![0, 1, 0, 0, 7];
            let mut call = transport.dial(&path, goal).unwrap();
            let accepted = call.next().await.unwrap().unwrap();
            assert_eq!(accepted.kind, RpcKind::ActionAccepted, "{accepted:?}");
            let topic = moq_ros_dds::CatalogTopic {
                name: "/other".into(),
                type_name: "demo/msg/Other".into(),
                type_hash: HASH.into(),
                qos_profile: "reliable".into(),
                publishable: false,
            };
            dispatch
                .replace(&[], std::slice::from_ref(&action), &[topic], &types)
                .unwrap();
            for i in 1..=burst {
                let update = call.next().await.unwrap().unwrap();
                assert_eq!(update.kind, RpcKind::ActionFeedback);
                assert_eq!(update.payload[4], i);
            }
            if restart {
                dispatch.replace(&[], &[], &[], &[]).unwrap();
                finish.send(()).unwrap();
            }
            let result = call.single().await.unwrap();
            assert_eq!(result.kind, RpcKind::ActionResult);
            assert_eq!(result.status, None);
            assert_eq!(result.payload, [0, 1, 0, 0, 42]);
        };
        match &graph {
            crate::graph::RpcGraph::Dds(..) => {
                let node = moq_ros_dds::open_rtps_participant(dds_config.unwrap()).unwrap();
                tokio::join!(
                    immediate_feedback(&node, burst, restart.then_some(wait)),
                    client
                );
            }
            crate::graph::RpcGraph::Zenoh(graph) => {
                let router = router.unwrap();
                let name = format!("{}/_action/feedback", action.name);
                let ty = format!("{}Message", action.feedback_type);
                let hash = &move_schemas().endpoint_hashes()[&ty];
                let wire = "demo::action::dds_::Move_FeedbackMessage_";
                let token = format!(
                    "@ros2_lv/0/{}/0/{}/MP/%/%/native/{}/{wire}/{hash}/::,64:,:,:,,",
                    router.zid(),
                    u8::from(restart) + 1,
                    name.replace('/', "%")
                );
                let gid = xxhash_rust::xxh3::xxh3_128(token.as_bytes()).to_le_bytes();
                let _token = router.liveliness().declare_token(token).await.unwrap();
                let publisher = router
                    .declare_publisher(format!("0{name}/{wire}/{hash}"))
                    .await
                    .unwrap();
                let queryable = router
                    .declare_queryable(format!("0{}/_action/**", action.name))
                    .complete(true)
                    .await
                    .unwrap();
                // Discovery is how up learns that this server is in the catalog.
                while !graph.writers(&name, &ty).contains(&gid) {
                    tokio::task::yield_now().await;
                }
                let node = async {
                    let send = queryable.recv_async().await.unwrap();
                    assert!(send.key_expr().as_str().contains("/send_goal/"));
                    let goal = send.payload().unwrap().to_bytes();
                    let uuid = goal[4..20].try_into().unwrap();
                    for value in 1..=burst {
                        let mut header = i64::from(value).to_le_bytes().to_vec();
                        header.extend(0i64.to_le_bytes());
                        header.push(16);
                        header.extend(gid);
                        publisher
                            .put(action_payload_with_uuid(&[0, 1, 0, 0, value], &uuid).unwrap())
                            .attachment(header)
                            .await
                            .unwrap();
                    }
                    send.reply(
                        send.key_expr(),
                        vec![0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                    )
                    .attachment(send.attachment().unwrap().clone())
                    .await
                    .unwrap();
                    let result = queryable.recv_async().await.unwrap();
                    assert!(result.key_expr().as_str().contains("/get_result/"));
                    assert_eq!(&result.payload().unwrap().to_bytes()[4..20], &uuid);
                    if restart {
                        wait.await.unwrap();
                    }
                    result
                        .reply(result.key_expr(), vec![0, 1, 0, 0, 4, 42])
                        .attachment(result.attachment().unwrap().clone())
                        .await
                        .unwrap();
                };
                tokio::join!(node, client);
            }
        }
    }
}

#[tokio::test]
async fn relay_dds_feedback_after_restart() {
    let domain = crate::test_dds::claim_dds_domain();
    let config = domain.dds_config();
    let dds = moq_ros_dds::open_rtps_participant(&config).unwrap();
    timeout(
        HANDSHAKE,
        feedback_after_restart(dds.into(), Some(&config), None),
    )
    .await
    .unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn relay_zenoh_feedback_after_restart() {
    let config = zenoh::Config::from_json5(
        r#"{mode:"router",listen:{endpoints:["tcp/127.0.0.1:0"]},
            scouting:{multicast:{enabled:false},gossip:{enabled:false}}}"#,
    )
    .unwrap();
    let router = zenoh::open(config).await.unwrap();
    let locator = router.info().locators().await[0].to_string();
    let port = locator.rsplit(':').next().unwrap().parse().unwrap();
    let graph =
        moq_ros_zenoh::Graph::open(0, &crate::rpc::proxy::test::move_schemas(), port, false)
            .await
            .unwrap()
            .unwrap();
    timeout(
        HANDSHAKE,
        feedback_after_restart(crate::graph::RpcGraph::Zenoh(graph), None, Some(&router)),
    )
    .await
    .unwrap();
}

#[test]
fn action_splicing_requires_cdr_le_and_preserves_float_bits() {
    let uuid = [0x3f; 16];
    let mut payload = vec![0, 1, 0, 3];
    for value in [
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::from_bits(0x7ff8000000000001),
    ] {
        payload.extend(value.to_le_bytes());
    }
    let mut full = action_payload_with_uuid(&payload, &uuid).unwrap();
    assert_eq!(strip_action_goal_id(&full).unwrap(), payload);
    for header in [[0, 0], [0, 3], [0, 7], [1, 1]] {
        payload[..2].copy_from_slice(&header);
        full[..2].copy_from_slice(&header);
        let error = RpcError::InvalidFrame("action payload requires CDR_LE");
        assert_eq!(
            action_payload_with_uuid(&payload, &uuid),
            Err(error.clone())
        );
        assert_eq!(strip_action_goal_id(&full), Err(error));
        assert_eq!(parse_action_feedback(&full), None);
    }
}

#[tokio::test]
async fn abrupt_connection_loss_cancels_accepted_goal_before_releasing_permit() {
    use crate::rpc::{
        dispatch::Dispatch,
        proxy::test::{action, move_schemas, observe_disconnect_cancel},
    };
    let (robot, client, _relay) = peers().await;
    let domain = crate::test_dds::claim_dds_domain();
    let config = domain.dds_config();
    let node = moq_ros_dds::open_rtps_participant(&config).unwrap();
    let dispatch = Dispatch::new(moq_ros_dds::open_rtps_participant(&config).unwrap());
    let gate = FenceGate::new(lease());
    let mut server = RpcServer::new(
        robot.local,
        robot.remote,
        gate.clone(),
        dispatch.handler(gate),
    )
    .unwrap();
    let mut action = action();
    let types = move_schemas()
        .catalog_rpc_types_for(std::slice::from_ref(&action.result_type))
        .unwrap();
    action.result_hash = types
        .iter()
        .find(|entry| entry.type_name == action.result_type)
        .unwrap()
        .type_hash
        .clone();
    let path = action_track_path("", &action.name).unwrap();
    let service = moq_ros_dds::CatalogService {
        name: "/during_goal".into(),
        request_type: "demo/srv/Set_Request".into(),
        response_type: "demo/srv/Set_Response".into(),
        request_hash: HASH.into(),
        response_hash: HASH.into(),
    };
    let service_path = service_track_path("", &service.name).unwrap();
    server
        .update(
            dispatch
                .replace(&[service], &[action], &[], &types)
                .unwrap(),
        )
        .unwrap();
    let transport = MoqSocketTransport::new(client.local, client.remote, "pilot").unwrap();
    let run = async {
        let mut goal = frame(RpcKind::ActionGoal, 0);
        goal.payload = vec![0, 1, 0, 0, 7];
        let mut call = transport.dial(&path, goal).unwrap();
        assert_eq!(
            call.next().await.unwrap().unwrap().kind,
            RpcKind::ActionAccepted
        );
        // The single-thread runtime must still dispatch a service while
        // GetResult is pending on this connection.
        let mut request = frame(RpcKind::ServiceRequest, 0);
        request.payload = vec![0, 1, 0, 0, 42, 0, 0, 0];
        let response = transport
            .dial(&service_path, request.clone())
            .unwrap()
            .single()
            .await
            .unwrap();
        assert_eq!(response.kind, RpcKind::ServiceResponse);
        assert_eq!(response.payload, request.payload);
        // Abort the transport with the action handle still alive. No
        // ActionCancel frame or clean half-close can reach the server.
        client
            ._connection
            .abort(moq_net::Error::Stream(StreamError::Cancel));
        call
    };
    let (_call, ()) = timeout(HANDSHAKE, async {
        tokio::join!(
            run,
            observe_disconnect_cancel(&node, &server.shared.permits)
        )
    })
    .await
    .unwrap();
}

#[tokio::test]
async fn shutdown_waits_for_cancellation_even_before_acceptance() {
    use crate::rpc::{
        dispatch::Dispatch,
        proxy::test::{accept_during_shutdown, action, move_schemas},
    };
    let (robot, client, _relay) = peers().await;
    let domain = crate::test_dds::claim_dds_domain();
    let config = domain.dds_config();
    let node = moq_ros_dds::open_rtps_participant(&config).unwrap();
    let dispatch = Dispatch::new(moq_ros_dds::open_rtps_participant(&config).unwrap());
    let gate = FenceGate::new(lease());
    let mut server = RpcServer::new(
        robot.local,
        robot.remote,
        gate.clone(),
        dispatch.handler(gate),
    )
    .unwrap();
    let mut action = action();
    let types = move_schemas()
        .catalog_rpc_types_for(std::slice::from_ref(&action.result_type))
        .unwrap();
    action.result_hash = types
        .iter()
        .find(|entry| entry.type_name == action.result_type)
        .unwrap()
        .type_hash
        .clone();
    let path = action_track_path("", &action.name).unwrap();
    server
        .update(dispatch.replace(&[], &[action], &[], &types).unwrap())
        .unwrap();
    let transport = MoqSocketTransport::new(client.local, client.remote, "pilot").unwrap();
    let (received, wait) = oneshot::channel();
    let ros = accept_during_shutdown(&node, received, server.shared.shutdown.clone());
    let permits = server.shared.permits.clone();
    let run = async {
        let mut goal = frame(RpcKind::ActionGoal, 0);
        goal.payload = vec![0, 1, 0, 0, 7];
        let _call = transport.dial(&path, goal).unwrap();
        wait.await.unwrap();
        server.shutdown().await;
        assert_eq!(permits.available_permits(), MAX_RPC_CONCURRENCY);
    };
    timeout(HANDSHAKE, async { tokio::join!(ros, run) })
        .await
        .unwrap();
}

#[test]
fn lease_snapshots_follow_the_open_schema_and_preserve_integer_tokens() {
    let schema =
        serde_json::from_str(include_str!("../../../../schemas/ros-lease.v1.schema.json")).unwrap();
    let validator = jsonschema::draft202012::new(&schema).unwrap();
    for (valid, records) in [
        (
            true,
            include_str!("../../../../tests/fixtures/ros_lease/valid.jsonl"),
        ),
        (
            false,
            include_str!("../../../../tests/fixtures/ros_lease/invalid.jsonl"),
        ),
    ] {
        for line in records.lines() {
            let value: serde_json::Value = serde_json::from_str(line).unwrap();
            // JSON Schema sees mathematical integers. The wire additionally
            // requires unsigned decimal tokens even when -0 or 1e3 is integral.
            let token_only =
                line.contains("\"lease_epoch\":-0,") || line.contains("\"lease_epoch\":1e3,");
            assert_eq!(validator.is_valid(&value), valid || token_only, "{line}");
            let raw = serde_json::from_str::<LeaseSnapshot>(line);
            assert_eq!(raw.is_ok(), valid, "{line}");
            if let Ok(lease) = raw {
                assert_eq!(lease.changed_at, u64::MAX);
                assert_eq!(
                    serde_json::from_slice::<LeaseSnapshot>(&serde_json::to_vec(&lease).unwrap())
                        .unwrap(),
                    lease
                );
            }
        }
    }
}

#[tokio::test]
async fn live_lease_reads_original_tokens_and_checks_frame_size() {
    let records = include_str!("../../../../tests/fixtures/ros_lease/valid.jsonl");
    let duplicate = records.lines().nth(3).unwrap();
    for (len, valid) in [(4096, true), (65536, true), (65537, false)] {
        let ros = moq_net::broadcast::Info::new().produce();
        let mut track = ros
            .create_track(
                "lease",
                moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO),
            )
            .unwrap();
        let mut reader = crate::LeaseReader::new(&ros.consume()).unwrap();
        let at = moq_net::Timestamp::from_micros(42).unwrap();
        let mut wire = format!(r#"{},"extension":""}}"#, &duplicate[..duplicate.len() - 1]);
        wire.insert_str(wire.len() - 2, &"x".repeat(len - wire.len()));
        track
            .write_frame(moq_net::frame::Frame::new(at, wire.into_bytes()))
            .unwrap();
        let result = reader.snapshot().await;
        if !valid {
            assert!(matches!(result, Err(moq_json::Error::TooLarge(65536))));
            continue;
        }
        let sample = result.unwrap();
        assert_eq!(sample.at, at);
        assert_eq!(sample.value.lease_epoch, 9007199254740992);
        assert_eq!(sample.value.changed_at, u64::MAX);
        let invalid = duplicate.replace("9007199254740992", "-0");
        track
            .write_frame(moq_net::frame::Frame::new(
                moq_net::Timestamp::from_micros(43).unwrap(),
                invalid.into_bytes(),
            ))
            .unwrap();
        assert!(matches!(
            reader.snapshot().await,
            Err(moq_json::Error::Json(_))
        ));
    }
}
