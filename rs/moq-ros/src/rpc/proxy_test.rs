use super::*;
use moq_ros_rattle::CompiledSchema;
// A ROS-compatible node in a second participant. Observe each cancellation
// by UUID on the actual DDS CancelGoal request reader before answering it.
pub(in crate::rpc) async fn accept_and_check_cancellation(
    node: &rustdds::DomainParticipant,
    action: &moq_ros_dds::CatalogAction,
) -> (RpcWriter, RpcWriter) {
    async fn receive(reader: &mut RpcReader) -> (rustdds::WriteOptions, Vec<u8>) {
        let mut poll = tokio::time::interval(std::time::Duration::from_millis(2));
        loop {
            if let Some(sample) = reader.take_next_sample().unwrap() {
                let options = rustdds::WriteOptionsBuilder::new()
                    .related_sample_identity(sample.sample_info().sample_identity())
                    .build();
                return (options, sample.into_value());
            }
            poll.tick().await;
        }
    }
    let mut proxy = create_action_proxy(node, action, &action.name).unwrap();
    for i in 0..7 {
        let (reply, goal) = receive(&mut proxy.send_goal_reader).await;
        assert_eq!(goal[20], i);
        let uuid: [u8; 16] = goal[4..20].try_into().unwrap();
        assert_ne!(uuid, [0; 16]);
        proxy
            .send_goal_writer
            .write_with_options(action_accepted_response(), reply)
            .unwrap();
        let (result_reply, result_request) = receive(&mut proxy.get_result_reader).await;
        assert_eq!(&result_request[4..20], &uuid);
        let (reply, cancel) = receive(&mut proxy.cancel_reader).await;
        assert_eq!(cancel[4..20], uuid);
        assert_eq!(&cancel[20..], &[0; 8]);
        proxy
            .cancel_writer
            .write_with_options(
                if i >= 4 {
                    // A zero return code with an empty goals_canceling list
                    // must not acknowledge cancellation of our goal.
                    vec![0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
                } else {
                    action_cancel_response(Some(&uuid))
                },
                reply,
            )
            .unwrap();
        if i >= 5 {
            let (reply, cancel) = receive(&mut proxy.cancel_reader).await;
            assert_eq!(cancel[4..20], uuid);
            proxy
                .cancel_writer
                .write_with_options(action_cancel_response(Some(&uuid)), reply)
                .unwrap();
        }
        let terminal = if i == 4 { 6 } else { 5 };
        proxy
            .get_result_writer
            .write_with_options(vec![0, 1, 0, 0, terminal, 42], result_reply)
            .unwrap();
    }
    // Keep the responder online until the client receives the last reply.
    (proxy.cancel_writer, proxy.get_result_writer)
}

#[test]
fn action_result_response_round_trips_through_full_schema() {
    let codec = ActionResultCodec {
        result: CompiledSchema::new("demo/action/Test_Result", "uint8 value\n", "").unwrap(),
        full: CompiledSchema::new(
            "demo/action/Test_GetResult_Response",
            "int8 status\ndemo/action/Test_Result result\n",
            "demo/action/Test_Result\nuint8 value\n",
        )
        .unwrap(),
    };
    let payload = codec.result.encode("{\"value\":7}").unwrap();
    let response = action_result_response(&payload, &codec, 4).unwrap();
    assert_eq!(
        codec.full.decode(&response).unwrap(),
        "{\"status\":4,\"result\":{\"value\":7}}"
    );
    // A malformed result must not be forwarded as an empty one.
    for malformed in [&[][..], &[0, 1, 0, 0]] {
        let error = action_result_response(malformed, &codec, 4).unwrap_err();
        assert_eq!(error.to_string(), "invalid CDR frame");
    }
}

#[test]
fn joining_mid_goal_only_changes_election_for_new_requests() {
    for lower in [false, true] {
        assert_eq!(RequestRoute::New.yield_to_peer(false, lower), lower);
        assert!(RequestRoute::New.yield_to_peer(true, lower));
        assert!(!RequestRoute::Goal { owned: true }.yield_to_peer(false, lower));
        assert!(RequestRoute::Goal { owned: false }.yield_to_peer(false, lower));
    }
}

#[test]
fn empty_action_results_have_a_default() {
    const EMPTY: &str = "std_msgs/msg/Empty\n";
    for (definition, references, frame, json) in [
        (
            "",
            "",
            &[0, 1, 0, 0, 0, 0, 0, 0][..],
            r#"{"status":6,"result":{}}"#,
        ),
        (
            "std_msgs/msg/Empty result\n",
            EMPTY,
            &[0, 1, 0, 0, 0],
            r#"{"status":6,"result":{"result":{}}}"#,
        ),
    ] {
        let name = "demo/action/Test_Result";
        let types = [moq_ros_dds::CatalogType {
            type_name: name.into(),
            type_hash: String::new(),
            definition: serde_json::from_str(
                &moq_ros_dds::ros_schema::canonical_json_with_references_text(
                    name, definition, references,
                ),
            )
            .unwrap(),
        }];
        let action = moq_ros_dds::CatalogAction {
            name: "/test".into(),
            goal_type: "demo/action/Test_Goal".into(),
            result_type: name.into(),
            feedback_type: "demo/action/Test_Feedback".into(),
            goal_hash: String::new(),
            result_hash: String::new(),
            feedback_hash: String::new(),
        };
        let codec = action_result_codec(&types, &action).unwrap();
        let payload = action_result_default_payload(&types, &action, &codec).unwrap();
        assert_eq!(payload, frame);
        let response = action_result_response(&payload, &codec, 6).unwrap();
        assert_eq!(codec.full.decode(&response).unwrap(), json);
    }
}
