use super::*;

#[tokio::test(flavor = "multi_thread")]
async fn auto_requires_a_zenoh_router_not_just_a_tcp_listener() {
    let schemas = SchemaCatalog::new();
    let listener = tokio::net::TcpListener::bind(("127.0.0.1", 0))
        .await
        .unwrap();
    let port = listener.local_addr().unwrap().port();
    assert!(select(Rmw::Dds, 0, &schemas, port).await.unwrap().is_none());
    let (result, ()) = tokio::join!(select(Rmw::Auto, 0, &schemas, port), async {
        let (socket, _) = listener.accept().await.unwrap();
        drop(socket);
    });
    assert!(result.unwrap().is_none());
    drop(listener);
    assert!(
        select(Rmw::Auto, 0, &schemas, port)
            .await
            .unwrap()
            .is_none()
    );
    assert!(select(Rmw::Zenoh, 0, &schemas, port).await.is_err());
}

#[test]
fn middleware_is_an_up_and_join_option() {
    for cmd in ["up", "join"] {
        let url = "tcp://127.0.0.1:4443";
        for (args, expected) in [
            (vec![], Rmw::Auto),
            (vec!["--rmw", "auto"], Rmw::Auto),
            (vec!["--rmw", "zenoh"], Rmw::Zenoh),
            (vec!["--rmw", "dds"], Rmw::Dds),
        ] {
            let command = parse_args([cmd, url].into_iter().chain(args)).unwrap();
            let (Command::Up { rmw, .. } | Command::Join { rmw, .. }) = command else {
                panic!()
            };
            assert_eq!(rmw, expected);
        }
        assert!(parse_args([cmd, url, "--rmw", "other"]).is_err());
        assert!(parse_args([cmd, url, "--rmw"]).is_err());
    }
}

/// A writer's locators as RTPS sends them, since RustDDS does not name its type.
fn writer(vendor: [u8; 2], unicast: &[i32], multicast: &[i32]) -> rustdds::discovery::WriterProxy {
    use speedy::{Endianness, Readable};
    let mut guid = [7; 16];
    guid[..2].copy_from_slice(&vendor);
    let wire = |kinds: &[i32]| {
        let mut wire = (kinds.len() as u32).to_le_bytes().to_vec();
        for kind in kinds {
            wire.extend(kind.to_le_bytes());
            wire.extend(7400u32.to_le_bytes());
            wire.extend([0; 12].into_iter().chain([192, 0, 2, 1]));
        }
        wire
    };
    let read = |kinds| Vec::read_from_buffer_with_ctx(Endianness::LittleEndian, &wire(kinds));
    rustdds::discovery::WriterProxy::new(
        rustdds::GUID::from_bytes(guid),
        read(multicast).unwrap(),
        read(unicast).unwrap(),
    )
}

#[test]
fn only_fastdds_shared_memory_without_udp_is_reported() {
    const FASTDDS: [u8; 2] = [0x01, 0x0f];
    const CYCLONE: [u8; 2] = [0x01, 0x10];
    // FastDDS 2 and 3.
    for shm in [16, 19] {
        for (unicast, multicast) in [(&[shm][..], &[][..]), (&[], &[shm]), (&[4, shm], &[])] {
            let observation = shared_memory_only(&writer(FASTDDS, unicast, multicast)).unwrap();
            let kinds = observation.locators.iter().map(|locator| locator.kind);
            assert!(kinds.clone().any(|kind| kind == LocatorKind::SharedMemory));
            let mut monitor = DiscoveryMonitor::default();
            assert!(monitor.observe(&observation).is_some());
            assert!(monitor.warned());
        }
        // UDP in either list reaches us, whatever else is offered.
        for udp in [1, 2] {
            assert!(shared_memory_only(&writer(FASTDDS, &[shm, udp], &[])).is_none());
            assert!(shared_memory_only(&writer(FASTDDS, &[shm], &[udp])).is_none());
        }
        // CycloneDDS numbers iceoryx 16 too.
        assert!(shared_memory_only(&writer(CYCLONE, &[shm], &[])).is_none());
    }
    // Invalid, reserved, TCP, raw Ethernet, and nothing are not shared memory.
    for kind in [-1, 0, 4, 8, 0x8000, 0x0200_0000] {
        assert!(shared_memory_only(&writer(FASTDDS, &[kind], &[])).is_none());
        assert_eq!(locator_kind(true, kind), LocatorKind::Unknown);
    }
    assert!(shared_memory_only(&writer(FASTDDS, &[], &[])).is_none());
}
