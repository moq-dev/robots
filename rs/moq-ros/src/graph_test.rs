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
