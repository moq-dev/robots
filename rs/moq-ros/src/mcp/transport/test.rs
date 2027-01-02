use super::*;
use tokio::io::AsyncReadExt;

fn server() -> Arc<Http> {
    let bridge = crate::mcp::test::bridge();
    Arc::new(Http::new(bridge, "[::1]:8766".parse().unwrap()))
}

#[tokio::test(start_paused = true)]
async fn partial_reads_expire_and_return_capacity() {
    let server = server();
    for body in [false, true] {
        let (mut client, socket) = tokio::io::duplex(4096);
        let task = tokio::spawn(connection(server.clone(), socket));
        client
            .write_all(b"POST /mcp HTTP/1.1\r\nHost: [::1]:8766\r\n")
            .await
            .unwrap();
        if body {
            client
                .write_all(b"Content-Type: application/json\r\nContent-Length: 4\r\n\r\n{")
                .await
                .unwrap();
        }
        tokio::task::yield_now().await;
        assert_eq!(server.bodies.available_permits(), LIMIT - usize::from(body));
        tokio::time::advance(READ_TIMEOUT / 2).await;
        client.write_all(b" ").await.unwrap();
        tokio::task::yield_now().await;
        assert!(!task.is_finished());
        tokio::time::advance(READ_TIMEOUT / 2).await;
        tokio::task::yield_now().await;
        assert!(task.is_finished());
        task.await.unwrap();
        let mut response = String::new();
        client.read_to_string(&mut response).await.unwrap();
        if body {
            assert!(response.starts_with("HTTP/1.1 408"), "{response}");
        }
        assert_eq!(server.bodies.available_permits(), LIMIT);
    }
}

#[tokio::test(start_paused = true)]
async fn idle_ttl_and_pressure_protect_active_clients() {
    let server = server();
    let first = server.create().unwrap();
    let second = server.create().unwrap();
    let (goal, call) = {
        let clients = server.sessions.lock();
        let session = &clients[&first].session;
        let other = &clients[&second];
        (
            session.reserve(&session.action_slots).unwrap(),
            other.session.reserve(&other.operations).unwrap(),
        )
    };
    let idle = server.create().unwrap();
    tokio::time::advance(Duration::from_secs(1)).await;
    for _ in 3..LIMIT {
        server.create().unwrap();
    }
    server.create().unwrap();
    assert!(!server.sessions.lock().contains_key(&idle));
    let pins: Vec<_> = server
        .sessions
        .lock()
        .values()
        .map(|c| c.operations.clone().try_acquire_owned().unwrap())
        .collect();
    assert!(server.create().is_err());
    drop(pins);
    tokio::time::advance(crate::MAX_DDS_ACTION_WAIT - Duration::from_secs(1)).await;
    assert_eq!(server.expire(), Instant::now() + Duration::from_secs(1));
    assert_eq!(server.sessions.lock().len(), LIMIT);
    tokio::time::advance(Duration::from_secs(1)).await;
    server.expire();
    assert_eq!(server.sessions.lock().len(), 2);
    drop((call, goal));
    let deadline = Instant::now() + crate::MAX_DDS_ACTION_WAIT;
    assert_eq!(server.expire(), deadline);
    assert_eq!(server.sessions.lock().len(), 2);
    tokio::time::advance(crate::MAX_DDS_ACTION_WAIT).await;
    server.expire();
    assert!(server.sessions.lock().is_empty());
}

#[tokio::test]
async fn authority_must_match_one_allowed_host() {
    let server = server();
    let mut headers = HeaderMap::new();
    headers.insert("host", "localhost:8766".parse().unwrap());
    assert!(server.allowed(&headers, Some("localhost:8766")));
    assert!(!server.allowed(&headers, Some("example.org:8766")));
    assert!(!server.allowed(&headers, Some("[::1]:8766")));
    headers.append("host", "[::1]:8766".parse().unwrap());
    assert!(!server.allowed(&headers, None));
}

#[test]
fn snapshot_limit_includes_envelope_for_both_encodings() {
    for (key, field) in [("content", "data"), ("contents", "blob")] {
        let id = json!("a request id");
        let mut result = json!({key:[{"type":"image",field:""}]});
        let overhead = success(&id, result.clone()).to_string().len();
        result[key][0][field] = json!("x".repeat(rpc::MAX_RPC_FRAME_BYTES - overhead - 1));
        assert!(success(&id, result.clone())["error"].is_null());
        result[key][0][field] = json!("x".repeat(rpc::MAX_RPC_FRAME_BYTES - overhead));
        assert_eq!(
            success(&id, result)["error"]["message"],
            "snapshot reply too large"
        );
    }
}

#[tokio::test(start_paused = true)]
async fn blocked_write_releases_connection_but_idle_sse_survives() {
    let server = server();
    for blocked in [true, false] {
        let session = server.create().unwrap();
        let (mut client, socket) = tokio::io::duplex(if blocked { 32 } else { 4096 });
        let mut connections = JoinSet::new();
        connections.spawn(connection(server.clone(), socket));
        client
            .write_all(
                format!(
                    "GET /mcp HTTP/1.1\r\nHost: [::1]:8766\r\nMcp-Session-Id: {session}\r\n\r\n"
                )
                .as_bytes(),
            )
            .await
            .unwrap();
        // The first bytes establish that the server started writing. A
        // 32-byte pipe cannot contain even the SSE headers.
        let mut start = [0; 12];
        client.read_exact(&mut start).await.unwrap();
        assert_eq!(&start, b"HTTP/1.1 200");
        tokio::task::yield_now().await;
        tokio::time::advance(crate::MAX_DDS_RPC_WAIT).await;
        if !blocked {
            tokio::time::advance(crate::MAX_DDS_RPC_WAIT).await;
            assert!(connections.try_join_next().is_none());
            assert!(server.sessions.lock().contains_key(&session));
            drop(client);
        }
        connections.join_next().await.unwrap().unwrap();
        assert!(connections.is_empty());
        assert!(!server.sessions.lock().contains_key(&session));
    }
}

#[tokio::test(start_paused = true)]
async fn idle_keepalive_connections_are_reclaimed() {
    let server = server();
    let mut connections = JoinSet::new();
    let mut clients = Vec::with_capacity(CONNECTIONS);
    for _ in 0..CONNECTIONS {
        let (mut client, socket) = tokio::io::duplex(4096);
        connections.spawn(connection(server.clone(), socket));
        client
            .write_all(b"OPTIONS /mcp HTTP/1.1\r\nHost: [::1]:8766\r\n\r\n")
            .await
            .unwrap();
        let mut buf = [0u8; 64];
        let n = client.read(&mut buf).await.unwrap();
        assert!(
            std::str::from_utf8(&buf[..n])
                .unwrap()
                .starts_with("HTTP/1.1 204"),
            "unexpected response"
        );
        clients.push(client);
    }
    assert_eq!(connections.len(), CONNECTIONS);
    tokio::time::advance(READ_TIMEOUT + Duration::from_secs(1)).await;
    for _ in 0..CONNECTIONS {
        tokio::time::timeout(Duration::from_secs(1), connections.join_next())
            .await
            .expect("idle keep-alive connections were not reclaimed")
            .unwrap()
            .unwrap();
    }
    assert!(connections.is_empty());
    drop(clients);
}
