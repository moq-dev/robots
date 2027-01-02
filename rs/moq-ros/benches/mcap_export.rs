use bytes::Bytes;
use hang::catalog::{Catalog, Container, VideoCodec, VideoConfig};
use moq_net::{Timescale, Timestamp, frame::Frame, origin, track};
use moq_ros::{McapExport, export_origin};
use moq_ros_dds::{CatalogCamera, CatalogClock, CatalogDocument, CatalogTopic, SchemaCatalog};
use serde::{Deserialize, Serialize};
use std::{
    collections::VecDeque,
    fs,
    net::SocketAddr,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use swole::{bench, black_box};
use tempfile::TempDir;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};

const ISSUE99_SAMPLES: u32 = 100_002;
const ISSUE99_PAYLOAD_LEN: usize = 384;
const ISSUE99_BYTES: usize = ISSUE99_SAMPLES as usize * ISSUE99_PAYLOAD_LEN;

const BDP_TRACKS: usize = 16;
const BDP_FRAMES_PER_TRACK: usize = 4;
const BDP_FRAME_BYTES: usize = 128 * 1024;
const BDP_TOTAL_BYTES: usize = BDP_TRACKS * BDP_FRAMES_PER_TRACK * BDP_FRAME_BYTES;
const BDP_ONE_WAY_DELAY: Duration = Duration::from_millis(30); // 60 ms RTT

const CAMERA_COUNT: usize = 4;
const CAMERA_FRAMES: usize = 150;
const CAMERA_FRAME_BYTES: usize = 32 * 1024;
const CAMERA_TOTAL_BYTES: usize = CAMERA_COUNT * CAMERA_FRAMES * CAMERA_FRAME_BYTES;

#[derive(Clone, Debug, Default, Deserialize, Eq, PartialEq, Serialize)]
struct RosMediaMetadata {
    frame_id: String,
}

#[derive(Clone, Debug, Default, Deserialize, Eq, PartialEq, Serialize)]
struct RosCatalogExt {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    ros: Option<RosMediaMetadata>,
}

fn pseudo_bytes(seed: u64, size: usize) -> Vec<u8> {
    let mut state = seed | 1;
    let mut out = Vec::with_capacity(size);
    while out.len() < size {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        let word = state.to_le_bytes();
        let take = (size - out.len()).min(word.len());
        out.extend_from_slice(&word[..take]);
    }
    out
}

/// Generates semi-compressible telemetry payloads resembling ROS 2 CDR frames
/// (timestamps, repeated headers, floats, and varying sensor readings).
fn telemetry_payloads() -> Vec<[u8; ISSUE99_PAYLOAD_LEN]> {
    let mut base = [0u8; ISSUE99_PAYLOAD_LEN];
    // CDR little-endian header + static frame_id prefix.
    base[0..4].copy_from_slice(&[0, 1, 0, 0]);
    base[8..24].copy_from_slice(b"base_link_odom\0\0");
    let pattern = pseudo_bytes(0x9e37_79b9_7f4a_7c15, 256);
    let mut payloads = Vec::with_capacity(256);
    for variant in 0..256u32 {
        let mut buf = base;
        buf[24..152].copy_from_slice(&pattern[..128]);
        for (idx, chunk) in buf[152..].as_chunks_mut::<8>().0.iter_mut().enumerate() {
            let v = (u64::from(variant)
                .wrapping_mul(0x517c_c1b7_2722_0a95)
                .wrapping_add(idx as u64))
            .rotate_left(13);
            *chunk = v.to_le_bytes();
        }
        payloads.push(buf);
    }
    payloads
}

struct ExportRun<'a> {
    dir: TempDir,
    telemetry: &'a [[u8; ISSUE99_PAYLOAD_LEN]],
}

fn setup_telemetry() -> Vec<[u8; ISSUE99_PAYLOAD_LEN]> {
    telemetry_payloads()
}

fn prepare_export<'a>(telemetry: &'a Vec<[u8; ISSUE99_PAYLOAD_LEN]>) -> ExportRun<'a> {
    ExportRun {
        dir: tempfile::tempdir().expect("tempdir"),
        telemetry: telemetry.as_slice(),
    }
}

fn run_issue99_export(dir: &std::path::Path, zstd: bool, verify: bool) -> u64 {
    let out = dir.join("incident.mcap");
    let scratch = dir.join("scratch");
    fs::create_dir(&scratch).expect("scratch dir");
    let mut export = McapExport::new(dir, &scratch, zstd).expect("McapExport::new");
    let schema = export
        .ros("std_msgs/msg/UInt32", "uint32 data", "")
        .expect("ros schema");
    let channels = [
        export.channel("/left", schema).expect("/left"),
        export.channel("/right", schema).expect("/right"),
    ];
    let mut payload = [0u8; ISSUE99_PAYLOAD_LEN];
    for i in 0..ISSUE99_SAMPLES {
        let ns = 1_000_000 - u64::from(i % 251);
        let channel = channels[(i % 2) as usize];
        payload[..4].copy_from_slice(&i.to_le_bytes());
        export
            .message(channel, ns, &payload)
            .expect("export.message");
    }
    export.finish(&out).expect("export.finish");
    if verify {
        let bytes = fs::read(&out).expect("read mcap");
        let mut count = 0u64;
        for message in mcap::MessageStream::new(&bytes).expect("MessageStream") {
            let msg = message.expect("mcap message");
            count += msg.data.len() as u64;
        }
        count
    } else {
        fs::metadata(&out).expect("metadata").len()
    }
}

#[bench(setup = setup_telemetry, each = prepare_export, bytes = ISSUE99_BYTES)]
fn mcap_export_zstd(run: &mut ExportRun<'_>) -> u64 {
    run_issue99_export(black_box(run.dir.path()), true, false)
}

#[bench(setup = setup_telemetry, each = prepare_export, bytes = ISSUE99_BYTES)]
fn mcap_export_plain(run: &mut ExportRun<'_>) -> u64 {
    run_issue99_export(black_box(run.dir.path()), false, false)
}

#[bench(setup = setup_telemetry, each = prepare_export, bytes = ISSUE99_BYTES)]
fn mcap_export_zstd_verified(run: &mut ExportRun<'_>) -> u64 {
    run_issue99_export(black_box(run.dir.path()), true, true)
}

#[bench(setup = setup_telemetry, each = prepare_export, bytes = ISSUE99_BYTES)]
fn mcap_export_zstd_telemetry(run: &mut ExportRun<'_>) -> u64 {
    let dir = run.dir.path();
    let out = dir.join("telemetry.mcap");
    let scratch = dir.join("scratch");
    fs::create_dir(&scratch).expect("scratch dir");
    let mut export = McapExport::new(dir, &scratch, true).expect("McapExport::new");
    let schema = export
        .ros("std_msgs/msg/UInt32", "uint32 data", "")
        .expect("ros schema");
    let channels = [
        export.channel("/odom", schema).expect("/odom"),
        export.channel("/imu", schema).expect("/imu"),
    ];
    for i in 0..ISSUE99_SAMPLES {
        let ns = 1_000_000 - u64::from(i % 251);
        let channel = channels[(i % 2) as usize];
        let mut payload = run.telemetry[(i as usize) & 255];
        payload[4..8].copy_from_slice(&i.to_le_bytes());
        export
            .message(channel, ns, &payload)
            .expect("export.message");
    }
    export.finish(&out).expect("export.finish");
    fs::metadata(&out).expect("metadata").len()
}

fn spawn_delay_proxy(
    rt: &tokio::runtime::Runtime,
    upstream: SocketAddr,
    one_way: Duration,
) -> (SocketAddr, tokio::task::JoinHandle<()>) {
    let listener = rt
        .block_on(TcpListener::bind("127.0.0.1:0"))
        .expect("bind proxy");
    let addr = listener.local_addr().expect("proxy local_addr");
    let handle = rt.spawn(async move {
        while let Ok((client, _)) = listener.accept().await {
            let _ = client.set_nodelay(true);
            let Ok(server) = TcpStream::connect(upstream).await else {
                continue;
            };
            let _ = server.set_nodelay(true);
            let (cr, cw) = client.into_split();
            let (sr, sw) = server.into_split();
            tokio::spawn(delay_pipe(cr, sw, one_way));
            tokio::spawn(delay_pipe(sr, cw, one_way));
        }
    });
    (addr, handle)
}

async fn delay_pipe(
    mut reader: tokio::net::tcp::OwnedReadHalf,
    mut writer: tokio::net::tcp::OwnedWriteHalf,
    delay: Duration,
) {
    let (tx, mut rx) = tokio::sync::mpsc::channel::<(Instant, Vec<u8>)>(256);
    let forward = tokio::spawn(async move {
        let mut queue: VecDeque<(Instant, Vec<u8>)> = VecDeque::new();
        loop {
            if let Some((due, _)) = queue.front() {
                let sleep = tokio::time::sleep_until((*due).into());
                tokio::pin!(sleep);
                tokio::select! {
                    biased;
                    () = &mut sleep => {
                        let (_, chunk) = queue.pop_front().unwrap();
                        if writer.write_all(&chunk).await.is_err() {
                            return;
                        }
                    }
                    item = rx.recv() => match item {
                        Some(entry) => queue.push_back(entry),
                        None => break,
                    }
                }
            } else {
                match rx.recv().await {
                    Some(entry) => queue.push_back(entry),
                    None => break,
                }
            }
        }
        while let Some((due, chunk)) = queue.pop_front() {
            tokio::time::sleep_until(due.into()).await;
            if writer.write_all(&chunk).await.is_err() {
                return;
            }
        }
    });
    let mut buf = vec![0u8; 64 * 1024];
    loop {
        match reader.read(&mut buf).await {
            Ok(0) | Err(_) => break,
            Ok(n) => {
                if tx
                    .send((Instant::now() + delay, buf[..n].to_vec()))
                    .await
                    .is_err()
                {
                    break;
                }
            }
        }
    }
    drop(tx);
    let _ = forward.await;
}

struct HighBdpSetup {
    rt: tokio::runtime::Runtime,
    proxy_url: url::Url,
    _server_task: tokio::task::JoinHandle<()>,
    _proxy_task: tokio::task::JoinHandle<()>,
    _origin: origin::Producer,
    _routes: Vec<origin::Route>,
    _tracks: Vec<track::Finished>,
}

fn build_catalog_bytes(topics: &[String], cameras: Vec<CatalogCamera>, origin_us: u64) -> Bytes {
    let mut schemas = SchemaCatalog::new();
    schemas
        .insert_msg("std_msgs/msg/UInt8MultiArray", "uint8[] data\n")
        .expect("insert msg");
    let types = if topics.is_empty() {
        vec![]
    } else {
        schemas
            .catalog_types_for(["std_msgs/msg/UInt8MultiArray"])
            .expect("catalog_types_for")
    };
    let hash = types
        .first()
        .map(|ty| ty.type_hash.clone())
        .unwrap_or_default();
    let doc = CatalogDocument {
        version: 1,
        clock: Some(CatalogClock {
            unix_origin_us: origin_us,
        }),
        types,
        topics: topics
            .iter()
            .map(|name| CatalogTopic {
                name: name.clone(),
                type_name: "std_msgs/msg/UInt8MultiArray".into(),
                type_hash: hash.clone(),
                qos_profile: "reliable/volatile".into(),
                publishable: false,
            })
            .collect(),
        services: vec![],
        actions: vec![],
        cameras,
        audio: vec![],
        qos_profiles: vec!["reliable/volatile".into()],
    };
    Bytes::from(doc.to_json_bytes().expect("encode catalog"))
}

fn lease_snapshot_bytes() -> Vec<u8> {
    serde_json::to_vec(&serde_json::json!({
        "broadcast_identity": "bench-robot",
        "lease_epoch": 1,
        "owner": 0,
        "rank": 0,
        "estop": false,
        "estop_rank": 0,
        "changed_at": 1,
        "ttl_ms": 2000
    }))
    .expect("encode lease")
}

fn setup_high_bdp() -> HighBdpSetup {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(4)
        .enable_all()
        .build()
        .expect("tokio runtime");

    let origin = rt.block_on(async { moq_tokio::origin::spawn() });
    let route = origin.route("ros", Default::default()).expect("ros route");
    let broadcast = route.broadcast();

    let now_us = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("unix clock")
        .as_micros() as u64;
    let origin_us = now_us.saturating_sub(10_000_000);

    let topic_names: Vec<String> = (0..BDP_TRACKS).map(|i| format!("/sensor_{i:02}")).collect();
    let catalog_bytes = build_catalog_bytes(&topic_names, vec![], origin_us);

    let info = track::Info::default()
        .with_timescale(Timescale::MICRO)
        .with_max_age(None);
    let mut finished = Vec::new();

    let mut catalog_track = broadcast
        .create_track("catalog", info.clone())
        .expect("catalog");
    catalog_track
        .write_frame(Frame::new(
            Timestamp::from_micros(1).unwrap(),
            catalog_bytes,
        ))
        .expect("write catalog");
    finished.push(catalog_track.finish().expect("finish catalog"));

    let mut lease_track = broadcast
        .create_track("lease", info.clone())
        .expect("lease");
    lease_track
        .write_frame(Frame::new(
            Timestamp::from_micros(1).unwrap(),
            lease_snapshot_bytes(),
        ))
        .expect("write lease");
    finished.push(lease_track.finish().expect("finish lease"));

    let mut base_payload = pseudo_bytes(0xfeed_face_cafe_babe, BDP_FRAME_BYTES);
    base_payload[0..4].copy_from_slice(&[0, 1, 0, 0]);
    let base_bytes = Bytes::from(base_payload);

    for (t_idx, name) in topic_names.iter().enumerate() {
        let full = moq_ros_dds::ros_bridge::track_path(b"", name.as_bytes());
        let track_name = full.strip_prefix("ros/").expect("ros/ prefix");
        let mut tr = broadcast
            .create_track(track_name, info.clone())
            .expect("create topic track");
        for f_idx in 0..BDP_FRAMES_PER_TRACK {
            let ts_us = 1_000_000 + (f_idx as u64) * 50_000 + (t_idx as u64) * 100;
            tr.write_frame(Frame::new(
                Timestamp::from_micros(ts_us).unwrap(),
                base_bytes.clone(),
            ))
            .expect("write frame");
        }
        finished.push(tr.finish().expect("finish topic"));
    }
    route.announce().expect("announce ros");

    let mut listen_cfg = moq_tokio::listen::Config::default();
    listen_cfg.tcp.bind = Some("127.0.0.1:0".parse().unwrap());
    let mut server_cfg = moq_tokio::server::Config::default();
    server_cfg.listen = listen_cfg;
    let (server_addr, server_task) = rt.block_on(async {
        let server = server_cfg.init().expect("init server");
        let mut listener = server.listen().await.expect("listen");
        let addr = listener.tcp_local_addr().expect("tcp_local_addr");
        let publish = origin.consume();
        let task = tokio::spawn(async move {
            while let Ok(request) = listener.accept().await {
                let publish = publish.clone();
                tokio::spawn(async move {
                    if let Ok(session) = request.with_publisher(publish).ok().await {
                        let _ = session.closed().await;
                    }
                });
            }
        });
        (addr, task)
    });

    let (proxy_addr, proxy_task) = spawn_delay_proxy(&rt, server_addr, BDP_ONE_WAY_DELAY);
    let proxy_url = url::Url::parse(&format!("tcp://{proxy_addr}")).expect("proxy url");

    HighBdpSetup {
        rt,
        proxy_url,
        _server_task: server_task,
        _proxy_task: proxy_task,
        _origin: origin,
        _routes: vec![route],
        _tracks: finished,
    }
}

struct HighBdpRun<'a> {
    setup: &'a HighBdpSetup,
    dir: TempDir,
}

fn prepare_high_bdp<'a>(setup: &'a HighBdpSetup) -> HighBdpRun<'a> {
    HighBdpRun {
        setup,
        dir: tempfile::tempdir().expect("tempdir"),
    }
}

#[bench(setup = setup_high_bdp, each = prepare_high_bdp, bytes = BDP_TOTAL_BYTES)]
fn dump_high_bdp_60ms_rtt(run: &mut HighBdpRun<'_>) -> u64 {
    let dir = run.dir.path();
    let out = dir.join("dump.mcap");
    let scratch = dir.join("scratch");
    fs::create_dir(&scratch).expect("scratch");
    run.setup.rt.block_on(async {
        let subscriber = moq_tokio::origin::spawn();
        let client = moq_tokio::connect::Config::default()
            .init(Default::default())
            .expect("client init")
            .with_subscriber(subscriber.clone());
        let connection = client
            .with_reconnect(false)
            .connect(run.setup.proxy_url.clone())
            .await
            .expect("connect proxy");
        export_origin(
            subscriber.consume(),
            Some((Duration::from_secs(300), Duration::ZERO)),
            None,
            out.clone(),
            Some(scratch),
            false,
        )
        .await
        .expect("export_origin dump");
        drop(connection);
    });
    let len = fs::metadata(&out).expect("metadata").len();
    assert!(
        len >= BDP_TOTAL_BYTES as u64,
        "incomplete dump: {len} < {BDP_TOTAL_BYTES}"
    );
    len
}

struct MultiCameraSetup {
    rt: tokio::runtime::Runtime,
    origin: origin::Producer,
    _routes: Vec<origin::Route>,
    _tracks: Vec<track::Finished>,
}

fn setup_multi_camera() -> MultiCameraSetup {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(4)
        .enable_all()
        .build()
        .expect("tokio runtime");

    let origin = rt.block_on(async { moq_tokio::origin::spawn() });
    let mut routes = Vec::new();
    let mut finished = Vec::new();

    let cameras: Vec<CatalogCamera> = (0..CAMERA_COUNT)
        .map(|i| CatalogCamera {
            name: format!("cam{i}"),
            track: format!("cam/cam{i}.hang"),
            source_kind: None,
            source: None,
        })
        .collect();

    let ros_route = origin.route("ros", Default::default()).expect("ros route");
    let ros = ros_route.broadcast();
    let info = track::Info::default()
        .with_timescale(Timescale::MICRO)
        .with_max_age(None);
    let mut catalog_track = ros.create_track("catalog", info.clone()).expect("catalog");
    catalog_track
        .write_frame(Frame::new(
            Timestamp::from_micros(1).unwrap(),
            build_catalog_bytes(&[], cameras.clone(), 1_700_000_000_000_000),
        ))
        .expect("write catalog");
    finished.push(catalog_track.finish().expect("finish catalog"));

    let mut lease_track = ros.create_track("lease", info.clone()).expect("lease");
    lease_track
        .write_frame(Frame::new(
            Timestamp::from_micros(1).unwrap(),
            lease_snapshot_bytes(),
        ))
        .expect("write lease");
    finished.push(lease_track.finish().expect("finish lease"));
    ros_route.announce().expect("announce ros");
    routes.push(ros_route);

    let mut annexb_idr = pseudo_bytes(0x1234_5678_9abc_def0, CAMERA_FRAME_BYTES);
    annexb_idr[0..5].copy_from_slice(&[0, 0, 0, 1, 0x65]);
    let annexb_bytes = Bytes::from(annexb_idr);

    for (c_idx, cam) in cameras.iter().enumerate() {
        let cam_route = origin
            .route(cam.track.clone(), Default::default())
            .expect("camera route");
        let mut media = cam_route.broadcast().clone();
        let mut hang_cat = moq_mux::catalog::Producer::<RosCatalogExt>::new(
            &mut media,
            moq_mux::catalog::Config::default().with_catalog(Catalog::<RosCatalogExt>::default()),
        )
        .expect("hang catalog");
        let mut snap = hang_cat
            .modify(Timestamp::from_micros(1).unwrap())
            .expect("modify hang catalog");
        snap.ext.ros = Some(RosMediaMetadata {
            frame_id: format!("cam{c_idx}_optical"),
        });
        let mut vcfg = VideoConfig::new("avc1.640028".parse::<VideoCodec>().expect("h264 codec"));
        vcfg.container = Container::Raw;
        snap.video.renditions.insert("0.avc3".into(), vcfg);
        snap.commit().expect("commit hang catalog");
        hang_cat.finish().expect("finish hang catalog");

        let mut vtrack = media
            .create_track("0.avc3", info.clone())
            .expect("video track");
        for f_idx in 0..CAMERA_FRAMES {
            let ts_us = 1_000_000 + (f_idx as u64) * 33_333 + (c_idx as u64) * 1_000;
            vtrack
                .write_frame(Frame::new(
                    Timestamp::from_micros(ts_us).unwrap(),
                    annexb_bytes.clone(),
                ))
                .expect("write video frame");
        }
        finished.push(vtrack.finish().expect("finish video track"));
        cam_route.announce().expect("announce camera");
        routes.push(cam_route);
    }

    MultiCameraSetup {
        rt,
        origin,
        _routes: routes,
        _tracks: finished,
    }
}

struct MultiCameraRun<'a> {
    setup: &'a MultiCameraSetup,
    dir: TempDir,
}

fn prepare_multi_camera<'a>(setup: &'a MultiCameraSetup) -> MultiCameraRun<'a> {
    MultiCameraRun {
        setup,
        dir: tempfile::tempdir().expect("tempdir"),
    }
}

#[bench(setup = setup_multi_camera, each = prepare_multi_camera, bytes = CAMERA_TOTAL_BYTES)]
fn export_multi_camera_video_zstd(run: &mut MultiCameraRun<'_>) -> u64 {
    let dir = run.dir.path();
    let out = dir.join("cameras.mcap");
    let scratch = dir.join("scratch");
    fs::create_dir(&scratch).expect("scratch");
    run.setup.rt.block_on(async {
        export_origin(
            run.setup.origin.consume(),
            None,
            None,
            out.clone(),
            Some(scratch),
            true,
        )
        .await
        .expect("export_origin cameras");
    });
    let len = fs::metadata(&out).expect("metadata").len();
    assert!(len > 100_000, "incomplete multi-camera export: {len} bytes");
    len
}

fn main() {
    swole::main();
}
