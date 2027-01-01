//! Leased `/cmd_vel` operator for `bench/`.
//!
//! `moq-ros topic pub` repeats one constant Twist, so a receiver cannot tell
//! which publish a sample came from. This operator speaks the same wire
//! contract but takes each `linear.x` from a stdin line, which lets the harness
//! number its commands and time every one of them.
//!
//! Usage: `bench_operator <relay-url> <operator-id>`. Needs a sourced ROS
//! environment for the Twist schema. Prints `ready` once the robot has granted the lease, then publishes one datagram per input line.

use moq_ros_dds::{CmdVelFrame, SchemaCatalog, operator_key, ros_bridge};
use std::error::Error;
use std::io::BufRead;
use std::time::{Duration, Instant};

type Result<T> = std::result::Result<T, Box<dyn Error + Send + Sync>>;

struct Clock {
    origin: Instant,
    last: u64,
}

impl Clock {
    fn next(&mut self) -> Result<moq_net::Timestamp> {
        let now = u64::try_from(self.origin.elapsed().as_micros())?;
        self.last = now.max(self.last + 1);
        Ok(moq_net::Timestamp::from_micros(self.last)?)
    }
}

#[tokio::main]
async fn main() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let (Some(url), Some(operator)) = (args.next(), args.next()) else {
        return Err("usage: bench_operator <relay-url> <operator-id>".into());
    };

    let twist = SchemaCatalog::from_env()?.compiled("geometry_msgs/msg/Twist")?;

    let origin = moq_tokio::origin::spawn();
    let route = origin.route(
        format!(".ros/cmd/{operator}"),
        moq_net::origin::RouteOptions::hidden(),
    )?;
    let mut lease = route
        .broadcast()
        .create_track(
            "lease",
            moq_net::track::Info::default()
                .with_priority(127)
                .with_max_age(None)
                .with_timescale(moq_net::Timescale::MICRO),
        )
        .ok_or("lease track already exists")?;
    let mut commands = route
        .broadcast()
        .create_datagrams(
            "cmd_vel",
            moq_net::datagram::Info::default()
                .with_timescale(moq_net::Timescale::MICRO)
                .with_priority(120),
        )
        .ok_or("cmd_vel datagram track already exists")?;
    route.announce()?;

    let remote = moq_tokio::origin::spawn();
    let robot = remote.consume();
    let connection = moq_tokio::connect::Config::default()
        .init(Default::default())?
        .with_publisher(&origin)
        .with_subscriber(remote)
        .connect(url.parse::<url::Url>()?)
        .await?;

    let ros = robot.request(ros_bridge::broadcast_path(b""), None).await?;
    let mut leases = moq_json::snapshot::Consumer::<serde_json::Value>::new(
        ros.track("lease")?,
        Default::default(),
    );
    let initial = leases.next().await?.ok_or("lease snapshot ended")?.value;
    let mut epoch = initial["lease_epoch"].as_u64().unwrap_or(0);
    let ttl = initial["ttl_ms"].as_u64().unwrap_or(2_000).max(3);

    // Both tracks need the robot's subscription before anything is sent: a
    // datagram written earlier is dropped, and it would count as link loss.
    while !lease.demand().wanted() {
        lease.demand().wanted_changed().await?;
    }
    kio::wait(|waiter| {
        loop {
            if commands.priority().is_some() {
                return std::task::Poll::Ready(());
            }
            if commands.poll_priority_changed(waiter).is_pending() {
                return std::task::Poll::Pending;
            }
        }
    })
    .await;

    let mut clock = Clock {
        origin: Instant::now(),
        last: 0,
    };
    let grant_id = loop {
        let id = getrandom::u64().map_err(|error| error.to_string())?;
        if id != 0 {
            break id;
        }
    };
    let mut send_lease = |kind: &str, epoch: u64, at: moq_net::Timestamp| -> Result<()> {
        let body =
            serde_json::json!({"kind": kind, "expected_lease_epoch": epoch, "grant_id": grant_id});
        lease.write_frame(moq_net::frame::Frame::new(at, serde_json::to_vec(&body)?))?;
        Ok(())
    };
    send_lease("claim", epoch, clock.next()?)?;
    let owner = operator_key(&operator);
    loop {
        let snapshot = leases.next().await?.ok_or("lease snapshot ended")?.value;
        let next = snapshot["lease_epoch"].as_u64().ok_or("lease epoch")?;
        if next <= epoch {
            continue;
        }
        if Some(next) != epoch.checked_add(1)
            || snapshot["owner"].as_u64() != Some(owner)
            || snapshot["rank"] != 0
        {
            return Err("claim lost".into());
        }
        epoch = next;
        break;
    }
    println!("ready");

    let (sender, mut lines) = tokio::sync::mpsc::channel::<String>(64);
    std::thread::spawn(move || {
        for line in std::io::stdin().lock().lines() {
            let Ok(line) = line else { return };
            if sender.blocking_send(line).is_err() {
                return;
            }
        }
    });
    let mut heartbeat = tokio::time::interval(Duration::from_millis(ttl / 3));
    loop {
        tokio::select! {
            line = lines.recv() => {
                let Some(line) = line else { break };
                let command = serde_json::json!({
                    "linear": {"x": line.trim().parse::<f64>()?, "y": 0.0, "z": 0.0},
                    "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
                });
                let cdr = twist.encode(&command.to_string())?;
                let frame = CmdVelFrame::new(epoch, cdr)?.encode()?;
                commands.write(moq_net::datagram::Datagram::new(clock.next()?, frame))?;
            }
            _ = heartbeat.tick() => send_lease("heartbeat", epoch, clock.next()?)?,
            snapshot = leases.next() => {
                let value = snapshot?.ok_or("lease snapshot ended")?.value;
                if value["owner"].as_u64() != Some(owner) || value["rank"] != 0 || value["lease_epoch"] != epoch {
                    return Err("the robot revoked the lease".into());
                }
            }
            closed = connection.closed() => {
                closed?;
                return Err("relay connection closed".into());
            }
        }
    }
    send_lease("release", epoch, clock.next()?)?;
    Ok(())
}
