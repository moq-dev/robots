use super::*;
use moq_ros_rattle::CompiledSchema;
use rpc::{RpcCall, RpcFrame, RpcKind, RpcStatusCode as Code, RpcTransport};
use tokio::sync::{oneshot, watch};

pub(super) struct Tool {
    pub definition: Value,
    validator: jsonschema::Validator,
}

pub(super) fn list(options: &Options) -> Result<Vec<Tool>> {
    let mut tools = vec![];
    let string = json!({"type":"string","minLength":1,"maxLength":4096});
    let uint = json!({"type":"integer","minimum":0});
    let limit = |max: u64| json!({"type":"integer","minimum":1,"maximum":max});
    let bytes = limit(256 * 1024);
    let wait = json!({"type":"integer","minimum":0,"maximum":15000});
    let fence = json!({"type":"object","properties":{"broadcast_identity":string,"lease_epoch":uint,"deadline_ms":{"type":"integer","minimum":0,"description":"Absolute Unix milliseconds on the MCP server clock, checked locally before dispatch."}},"required":["broadcast_identity","lease_epoch"],"additionalProperties":false});
    let message = json!({"type":"object"});
    let mut add = |name: &str,
                   description: &str,
                   mut properties: Value,
                   mut required: Vec<&str>,
                   read_only: bool|
     -> Result<()> {
        if options.fleet && name != "graph_list" {
            properties["robot"] = string.clone();
            required.push("robot")
        }
        let schema = json!({"type":"object","properties":properties,"required":required,"additionalProperties":false});
        tools.push(Tool {
            validator: jsonschema::validator_for(&schema)?,
            definition: json!({
                "name":name,"description":description,"inputSchema":schema,
                "annotations":{"readOnlyHint":read_only}
            }),
        });
        Ok(())
    };
    add(
        "graph_list",
        "Discover robots under the configured relay prefix.",
        json!({}),
        vec![],
        true,
    )?;
    add(
        "topic_list",
        "List topics, QoS, services, actions and cameras without sampling.",
        json!({}),
        vec![],
        true,
    )?;
    add(
        "topic_info",
        "Inspect RIHS01 hashes and JSON schemas before sampling or writing.",
        json!({"name":string,"kind":{"enum":["topic","service","action"]}}),
        vec!["name"],
        true,
    )?;
    add(
        "topic_sample",
        "Read up to count samples or one complete latched group. max_bytes bounds sample JSON (default 65536).",
        json!({"topic":string,"count":limit(16),"max_wait_ms":limit(15000),"max_bytes":bytes}),
        vec!["topic"],
        true,
    )?;
    add(
        "topic_history",
        "Read retained samples in bridge microseconds. Check gaps before relying on history.",
        json!({"topic":string,"from":uint,"to":uint,"max_samples":limit(crate::MAX_RETAINED_FRAMES as u64),"max_bytes":bytes}),
        vec!["topic", "from"],
        true,
    )?;
    add(
        "camera_snapshot",
        "Read one keyframe or a strip from a bridge timestamp in microseconds.",
        json!({"camera":string,"from":uint,"to":uint,"max_frames":limit(8),"max_width":limit(1920),"format":{"enum":["jpeg","png"]}}),
        vec!["camera"],
        true,
    )?;
    add(
        "lease_status",
        "Inspect current control and E-stop state or its history from a bridge timestamp in microseconds. changed_at is in milliseconds.",
        json!({"from":uint,"to":uint,"max_samples":limit(crate::MAX_RETAINED_FRAMES as u64)}),
        vec![],
        true,
    )?;
    if options.write {
        add(
            "service_call",
            "Call a ROS service using an observed fence.",
            json!({"service":string,"request_json":message,"fence":fence,"timeout_ms":limit(20000)}),
            vec!["service", "request_json", "fence"],
            false,
        )?;
        add(
            "topic_publish",
            "Publish one message to an allowed ROS topic. ack confirms robot acceptance. Zenoh subscriber delivery is unacknowledged.",
            json!({"topic":string,"message_json":message,"fence":fence}),
            vec!["topic", "message_json", "fence"],
            false,
        )?;
        add(
            "action_start",
            "Start a goal, returning its session-local action_id on acceptance.",
            json!({"action":string,"goal_json":message,"fence":fence,"wait_ms":wait}),
            vec!["action", "goal_json", "fence"],
            false,
        )?;
        add(
            "action_status",
            "Read latest feedback or terminal result for your goal.",
            json!({"action_id":string,"wait_ms":wait}),
            vec!["action_id"],
            true,
        )?;
        add(
            "action_cancel",
            "Request cancellation of your goal even during E-stop.",
            json!({"action_id":string}),
            vec!["action_id"],
            false,
        )?;
    }
    if options.command.is_some() {
        let vector = json!({"oneOf":[{"type":"number"},{"type":"object","required":["x","y","z"],"additionalProperties":false,"properties":{"x":{"type":"number"},"y":{"type":"number"},"z":{"type":"number"}}}]});
        add(
            "teleop_cmd",
            "Claim, move for at most 2 seconds, stop and release. Scalars mean linear x (m/s) and angular z (rad/s).",
            json!({"linear":vector,"angular":vector,"duration_ms":limit(2000),"fence":fence}),
            vec!["linear", "angular", "duration_ms", "fence"],
            false,
        )?;
        add(
            "estop",
            "Assert an emergency stop immediately, or clear it with a current fence and sufficient rank.",
            json!({"action":{"enum":["assert","clear"]},"fence":fence}),
            vec!["action"],
            false,
        )?;
    }
    Ok(tools)
}

pub(super) struct Output {
    pub data: Value,
    pub images: Vec<Value>,
}

impl From<Value> for Output {
    fn from(data: Value) -> Self {
        Self {
            data,
            images: vec![],
        }
    }
}
impl Output {
    fn content(mut self) -> Value {
        self.data["untrusted"] = json!(true);
        let mut blocks = vec![json!({"type":"text","text":self.data.to_string()})];
        blocks.append(&mut self.images);
        json!({"structuredContent":self.data,"content":blocks})
    }
}
pub(super) fn text<'a>(args: &'a Value, key: &str) -> Result<&'a str> {
    args[key].as_str().context("missing string argument")
}
pub(super) fn number(args: &Value, key: &str, default: u64) -> Result<u64> {
    match args.get(key) {
        None => Ok(default),
        Some(n) => n.as_u64().context("expected unsigned integer"),
    }
}

struct Schema {
    json: Value,
    codec: CompiledSchema,
}
impl Schema {
    async fn resolve(
        store: &crate::schema_store::SchemaStore,
        ros: &broadcast::Consumer,
        name: &str,
        hash: &str,
    ) -> Result<Self> {
        let resolved = store.resolve(ros, name, hash).await?;
        let json = resolved.json_schema()?;
        Ok(Self {
            json,
            codec: resolved.compiled.clone(),
        })
    }
    fn encode(&self, value: &Value) -> Result<Vec<u8>> {
        ensure!(
            jsonschema::validator_for(&self.json)?.is_valid(value),
            "message does not match ROS JSON schema"
        );
        Ok(self.codec.encode(&value.to_string())?)
    }
    fn decode(&self, frame: &RpcFrame, hash: &str) -> Result<Value> {
        ensure!(frame.type_hash == hash, "response RIHS01 mismatch");
        let data = self.codec.decode(&frame.payload)?;
        ensure!(data.len() <= MAX_CATALOG_BYTES, "response exceeds 1 MiB");
        Ok(serde_json::from_str(&data)?)
    }
}

pub(super) fn topic<'a>(
    doc: &'a CatalogDocument,
    name: &str,
) -> Result<&'a moq_ros_dds::CatalogTopic> {
    doc.topics
        .iter()
        .find(|t| t.name == name)
        .context("unknown topic")
}
async fn info(
    store: &crate::schema_store::SchemaStore,
    ros: &broadcast::Consumer,
    doc: &CatalogDocument,
    args: &Value,
) -> Result<Value> {
    let name = text(args, "name")?;
    Ok(match args["kind"].as_str().unwrap_or("topic") {
        "service" => {
            let s = doc
                .services
                .iter()
                .find(|s| s.name == name)
                .context("unknown service")?;
            let (req, resp) = tokio::try_join!(
                Schema::resolve(store, ros, &s.request_type, &s.request_hash),
                Schema::resolve(store, ros, &s.response_type, &s.response_hash),
            )?;
            json!({"service":s,"request_schema":req.json,"response_schema":resp.json})
        }
        "action" => {
            let a = doc
                .actions
                .iter()
                .find(|a| a.name == name)
                .context("unknown action")?;
            let (goal, feedback, result) = tokio::try_join!(
                Schema::resolve(store, ros, &a.goal_type, &a.goal_hash),
                Schema::resolve(store, ros, &a.feedback_type, &a.feedback_hash),
                Schema::resolve(store, ros, &a.result_type, &a.result_hash),
            )?;
            json!({"action":a,"goal_schema":goal.json,"feedback_schema":feedback.json,"result_schema":result.json})
        }
        _ => {
            let t = topic(doc, name)?;
            let schema = Schema::resolve(store, ros, &t.type_name, &t.type_hash).await?;
            json!({"topic":t,"json_schema":schema.json})
        }
    })
}

impl Session {
    pub(super) async fn call(&self, params: &Value, events: &mpsc::Sender<Value>) -> Result<Value> {
        let name = text(params, "name")?;
        let tool = self
            .bridge
            .tools
            .iter()
            .find(|t| t.definition["name"] == name)
            .context("unknown or disabled tool")?;
        let empty = json!({});
        let args = params.get("arguments").unwrap_or(&empty);
        ensure!(
            tool.validator.is_valid(args),
            "invalid arguments for {name}"
        );
        ensure!(
            args.get("to").is_none() || args.get("from").is_some(),
            "to requires from"
        );
        if name == "graph_list" {
            return Ok(Output::from(json!({"robots":self.bridge.graph().await?})).content());
        }
        let prefix = self.bridge.prefix(args)?;
        let progress = params["_meta"]
            .get("progressToken")
            .filter(|v| v.is_number() || v.as_str().is_some_and(|s| s.len() <= 4096));
        let wait = Duration::from_millis(number(args, "wait_ms", 0)?);
        if matches!(name, "action_status" | "action_cancel") {
            let id = text(args, "action_id")?;
            let (state, cancel) = {
                let actions = self.actions.lock();
                let a = actions
                    .get(id)
                    .filter(|a| a.robot == prefix)
                    .context("unknown action_id")?;
                (a.state.clone(), a.cancel.clone())
            };
            let needs_cancel = {
                let current = state.borrow();
                current["state"] == "running" && current["cancel"]["code"] != "OK"
            };
            if name == "action_cancel" && needs_cancel {
                // A prior rejection is still visible to action_status. Each retry
                // waits for its own acknowledgement or a terminal result.
                let (ack, answered) = oneshot::channel();
                let request = async {
                    if cancel.send(ack).await.is_ok() {
                        let _ = answered.await;
                    }
                };
                tokio::time::timeout(crate::MAX_DDS_RPC_WAIT, request)
                    .await
                    .context("cancellation acknowledgement timed out")?;
            }
            return Ok(Output::from(Self::wait(state, wait, progress, events).await?).content());
        }
        // Limit the entire path through acceptance separately. Once accepted,
        // reserve the full wait_ms budget so the caller always gets the ID.
        let accept_by = tokio::time::Instant::now() + Duration::from_secs(20);
        let robot = self.bridge.robot(prefix).await?;
        let output = match name {
            "topic_info" => info(
                &self.bridge.schemas,
                &robot.ros,
                &cli::read_catalog(&robot.ros).await?,
                args,
            )
            .await?
            .into(),
            "teleop_cmd" | "estop" => {
                fence::control(&self.bridge, &robot, args, name == "teleop_cmd")
                    .await?
                    .into()
            }
            "action_start" => {
                let guard = match self.bridge.interlock(&robot.prefix).try_read_owned() {
                    Ok(g) => g,
                    Err(_) => {
                        return Err(fence::reject("SESSION_TELEOP_BUSY", &robot.lease().await?));
                    }
                };
                let state = tokio::time::timeout_at(accept_by, self.start(&robot, args, guard))
                    .await
                    .context("goal acceptance timed out")??;
                Self::wait(state, wait, progress, events).await?.into()
            }
            "service_call" | "topic_publish" => self
                .write(&robot, args, name == "service_call")
                .await?
                .into(),
            _ => robot.read(name, args).await?,
        };
        Ok(output.content())
    }
    fn dial(&self, path: &str, frame: RpcFrame) -> Result<RpcCall> {
        Ok(self
            .bridge
            .rpc
            .as_ref()
            .context("writes disabled")?
            .dial(path, frame)?)
    }
    async fn write(&self, robot: &Robot, args: &Value, service: bool) -> Result<Value> {
        let doc = cli::read_catalog(&robot.ros).await?;
        let (kind, path, hash, payload, response) = if service {
            let name = text(args, "service")?;
            let s = doc
                .services
                .iter()
                .find(|s| s.name == name)
                .context("unknown service")?;
            let (req, resp) = tokio::try_join!(
                Schema::resolve(
                    &self.bridge.schemas,
                    &robot.ros,
                    &s.request_type,
                    &s.request_hash
                ),
                Schema::resolve(
                    &self.bridge.schemas,
                    &robot.ros,
                    &s.response_type,
                    &s.response_hash
                ),
            )?;
            let payload = req.encode(&args["request_json"])?;
            (
                RpcKind::ServiceRequest,
                rpc::service_track_path(&robot.prefix, name)?,
                &s.request_hash,
                payload,
                Some((resp, &s.response_hash)),
            )
        } else {
            let name = text(args, "topic")?;
            let Ok(t) = topic(&doc, name) else {
                return Err(fence::reject(
                    "TOPIC_NOT_PUBLISHABLE",
                    &robot.lease().await?,
                ));
            };
            let payload =
                Schema::resolve(&self.bridge.schemas, &robot.ros, &t.type_name, &t.type_hash)
                    .await?
                    .encode(&args["message_json"])?;
            (
                RpcKind::TopicPublish,
                rpc::publish_track_path(&robot.prefix, name)?,
                &t.type_hash,
                payload,
                None,
            )
        };
        let timeout = Duration::from_millis(number(args, "timeout_ms", 20000)?);
        let lease = robot.lease().await?;
        let fence = robot.check(&lease, args, false)?;
        let call = self.dial(&path, RpcFrame::new(kind, hash, fence, payload)?)?;
        let frame = tokio::time::timeout(timeout, call.single()).await??;
        if let Some(status) = frame.status.as_ref()
            && status.code != Code::Ok
        {
            return Err(fence::status(status.clone()));
        }
        let mut result = if let Some((schema, hash)) = response {
            json!({"response":schema.decode(&frame,hash)?})
        } else {
            let status = frame.status.context("missing publication status")?;
            if status.message.is_empty() {
                json!({"ack":true})
            } else {
                json!({"ack":true,"message":status.message})
            }
        };
        robot.observe(&mut result, &lease, Some(u64::MAX)).await?;
        Ok(result)
    }
    async fn start(
        &self,
        robot: &Robot,
        args: &Value,
        guard: tokio::sync::OwnedRwLockReadGuard<()>,
    ) -> Result<watch::Receiver<Value>> {
        let doc = cli::read_catalog(&robot.ros).await?;
        let name = text(args, "action")?;
        let a = doc
            .actions
            .iter()
            .find(|a| a.name == name)
            .context("unknown action")?
            .clone();
        let (goal_schema, feedback, result) = tokio::try_join!(
            Schema::resolve(&self.bridge.schemas, &robot.ros, &a.goal_type, &a.goal_hash),
            Schema::resolve(
                &self.bridge.schemas,
                &robot.ros,
                &a.feedback_type,
                &a.feedback_hash
            ),
            Schema::resolve(
                &self.bridge.schemas,
                &robot.ros,
                &a.result_type,
                &a.result_hash
            ),
        )?;
        let payload = goal_schema.encode(&args["goal_json"])?;
        let lease = robot.lease().await?;
        let fence = robot.check(&lease, args, false)?;
        let request = RpcFrame::new(RpcKind::ActionGoal, &a.goal_hash, fence, payload)?;
        let path = rpc::action_track_path(&robot.prefix, name)?;
        let id = moq_net::Identity::random().to_string();
        let (tx, rx) =
            watch::channel(json!({"action_id":id,"state":"running","fence":fence::token(&lease)}));
        let (cancel, mut requests) = mpsc::channel::<oneshot::Sender<()>>(1);
        // Reserve before sending the goal. No local capacity error may leave
        // a goal dispatched without a corresponding handle.
        let slot = self.reserve(&self.action_slots)?;
        let mut call = self.dial(&path, request)?;
        let accepted = call.next().await?.context("missing goal acceptance")?;
        if let Some(s) = accepted.status {
            return Err(fence::status(s));
        }
        ensure!(
            accepted.kind == RpcKind::ActionAccepted && accepted.type_hash == a.result_hash,
            "invalid goal acceptance"
        );
        {
            let mut actions = self.actions.lock();
            if actions.len() >= LIMIT {
                actions.retain(|_, a| a.state.borrow()["state"] == "running")
            }
            ensure!(
                actions.len() < LIMIT && !self.closed.is_cancelled(),
                "session closed or full"
            );
            actions.insert(
                id,
                Action {
                    robot: robot.prefix.clone(),
                    state: rx.clone(),
                    cancel,
                },
            );
        }
        tokio::spawn(async move {
            let mut guard = Some((guard, slot));
            let run = async {
                let mut disconnected = false;
                let mut pending_ack: Option<oneshot::Sender<()>> = None;
                loop {
                    let frame = tokio::select! {
                        biased;
                        cancel = async {
                            // Dropping or timing out a caller must wake this worker
                            // even if no more feedback or acknowledgements arrive.
                            if let Some(ack) = &mut pending_ack {
                                ack.closed().await;
                            }
                            requests.recv().await
                        }, if !disconnected => {
                            disconnected = cancel.is_none();
                            // A queued retry may have raced an acceptance. DDS
                            // acknowledges only the first successful cancellation.
                            if tx.borrow()["cancel"]["code"] == "OK" {
                                if let Some(ack) = cancel {
                                    let _ = ack.send(());
                                }
                            } else {
                                pending_ack = cancel;
                                call.cancel();
                            }
                            continue
                        }
                        response = call.next() => response?.context("action stream ended")?
                    };
                    match frame.kind {
                        RpcKind::ActionFeedback => {
                            // A malformed or oversized update says nothing about
                            // whether the robot has finished executing the goal.
                            let update = feedback.decode(&frame, &a.feedback_hash);
                            tx.send_modify(|s| match update {
                                Ok(value) => {
                                    s["feedback"] = value;
                                    s["feedback_error"] = Value::Null;
                                }
                                Err(error) => {
                                    s["feedback"] = Value::Null;
                                    s["feedback_error"] = fence::error_data(&error);
                                }
                            });
                        }
                        RpcKind::ActionCancel => {
                            tx.send_modify(|s| s["cancel"] = json!(frame.status));
                            if let Some(ack) = pending_ack.take() {
                                let _ = ack.send(());
                            }
                        }
                        RpcKind::ActionResult => {
                            let outcome = match frame.status.as_ref().map(|s| s.code) {
                                Some(Code::Cancelled) => "canceled",
                                Some(Code::Aborted) => "aborted",
                                None => "succeeded",
                                _ => bail!("invalid action result"),
                            };
                            let v = result.decode(&frame, &a.result_hash)?;
                            tx.send_modify(|s| {
                                s["state"] = json!(outcome);
                                s["result"] = v;
                                drop(guard.take());
                            });
                            return Ok::<_, anyhow::Error>(());
                        }
                        RpcKind::Status => {
                            return Err(fence::status(frame.status.context("missing RPC status")?));
                        }
                        _ => bail!("invalid action response"),
                    }
                }
            };
            if let Err(e) = run.await {
                tx.send_modify(|s| {
                    drop(guard.take());
                    s["state"] = json!("aborted");
                    s["error"] = fence::error_data(&e)
                });
            }
        });
        Ok(rx)
    }
    async fn wait(
        mut state: watch::Receiver<Value>,
        wait: Duration,
        progress: Option<&Value>,
        events: &mpsc::Sender<Value>,
    ) -> Result<Value> {
        let updates = async {
            let mut n = 0u64;
            while state.borrow_and_update()["state"] == "running" {
                state.changed().await.context("action lost")?;
                n += 1;
                if let Some(token) = progress {
                    let _ = events.try_send(json!({"jsonrpc":"2.0","method":"notifications/progress","params":{"progressToken":token,"progress":n,"message":state.borrow()["state"]}}));
                }
            }
            Ok::<_, anyhow::Error>(())
        };
        if let Ok(result) = tokio::time::timeout(wait, updates).await {
            result?
        }
        Ok(state.borrow().clone())
    }
}

pub(super) struct Action {
    robot: String,
    state: watch::Receiver<Value>,
    cancel: mpsc::Sender<oneshot::Sender<()>>,
}
