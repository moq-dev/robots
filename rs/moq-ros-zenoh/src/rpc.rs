//! Each query owns the response channel and client identity. A late reply
//! cannot be mistaken for another call, even for two concurrent action goals.
use super::*;
use moq_ros_dds::rpc::MAX_RPC_BYTES;
use std::time::Duration;
use tokio::sync::mpsc;
use zenoh::query::{ConsolidationMode, Query, QueryTarget};

#[derive(Debug)]
pub struct Client {
    declaration: Declaration,
    session: Session,
    response: Option<std::sync::mpsc::Receiver<Vec<u8>>>,
}
impl Discovery {
    // Native clients address all complete queryables. Elect one server
    // for new work. Controls must still reach a previous goal owner.
    fn route(
        &self,
        client: &Gid,
        name: &str,
        ty: &str,
        zid: zenoh::session::ZenohId,
    ) -> Option<Route> {
        let matches = |e: &Endpoint| e.name == name && e.ty == ty;
        let e = self.endpoints.get(client)?;
        if self.overflow || !matches(e) || e.kind != Kind::Client || e.bridge {
            return None;
        }
        let control =
            name.ends_with("/_action/get_result") || name.ends_with("/_action/cancel_goal");
        let mut route = Route::Primary;
        for peer in self
            .endpoints
            .values()
            .filter(|e| matches(e) && e.kind == Kind::Service && e.zid != zid)
        {
            if !peer.bridge || peer.zid < zid {
                return control.then_some(Route::OwnedGoalsOnly);
            }
            if control {
                route = Route::CheckPeers;
            }
        }
        Some(route)
    }
}

#[derive(Debug, PartialEq, Eq)]
enum Route {
    Primary,
    CheckPeers,
    OwnedGoalsOnly,
}

impl Graph {
    pub fn client(&self, name: &str, ty: &str) -> Result<Client> {
        let declaration = self.declare(Kind::Client, name, ty, Default::default())?;
        Ok(Client {
            declaration,
            session: self.0.session.clone(),
            response: None,
        })
    }
    pub fn server(&self, name: &str, ty: &str, capacity: usize) -> Result<Server> {
        let declaration = self.declare(Kind::Service, name, ty, Default::default())?;
        if !(1..=MAX_CATALOG_ENTRIES).contains(&capacity) {
            return Err("invalid RPC capacity".into());
        }
        let budget = self.0.requests.clone();
        let (tx, rx) = mpsc::channel(capacity);
        let key = declaration.key.clone();
        let discovery = self.0.discovery.clone();
        let zid = self.0.node.z_id;
        let (name, ty) = (name.to_owned(), ty.to_owned());
        let server = self
            .0
            .session
            .declare_queryable(key.clone())
            .complete(true)
            .callback(move |q| {
                if q.key_expr().as_str() != key {
                    return;
                }
                let Some((seq, _, gid)) = decode(q.attachment()) else {
                    return;
                };
                let Some(route) = discovery
                    .lock()
                    .ok()
                    .and_then(|d| d.route(&gid, &name, &ty, zid))
                else {
                    return;
                };
                let Some(data) = q
                    .payload()
                    .filter(|b| (4..=MAX_RPC_BYTES).contains(&b.len()))
                else {
                    return;
                };
                let size =
                    size_of::<Request>() + data.len() + q.parameters().as_str().len() + key.len();
                let Ok(permit) = budget.clone().try_acquire_many_owned(size as u32) else {
                    return;
                };
                let _ = tx.try_send(Request {
                    query: q,
                    route,
                    seq,
                    gid,
                    _permit: permit,
                });
            })
            .wait()?;
        Ok(Server {
            _declaration: declaration,
            _server: server,
            rx,
        })
    }
}

impl Client {
    pub fn send(&mut self, mut data: Vec<u8>, timeout: Duration) -> Result<()> {
        if !(4..=MAX_RPC_BYTES).contains(&data.len()) {
            return Err("invalid service payload".into());
        }
        // rosidl's empty message has a single placeholder field.
        if data.len() == 4 {
            data.push(0)
        }
        let (seq, header) = self.declaration.next()?;
        let gid = self.declaration.gid;
        let (tx, rx) = std::sync::mpsc::sync_channel(1);
        self.session
            .get(&self.declaration.key)
            .target(QueryTarget::AllComplete)
            .consolidation(ConsolidationMode::None)
            .payload(data)
            .attachment(header)
            .timeout(timeout)
            .callback(move |reply| {
                if let Ok(s) = reply.result()
                    && let Some((sn, _, id)) = decode(s.attachment())
                    && seq == sn
                    && gid == id
                    && (4..=MAX_RPC_BYTES).contains(&s.payload().len())
                {
                    let _ = tx.try_send(s.payload().to_bytes().into_owned());
                }
            })
            .wait()?;
        self.response = Some(rx);
        Ok(())
    }
    pub fn take(&self) -> Result<Option<Vec<u8>>> {
        match self.response.as_ref().ok_or("missing query")?.try_recv() {
            Ok(data) => Ok(Some(data)),
            Err(std::sync::mpsc::TryRecvError::Empty) => Ok(None),
            Err(_) => Err("Zenoh query ended without a matching reply".into()),
        }
    }
}

#[derive(Debug)]
pub struct Server {
    _declaration: Declaration,
    _server: zenoh::query::Queryable<()>,
    rx: mpsc::Receiver<Request>,
}
impl Server {
    pub async fn next(&mut self) -> Option<Request> {
        self.rx.recv().await
    }
}
#[derive(Debug)]
pub struct Request {
    route: Route,
    query: Query,
    _permit: OwnedSemaphorePermit,
    seq: i64,
    gid: Gid,
}
impl Request {
    /// Only the elected proxy answers an unknown UUID. If another
    /// bridge is present, consult its retained ROS action status first.
    /// The callback retains just a boolean, even for a flood of replies.
    pub async fn can_answer_unknown(
        &self,
        status: &Publisher,
        timeout: Duration,
        owns: impl Fn(&[u8]) -> bool + Send + Sync + 'static,
    ) -> bool {
        match self.route {
            Route::Primary => return true,
            Route::OwnedGoalsOnly => return false,
            Route::CheckPeers => {}
        }
        let key = status.declaration.key.clone();
        let local = status.declaration.gid;
        let selector = format!("{key}/{}/**?_max=1", zenoh::KE_ADV_PREFIX);
        let (tx, mut rx) = mpsc::channel(1);
        let query = status
            .session
            .get(selector)
            .accept_replies(zenoh::query::ReplyKeyExpr::Any)
            .target(QueryTarget::All)
            .consolidation(ConsolidationMode::None)
            .timeout(timeout)
            .callback(move |reply| {
                let Ok(s) = reply.into_result() else {
                    let _ = tx.try_send(());
                    return;
                };
                if s.key_expr().as_str() == key
                    && let Some((_, _, id)) = decode(s.attachment())
                    && id != local
                    && (s.payload().len() > MAX_RPC_BYTES || owns(&s.payload().to_bytes()))
                {
                    let _ = tx.try_send(());
                }
            })
            .await;
        // Keep the call slot charged until Zenoh drops its callback.
        let mut answer = query.is_ok();
        while rx.recv().await.is_some() {
            answer = false;
        }
        answer
    }

    pub fn data(&self) -> Result<Vec<u8>> {
        Ok(self
            .query
            .payload()
            .ok_or("missing payload")?
            .to_bytes()
            .into_owned())
    }
    pub fn reply(self, mut data: Vec<u8>) -> Result<()> {
        if !(4..=MAX_RPC_BYTES).contains(&data.len()) {
            return Err("invalid service response".into());
        }
        if data.len() == 4 {
            data.push(0)
        }
        self.query
            .reply(self.query.key_expr(), data)
            .attachment(attachment(self.seq, self.gid)?)
            .wait()
    }
}

#[cfg(test)]
#[path = "rpc_test.rs"]
mod test;
