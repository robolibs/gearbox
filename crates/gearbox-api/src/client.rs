//! Typed client for a running host and its machines. Used by tests, the
//! CLI, and anything else written in Rust.

use std::collections::HashMap;
use std::sync::{Mutex, PoisonError};
use std::time::{Duration, Instant};

use agentio::{Agent, DirectoryMode, IdentitySource};
use datapod::robot::Odom;
use datapod::{DataPod, DataPodDecode, DataPodValidate, LeWireHeader};
use peerbus::{EndpointId, ReqClient, Subscriber};

use crate::topics::{self, machine_topic};
use crate::wire::*;

mod draw_data;
pub use draw_data::{
    DEFAULT_DATA_TIMEOUT, DataAdmission, DataCancelOutcome, DataPipelineConfig,
    DataPipelineError, DataPipelineStats, DataRequestCancellation, DataRequestTicket, DrawDataClient, DrawDataError,
    DrawDataPipeline, DataUpload, DataUploadCleanup, DataUploadError, DataUploadPage, DrawDataWriter, WaitVisibleError,
};

pub struct Client {
    pub agent: Agent,
    /// `None` for a [`Client::bare`] agent, which never bootstraps to any
    /// host and only ever dials peers directly by id.
    pub host: Option<EndpointId>,
    /// Each machine's own endpoint by id, from the host's machine list,
    /// read the first time a machine is addressed.
    machine_peers: Mutex<Option<HashMap<String, EndpointId>>>,
}

impl Client {
    /// Connect to a host by `did:key` or raw id, with the given identity.
    pub fn connect(host_did: &str, identity: IdentitySource, name: &str) -> agentio::Result<Self> {
        let host = agentio::did_key::did_key_to_endpoint(host_did)?;
        Self::connect_id(host, identity, name)
    }

    pub fn connect_id(
        host: EndpointId,
        identity: IdentitySource,
        name: &str,
    ) -> agentio::Result<Self> {
        // No `.no_relay()`: a same-machine host still connects direct (iroh
        // tries that first regardless), but a remote one may only be
        // reachable through iroh's relay fallback, same as the host side
        // already allows with `gearbox run --relay`.
        let agent = Agent::builder()
            .name(name)
            .identity(identity)
            .bootstrap([host])
            .directory(DirectoryMode::FrontDoor(host))
            .control_timeout(std::time::Duration::from_secs(30))
            .local_config(crate::host::shm_limits())
            .allow_peer(host)
            .build()?;
        Ok(Self {
            agent,
            host: Some(host),
            machine_peers: Mutex::new(None),
        })
    }

    /// A bare agent with no bootstrap host at all — for pure direct-by-did
    /// use ([`Client::machine_by_did`], [`Client::subscribe_env_direct`])
    /// that doesn't need any gearbox instance to be reachable, or even
    /// running.
    pub fn bare(identity: IdentitySource, name: &str) -> agentio::Result<Self> {
        let agent = Agent::builder()
            .name(name)
            .identity(identity)
            .local_config(crate::host::shm_limits())
            .build()?;
        Ok(Self { agent, host: None, machine_peers: Mutex::new(None) })
    }

    pub fn did(&self) -> String {
        self.agent.did_key().unwrap_or_default()
    }

    fn call<Req, Res>(&self, topic: &str, req: &Req) -> agentio::Result<Res>
    where
        Req: DataPod + DataPodValidate + 'static,
        Req::Header: LeWireHeader,
        Res: DataPodDecode + DataPodValidate + 'static,
        Res::Header: LeWireHeader,
    {
        let mut client: ReqClient<Env, Env> = resolve_retry(|| self.agent.req_client(topic))?;
        call_with(&mut client, req)
    }

    fn query<Que, Ans>(&self, topic: &str, que: &Que) -> agentio::Result<Vec<Ans>>
    where
        Que: DataPod + DataPodValidate + 'static,
        Que::Header: LeWireHeader,
        Ans: DataPodDecode + DataPodValidate + 'static,
        Ans::Header: LeWireHeader,
    {
        let mut client = resolve_retry(|| self.agent.que_client::<Env, Env>(topic))?;
        let mut answers = client.send(&pack(que))?;
        let mut out = Vec::new();
        while let Some(ans) = answers.next()? {
            out.push(unpack::<Ans>(ans.header().type_hash, ans.payload()).map_err(wire_err)?);
        }
        Ok(out)
    }

    fn subscribe(&self, topic: &str) -> agentio::Result<Subscriber<Env>> {
        resolve_retry(|| self.agent.subscribe::<Env>(topic))
    }

    // The host's own topics, dialled on the host itself: no topic need be
    // resolved through its directory to reach the one who serves it.

    fn call_host<Req, Res>(&self, topic: &str, req: &Req) -> agentio::Result<Res>
    where
        Req: DataPod + DataPodValidate + 'static,
        Req::Header: LeWireHeader,
        Res: DataPodDecode + DataPodValidate + 'static,
        Res::Header: LeWireHeader,
    {
        match self.host {
            Some(host) => self.call_direct(host, topic, req),
            None => self.call(topic, req),
        }
    }

    fn query_host<Que, Ans>(&self, topic: &str, que: &Que) -> agentio::Result<Vec<Ans>>
    where
        Que: DataPod + DataPodValidate + 'static,
        Que::Header: LeWireHeader,
        Ans: DataPodDecode + DataPodValidate + 'static,
        Ans::Header: LeWireHeader,
    {
        match self.host {
            Some(host) => self.query_direct(host, topic, que),
            None => self.query(topic, que),
        }
    }

    fn subscribe_host(&self, topic: &str) -> agentio::Result<Subscriber<Env>> {
        match self.host {
            Some(host) => self.subscribe_direct(host, topic),
            None => self.subscribe(topic),
        }
    }

    /// Dial `peer` directly and call, skipping directory resolution — works
    /// even when the host that owns `peer`'s directory is unreachable, as
    /// long as `peer` itself answers.
    fn call_direct<Req, Res>(
        &self,
        peer: EndpointId,
        topic: &str,
        req: &Req,
    ) -> agentio::Result<Res>
    where
        Req: DataPod + DataPodValidate + 'static,
        Req::Header: LeWireHeader,
        Res: DataPodDecode + DataPodValidate + 'static,
        Res::Header: LeWireHeader,
    {
        let mut client: ReqClient<Env, Env> =
            resolve_retry(|| self.agent.by_id(peer)?.req_client(topic))?;
        call_with(&mut client, req)
    }

    fn query_direct<Que, Ans>(
        &self,
        peer: EndpointId,
        topic: &str,
        que: &Que,
    ) -> agentio::Result<Vec<Ans>>
    where
        Que: DataPod + DataPodValidate + 'static,
        Que::Header: LeWireHeader,
        Ans: DataPodDecode + DataPodValidate + 'static,
        Ans::Header: LeWireHeader,
    {
        let mut client = resolve_retry(|| self.agent.by_id(peer)?.que_client::<Env, Env>(topic))?;
        let mut answers = client.send(&pack(que))?;
        let mut out = Vec::new();
        while let Some(ans) = answers.next()? {
            out.push(unpack::<Ans>(ans.header().type_hash, ans.payload()).map_err(wire_err)?);
        }
        Ok(out)
    }

    fn subscribe_direct(&self, peer: EndpointId, topic: &str) -> agentio::Result<Subscriber<Env>> {
        resolve_retry(|| self.agent.by_id(peer)?.subscribe::<Env>(topic))
    }

    /// Untyped req/res: the caller builds and reads envelopes itself.
    pub fn call_env(&self, topic: &str, req: &Env) -> agentio::Result<Env> {
        let mut client: ReqClient<Env, Env> = resolve_retry(|| self.agent.req_client(topic))?;
        let res = client.call(req)?;
        Ok(Env::new(res.header().type_hash, res.payload().to_vec()))
    }

    /// Untyped que/ans: every answer as an envelope.
    pub fn query_env(&self, topic: &str, que: &Env) -> agentio::Result<Vec<Env>> {
        let mut client = resolve_retry(|| self.agent.que_client::<Env, Env>(topic))?;
        let mut answers = client.send(que)?;
        let mut out = Vec::new();
        while let Some(ans) = answers.next()? {
            out.push(Env::new(ans.header().type_hash, ans.payload().to_vec()));
        }
        Ok(out)
    }

    pub fn subscribe_env(&self, topic: &str) -> agentio::Result<Subscriber<Env>> {
        self.subscribe(topic)
    }

    /// Subscribe by dialing `did` directly, skipping directory resolution —
    /// works even when the host that owns the directory is unreachable, as
    /// long as `did` itself answers.
    pub fn subscribe_env_direct(&self, did: &str, topic: &str) -> agentio::Result<Subscriber<Env>> {
        let peer = agentio::did_key::did_key_to_endpoint(did)?;
        self.subscribe_direct(peer, topic)
    }

    pub fn resolve_topic(&self, topic: &str) -> agentio::Result<agentio::TopicEntry> {
        resolve_retry(|| self.agent.resolve_topic(topic))
    }

    pub fn path_diagnostics(
        &self,
        peer: EndpointId,
    ) -> agentio::Result<Option<peerbus::PeerPathDiagnostics>> {
        Ok(self.agent.node().peer_path_diagnostics(peer)?)
    }

    pub fn info(&self) -> agentio::Result<HostInfo> {
        self.call_host(topics::HOST_INFO, &Ping::default())
    }

    pub fn clock(&self, op: u32) -> agentio::Result<ClockState> {
        self.call_host(topics::SCENE_CLOCK, &ClockCommand { op, ..Default::default() })
    }

    /// World seconds per simulated second.
    pub fn speed(&self, rate: f64) -> agentio::Result<ClockState> {
        self.call_host(topics::SCENE_CLOCK, &ClockCommand { op: clock_op::SPEED, value: rate, ..Default::default() })
    }

    /// Greenhouse plants: every one, or those in `tray` of `species`, ripe ones only when `ripe`.
    pub fn plants(&self, ripe: bool, filter: &Props) -> agentio::Result<Vec<PlantRecord>> {
        let query = GreenhouseQuery { ripe: ripe as u32, props: filter.to_bytes(), ..Default::default() };
        self.query_host(topics::GREENHOUSE_PLANTS, &query)
    }

    /// Every greenhouse room's air, with the power bus.
    pub fn greenhouse_rooms(&self) -> agentio::Result<Vec<RoomRecord>> {
        self.query_host(topics::GREENHOUSE_ROOMS, &Ping::default())
    }

    /// One greenhouse action (`greenhouse_op`) with its keys.
    pub fn greenhouse(&self, op: u32, keys: &Props) -> agentio::Result<Status> {
        self.call_host(topics::GREENHOUSE_ACT, &GreenhouseAction::new(op, keys))
    }

    /// Set the weather keys `set` carries, and read every key back.
    pub fn weather(&self, set: &Props) -> agentio::Result<Props> {
        let answer: Weather = self.call_host(topics::WEATHER, &Weather::new(set))?;
        Ok(answer.props())
    }

    /// Jump world time forward by `seconds`.
    pub fn skip(&self, seconds: f64) -> agentio::Result<ClockState> {
        self.call_host(topics::SCENE_CLOCK, &ClockCommand { op: clock_op::SKIP, value: seconds, ..Default::default() })
    }

    pub fn clear(&self, scope: u32) -> agentio::Result<Status> {
        self.call_host(
            topics::SCENE_CLEAR,
            &ClearRequest {
                scope,
                pause_clock: 0,
            },
        )
    }

    pub fn list(&self, kind: u32) -> agentio::Result<Vec<SceneObject>> {
        self.query_host(topics::SCENE_LIST, &ListQuery { kind })
    }

    pub fn load(&self, req: &UsdLoad) -> agentio::Result<Status> {
        let stamped = req.clone().with_prop(SENT_AT, &now_unix_ms().to_string());
        self.call_host(topics::USD_LOAD, &stamped)
    }

    pub fn delete(&self, id: &str) -> agentio::Result<Status> {
        let req = UsdRef::new(id).with_prop(SENT_AT, &now_unix_ms().to_string());
        self.call_host(topics::USD_DELETE, &req)
    }

    pub fn marker_set(&self, id: &str, x: f32, y: f32, z: f32) -> agentio::Result<Status> {
        self.call_host(topics::MARKER_SET, &MarkerSet::new(id, x, y, z))
    }

    pub fn marker_delete(&self, id: &str) -> agentio::Result<Status> {
        self.call_host(topics::MARKER_DELETE, &MarkerRef::new(id))
    }

    /// Send one draw message as it is.
    pub fn draw_raw(&self, msg: &DrawEntity) -> agentio::Result<Status> {
        self.call_host(topics::DRAW, msg)
    }

    /// Send a draw entity, in chunks when it is too big for one message;
    /// answers the first failure or the last chunk's status.
    pub fn draw(&self, entity: &DrawEntity) -> agentio::Result<Status> {
        let mut status = Status::ok();
        for chunk in entity.chunks(DRAW_CHUNK_BYTES) {
            status = self.draw_raw(&chunk)?;
            if !status.is_ok() {
                break;
            }
        }
        Ok(status)
    }

    pub fn draw_delete(&self, ns: &str, id: &str) -> agentio::Result<Status> {
        self.draw_raw(&DrawEntity::delete(ns, id))
    }

    /// Remove the draws at `prefix` and below; `""` removes all.
    pub fn draw_clear(&self, prefix: &str) -> agentio::Result<Status> {
        self.draw_raw(&DrawEntity::clear(prefix))
    }

    /// The live draws at `prefix` and below, header and props only.
    pub fn draw_list(&self, prefix: &str) -> agentio::Result<Vec<DrawEntity>> {
        self.query_host(topics::DRAW_LIST, &DrawEntity::clear(prefix))
    }

    pub fn select(&self, req: &Selection) -> agentio::Result<Selection> {
        self.call_host(topics::SELECT, req)
    }

    pub fn machines(&self) -> agentio::Result<Vec<MachineRef>> {
        self.query_host(topics::MACHINES_LIST, &Ping::default())
    }

    /// Allow `did` on the live instance now, on the host and every machine
    /// it already owns — not just on its next launch.
    pub fn grant(&self, did: &str) -> agentio::Result<Status> {
        self.call_host(topics::ACCESS_GRANT, &GrantRequest::new(did))
    }

    pub fn events(&self) -> agentio::Result<Subscriber<Env>> {
        self.subscribe_host(topics::SCENE_EVENTS)
    }

    pub fn clock_state(&self) -> agentio::Result<Subscriber<Env>> {
        self.subscribe_host(topics::SCENE_CLOCK_STATE)
    }

    /// Address a machine by id: dialled on its own endpoint, which the host's
    /// machine list names, or resolved through the host's directory when the
    /// list lacks it. Resolving every machine topic through the directory
    /// waits on the host's control plane, which a big fleet keeps busy.
    pub fn machine(&self, machine_id: &str) -> MachineClient<'_> {
        MachineClient {
            client: self,
            machine_id: machine_id.to_string(),
            direct_peer: self.machine_peer(machine_id),
            cmd_vel: None,
        }
    }

    fn machine_peer(&self, machine_id: &str) -> Option<EndpointId> {
        let mut peers = self.machine_peers.lock().unwrap_or_else(PoisonError::into_inner);
        if peers.is_none() {
            let listed = self.machines().ok()?;
            let own = |r: &MachineRef| Some((r.machine_id(), agentio::did_key::did_key_to_endpoint(&r.did()).ok()?));
            *peers = Some(listed.iter().filter_map(own).collect());
        }
        peers.as_ref()?.get(machine_id).copied()
    }

    /// Address a machine by id, dialing its own `did` directly — skips the
    /// host's directory entirely, so this works even if the host is down,
    /// as long as the machine's own endpoint answers. `machine_id` is still
    /// needed to name its topics; a `did` alone doesn't recover it.
    pub fn machine_by_did(&self, machine_id: &str, did: &str) -> agentio::Result<MachineClient<'_>> {
        let peer = agentio::did_key::did_key_to_endpoint(did)?;
        Ok(MachineClient {
            client: self,
            machine_id: machine_id.to_string(),
            direct_peer: Some(peer),
            cmd_vel: None,
        })
    }

    /// Wait until the host answers `info`, for scripts racing a launch.
    pub fn wait_ready(&self, timeout: Duration) -> agentio::Result<HostInfo> {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            match self.info() {
                Ok(info) => return Ok(info),
                Err(err) if std::time::Instant::now() >= deadline => return Err(err),
                Err(_) => std::thread::sleep(Duration::from_millis(100)),
            }
        }
    }
}

pub struct MachineClient<'a> {
    client: &'a Client,
    machine_id: String,
    /// `Some` dials this endpoint directly (see [`Client::machine_by_did`]);
    /// `None` resolves `machine_id` through the host's directory.
    direct_peer: Option<EndpointId>,
    cmd_vel: Option<ReqClient<Env, Env>>,
}

impl MachineClient<'_> {
    fn topic(&self, leaf: &str) -> String {
        machine_topic(&self.machine_id, leaf)
    }

    fn call<Req, Res>(&self, topic: &str, req: &Req) -> agentio::Result<Res>
    where
        Req: DataPod + DataPodValidate + 'static,
        Req::Header: LeWireHeader,
        Res: DataPodDecode + DataPodValidate + 'static,
        Res::Header: LeWireHeader,
    {
        match self.direct_peer {
            Some(peer) => self.client.call_direct(peer, topic, req),
            None => self.client.call(topic, req),
        }
    }

    fn query<Que, Ans>(&self, topic: &str, que: &Que) -> agentio::Result<Vec<Ans>>
    where
        Que: DataPod + DataPodValidate + 'static,
        Que::Header: LeWireHeader,
        Ans: DataPodDecode + DataPodValidate + 'static,
        Ans::Header: LeWireHeader,
    {
        match self.direct_peer {
            Some(peer) => self.client.query_direct(peer, topic, que),
            None => self.client.query(topic, que),
        }
    }

    fn subscribe(&self, topic: &str) -> agentio::Result<Subscriber<Env>> {
        match self.direct_peer {
            Some(peer) => self.client.subscribe_direct(peer, topic),
            None => self.client.subscribe(topic),
        }
    }

    pub fn info(&self) -> agentio::Result<MachineInfo> {
        self.call(&self.topic(topics::MACHINE_INFO), &Ping::default())
    }

    pub fn claim(&self, hold_ms: u32, take: bool) -> agentio::Result<ClaimResponse> {
        let mut req = ClaimRequest::new(&self.client.did(), hold_ms);
        if take {
            req = req.taking();
        }
        self.call(&self.topic(topics::MACHINE_CLAIM), &req)
    }

    pub fn release(&self, session: u64) -> agentio::Result<Status> {
        self.call(&self.topic(topics::MACHINE_RELEASE), &SessionRef { session })
    }

    pub fn session(&self) -> agentio::Result<SessionInfo> {
        self.call(&self.topic(topics::MACHINE_SESSION), &Ping::default())
    }

    /// Cached client, since this is called at command rate.
    pub fn cmd_vel(
        &mut self,
        session: u64,
        forward_mps: f64,
        yaw_rps: f64,
    ) -> agentio::Result<Status> {
        self.cmd_twist(&TwistCmd::new(session, forward_mps, yaw_rps))
    }

    /// A full twist command (forward, left, up, yaw rate).
    pub fn cmd_twist(&mut self, command: &TwistCmd) -> agentio::Result<Status> {
        if self.cmd_vel.is_none() {
            let topic = self.topic(topics::MACHINE_CMD_VEL);
            self.cmd_vel = Some(match self.direct_peer {
                Some(peer) => resolve_retry(|| self.client.agent.by_id(peer)?.req_client(&topic))?,
                None => resolve_retry(|| self.client.agent.req_client(&topic))?,
            });
        }
        let client = self.cmd_vel.as_mut().expect("cached above");
        call_with(client, command)
    }

    pub fn command(&self, cmd: &ControllerCommand) -> agentio::Result<Status> {
        self.call(&self.topic(topics::MACHINE_CMD), cmd)
    }

    /// Engage or release active hill-hold braking on the drive controller.
    /// While engaged, a zero `cmd_vel` actively brakes to rest and locks the
    /// parking brake instead of coasting in neutral. Any non-zero `cmd_vel`
    /// releases the brake automatically.
    pub fn brake(&self, session: u64, engaged: bool) -> agentio::Result<Status> {
        let cmd = ControllerCommand {
            session,
            value: if engaged { 1.0 } else { 0.0 },
            props: Props::from_pairs(&[("drive_brake", if engaged { "1" } else { "0" })]).into_bytes(),
            ..Default::default()
        };
        self.command(&cmd)
    }

    pub fn state(&self) -> agentio::Result<Subscriber<Env>> {
        self.subscribe(&self.topic(topics::MACHINE_STATE))
    }

    pub fn odom(&self) -> agentio::Result<Subscriber<Env>> {
        self.subscribe(&self.topic(topics::MACHINE_ODOM))
    }

    /// Hang `slave` on one of this machine's hitches.
    pub fn attach(&self, req: &AttachRequest) -> agentio::Result<Status> {
        self.call(&self.topic(topics::MACHINE_TOOLS_ATTACH), req)
    }

    pub fn detach(&self, session: u64, slave: &str) -> agentio::Result<Status> {
        self.call(
            &self.topic(topics::MACHINE_TOOLS_DETACH),
            &DetachRequest::new(session, slave),
        )
    }

    /// Attachments below this machine, depth-first.
    pub fn tools(&self) -> agentio::Result<Vec<AttachmentRecord>> {
        self.query(&self.topic(topics::MACHINE_TOOLS), &Ping::default())
    }

    /// The link tree, base_link first.
    pub fn links(&self) -> agentio::Result<Vec<LinkRecord>> {
        self.query(&self.topic(topics::MACHINE_LINKS), &Ping::default())
    }

    /// The machine generation's manifest: DOF names, units, interfaces.
    pub fn description(&self) -> agentio::Result<MachineDescription> {
        self.call(&self.topic(topics::MACHINE_DESCRIPTION), &Ping::default())
    }

    /// A direct lease over `dofs` under a claimed `session`.
    pub fn acquire_lease(&self, session: u64, generation: u64, dofs: &[&str]) -> agentio::Result<ControlResponse> {
        let req = ControlRequest {
            session,
            generation,
            op: control_op::ACQUIRE,
            names: names_to_bytes(dofs),
            ..Default::default()
        };
        self.call(&self.topic(topics::MACHINE_CONTROL), &req)
    }

    /// End the lease of `epoch`; `resume` gives the DOFs back to their owner.
    pub fn release_lease(&self, session: u64, generation: u64, epoch: u64, resume: bool) -> agentio::Result<ControlResponse> {
        let req = ControlRequest { session, generation, epoch, op: control_op::RELEASE, resume: resume as u32, ..Default::default() };
        self.call(&self.topic(topics::MACHINE_CONTROL), &req)
    }

    /// Reset the machine's control: every lease and command cleared, each
    /// DOF back to its default owner and load-time actuator.
    pub fn reset_control(&self, session: u64, generation: u64) -> agentio::Result<ControlResponse> {
        let req = ControlRequest { session, generation, op: control_op::RESET, ..Default::default() };
        self.call(&self.topic(topics::MACHINE_CONTROL), &req)
    }

    pub fn joint_command(&self, command: &JointCommand) -> agentio::Result<JointCommandAck> {
        self.call(&self.topic(topics::MACHINE_JOINT_COMMAND), command)
    }

    pub fn joint_state(&self) -> agentio::Result<Subscriber<Env>> {
        self.subscribe(&self.topic(topics::MACHINE_JOINT_STATE))
    }

    /// Parent-relative transforms of the reporting tree (`Tf`).
    pub fn tf(&self) -> agentio::Result<Subscriber<Env>> {
        self.subscribe(&self.topic(topics::MACHINE_TF))
    }

    pub fn next_odom(
        &self,
        sub: &mut Subscriber<Env>,
        timeout: Duration,
    ) -> agentio::Result<Option<Odom>> {
        next_sample::<Odom>(sub, timeout)
    }
}

/// Directory queries can fail while a fresh agent's control worker is
/// still connecting, so retry resolution for a short while.
const RESOLVE_TIMEOUT: Duration = Duration::from_secs(3);

fn resolve_retry<T>(mut f: impl FnMut() -> agentio::Result<T>) -> agentio::Result<T> {
    let deadline = std::time::Instant::now() + RESOLVE_TIMEOUT;
    loop {
        match f() {
            Ok(v) => return Ok(v),
            Err(err) => {
                let retry = matches!(
                    err,
                    agentio::Error::ResolutionFailed(_) | agentio::Error::ControlTimeout(_)
                );
                if !retry || std::time::Instant::now() >= deadline {
                    return Err(err);
                }
                std::thread::sleep(Duration::from_millis(50));
            }
        }
    }
}

fn call_with<Req, Res>(client: &mut ReqClient<Env, Env>, req: &Req) -> agentio::Result<Res>
where
    Req: DataPod + DataPodValidate + 'static,
    Req::Header: LeWireHeader,
    Res: DataPodDecode + DataPodValidate + 'static,
    Res::Header: LeWireHeader,
{
    let res = client.call(&pack(req))?;
    unpack::<Res>(res.header().type_hash, res.payload()).map_err(wire_err)
}

fn wire_err(err: datapod::WireError) -> agentio::Error {
    agentio::Error::Format(err.to_string())
}

/// Poll an envelope subscriber until a sample arrives or the timeout
/// passes, decoding it as `T`.
pub fn next_sample<T>(sub: &mut Subscriber<Env>, timeout: Duration) -> agentio::Result<Option<T>>
where
    T: DataPodDecode + DataPodValidate + 'static,
    T::Header: LeWireHeader,
{
    let deadline = Instant::now() + timeout;
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        match sub.recv_timeout(remaining) {
            Ok(Some(sample)) => {
                return Ok(Some(
                    unpack::<T>(sample.header().type_hash, sample.payload()).map_err(wire_err)?,
                ));
            }
            Ok(None) => return Ok(None),
            // A slow reader skips the samples it missed and carries on.
            Err(peerbus::Error::Lagged { .. }) => continue,
            Err(err) => return Err(err.into()),
        }
    }
}
