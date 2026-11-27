//! A machine agent: one agentio `Agent` per simulated machine, hosting the
//! control and telemetry topics for that machine under its own identity.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use agentio::{Agent, DirectoryMode, HostOptions, IdentitySource, Registered, Trust};
use datapod::robot::{Gnss, Imu, Twist, TurnRadius, WheelEncoders};
use peerbus::{AnsServer, EndpointId, Publisher, ReqReplyToken, ReqServer, TopicQos};

use crate::sensor::SensorAdvert;
use crate::topics::{self, machine_sensor_topic, machine_topic};
use crate::wire::*;

/// One sensor link's stream and what its record advertises.
struct SensorStream {
    publisher: Registered<Publisher<Env>>,
    /// Delivery the topic was first hosted with, which peerbus keeps.
    qos: TopicQos,
    advert: Option<SensorAdvert>,
}

#[derive(Debug, Clone, Default)]
pub struct ControllerDesc {
    pub instance: String,
    pub controller_type: String,
    pub command_interface: Option<String>,
    pub state_interfaces: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct MachineConfig {
    pub instance: String,
    pub machine_id: String,
    pub kind: String,
    pub controllers: Vec<ControllerDesc>,
    /// The link tree, base_link first; `derived` when the asset marked none.
    pub links: Vec<LinkDesc>,
    pub links_derived: bool,
    pub ephemeral: bool,
    pub allow: Vec<String>,
    pub allow_any: bool,
    pub relay: bool,
    /// Runtime grants to follow, usually the host's [`crate::HostBus::trust`].
    pub trust: Option<Trust>,
}

/// One link as the agent answers it on `/links`.
#[derive(Debug, Clone, PartialEq)]
pub struct LinkDesc {
    pub name: String,
    pub parent: Option<String>,
    pub role: String,
    pub prim: String,
    pub joint: Option<String>,
    pub body: Option<String>,
    /// Static offset to the parent: translation then quaternion (w, x, y, z).
    pub offset: [f64; 7],
    /// `side|type|name` of a coupling on this link, when it carries one.
    pub coupling: Option<String>,
    /// Element kind when the link is a working part: function, bin,
    /// section, unit, connector, navigation.
    pub element: Option<String>,
    pub number: Option<u32>,
    pub designator: Option<String>,
    /// Named values authored on the link (`gearbox:value:<Name>`).
    pub values: Vec<(String, f64)>,
}

impl LinkDesc {
    pub fn new(name: &str, parent: Option<&str>, role: &str) -> Self {
        Self {
            name: name.to_string(),
            parent: parent.map(str::to_string),
            role: role.to_string(),
            prim: String::new(),
            joint: None,
            body: None,
            offset: [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            coupling: None,
            element: None,
            number: None,
            designator: None,
            values: Vec::new(),
        }
    }
}

impl MachineConfig {
    pub fn new(instance: &str, machine_id: &str) -> Self {
        Self {
            instance: instance.to_string(),
            machine_id: machine_id.to_string(),
            kind: String::new(),
            controllers: Vec::new(),
            links: Vec::new(),
            links_derived: false,
            ephemeral: false,
            allow: Vec::new(),
            allow_any: false,
            relay: false,
            trust: None,
        }
    }

    /// The smallest valid tree: a base and one wheel, for fakes and tests.
    pub fn with_minimal_links(mut self) -> Self {
        self.links = vec![
            LinkDesc::new("base_link", None, "base"),
            LinkDesc::new("wheel_left", Some("base_link"), "wheel"),
        ];
        self.links_derived = true;
        self
    }

    pub fn link_records(&self) -> Vec<LinkRecord> {
        link_records_for(&self.links)
    }

    pub fn with_cmd_vel(mut self, instance: &str, controller_type: &str) -> Self {
        self.controllers.push(ControllerDesc {
            instance: instance.to_string(),
            controller_type: controller_type.to_string(),
            command_interface: Some("cmd_vel".to_string()),
            state_interfaces: vec!["pose".to_string(), "velocity".to_string()],
        });
        self
    }
}

#[derive(Debug, Clone)]
pub struct Session {
    pub id: u64,
    pub holder: String,
    pub since: Instant,
    pub last_cmd: Instant,
    pub hold: Duration,
}

/// Silence longer than this after the last command releases the session.
/// A holder that has been silent this long is presumed gone. The hold time
/// zeroes the twist much sooner; this only frees the machine for others.
const AUTO_RELEASE: Duration = Duration::from_secs(60);
const DEFAULT_HOLD: Duration = Duration::from_millis(500);

/// The half of a machine agent that keeps pace with the physics: the session,
/// the twist it sets, and the telemetry streams. The physics thread serves it
/// between steps and the frame's `poll` serves it too.
pub struct MachineLane(Mutex<Lane>);

struct Lane {
    claim: Registered<ReqServer<Env, Env>>,
    release: Registered<ReqServer<Env, Env>>,
    cmd_vel: Registered<ReqServer<Env, Env>>,
    state_pub: Registered<Publisher<Env>>,
    odom_pub: Registered<Publisher<Env>>,
    encoders_pub: Registered<Publisher<Env>>,
    imu_pub: Registered<Publisher<Env>>,
    gnss_pub: Registered<Publisher<Env>>,
    turn_radius_pub: Registered<Publisher<Env>>,
    session: Option<Session>,
    next_session: u64,
    twist: Twist,
    /// Set while this machine hangs on another machine's hitch.
    attached_to: Option<String>,
    /// Slaves hanging on this machine, depth-first.
    slaves: Vec<String>,
}

impl MachineLane {
    fn lock(&self) -> MutexGuard<'_, Lane> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Answer claims, twists and releases, and apply the silence rules.
    pub fn serve(&self) {
        let mut lane = self.lock();
        let lane = &mut *lane;
        let now = Instant::now();
        let attached_to = &lane.attached_to;
        let session = &mut lane.session;
        let next_session = &mut lane.next_session;
        let _ = lane.claim.serve_packed(|req: ClaimRequest| {
            if let Some(master) = attached_to {
                return ClaimResponse {
                    session: 0,
                    code: code::REFUSED,
                    _pad: 0,
                    props: Props::from_pairs(&[
                        ("attached_to", master.as_str()),
                        ("message", "machine is attached; command it through its master"),
                    ])
                    .into_bytes(),
                };
            }
            if let Some(held) = &*session
                && req.take == 0
                && now.duration_since(held.last_cmd) < AUTO_RELEASE
            {
                return ClaimResponse::busy(&held.holder);
            }
            let id = *next_session;
            *next_session += 1;
            let hold = if req.hold_ms == 0 { DEFAULT_HOLD } else { Duration::from_millis(req.hold_ms as u64) };
            *session = Some(Session { id, holder: req.client(), since: now, last_cmd: now, hold });
            ClaimResponse::granted(id)
        });

        let twist = &mut lane.twist;
        let _ = lane.cmd_vel.serve_packed(|req: TwistCmd| {
            if let Some(master) = attached_to {
                return Status::with(
                    code::REFUSED,
                    &[
                        ("attached_to", master.as_str()),
                        ("message", "machine is attached; command it through its master"),
                    ],
                );
            }
            match &mut *session {
                Some(held) if held.id == req.session => {
                    held.last_cmd = now;
                    *twist = req.twist;
                    Status::ok()
                }
                Some(held) => Status::with(code::BUSY, &[("holder", &held.holder), ("message", "machine is held")]),
                None if req.session == 0 => {
                    *twist = req.twist;
                    Status::ok()
                }
                None => Status::err(code::REFUSED, "no such session; claim first"),
            }
        });

        let _ = lane.release.serve_packed(|req: SessionRef| match &*session {
            Some(held) if held.id == req.session || req.session == 0 => {
                *session = None;
                *twist = Twist::zero();
                Status::ok()
            }
            Some(_) => Status::err(code::REFUSED, "session id does not match holder"),
            None => Status::ok(),
        });

        if let Some(held) = &*session {
            let idle = now.duration_since(held.last_cmd);
            if idle > AUTO_RELEASE {
                *session = None;
                *twist = Twist::zero();
            } else if idle > held.hold {
                *twist = Twist::zero();
            }
        }
    }

    /// The twist the sim should apply right now. Zero once the holder has
    /// been silent longer than its hold time.
    pub fn twist(&self) -> Twist {
        self.lock().twist
    }

    pub fn session(&self) -> Option<Session> {
        self.lock().session.clone()
    }

    pub fn session_id(&self) -> u64 {
        self.lock().session.as_ref().map(|s| s.id).unwrap_or(0)
    }

    pub fn attached_to(&self) -> Option<String> {
        self.lock().attached_to.clone()
    }

    pub fn slaves(&self) -> Vec<String> {
        self.lock().slaves.clone()
    }

    pub fn publish_state(&self, mut state: MachineState) {
        let mut lane = self.lock();
        state.session = lane.session.as_ref().map(|s| s.id).unwrap_or(0);
        let _ = lane.odom_pub.send_packed(&state.odom);
        let _ = lane.state_pub.send_packed(&state);
    }

    pub fn publish_encoders(&self, encoders: &WheelEncoders) {
        let _ = self.lock().encoders_pub.send_packed(encoders);
    }

    pub fn publish_imu(&self, imu: &Imu) {
        let _ = self.lock().imu_pub.send_packed(imu);
    }

    pub fn publish_gnss(&self, gnss: &Gnss) {
        let _ = self.lock().gnss_pub.send_packed(gnss);
    }

    pub fn publish_turn_radius(&self, turn_radius: &TurnRadius) {
        let _ = self.lock().turn_radius_pub.send_packed(turn_radius);
    }
}

pub struct MachineAgent {
    pub agent: Agent,
    pub config: MachineConfig,
    info: Registered<ReqServer<Env, Env>>,
    session_q: Registered<ReqServer<Env, Env>>,
    cmd: Registered<ReqServer<Env, Env>>,
    lane: Arc<MachineLane>,
    links: Registered<AnsServer<Env, Env>>,
    tf_pub: Registered<Publisher<Env>>,
    /// Simulated sensor streams by link name, registered when advertised
    /// or on first publish.
    sensor_pubs: HashMap<String, SensorStream>,
    attach: Registered<ReqServer<Env, Env>>,
    detach: Registered<ReqServer<Env, Env>>,
    tools_q: Registered<AnsServer<Env, Env>>,
    /// Slaves hanging on this machine, depth-first, and their re-parented
    /// links appended to `/links`.
    tools: Vec<ToolDesc>,
    tool_links: Vec<LinkDesc>,
    /// Attach and detach requests waiting for the sim to act and answer.
    pub pending_attach: Vec<(AttachRequest, ReqReplyToken)>,
    pub pending_detach: Vec<(DetachRequest, ReqReplyToken)>,
    /// Controller commands received since the last drain.
    pub commands: Vec<ControllerCommand>,
    emit: Registered<ReqServer<Env, Env>>,
    /// Emitter packets received since the last drain.
    pub emits: Vec<EmitRequest>,
    actuate: Registered<ReqServer<Env, Env>>,
    /// Actuator commands received since the last drain.
    pub actuations: Vec<ActuatorCommand>,
    /// Actuator streams by device name, registered on first publish.
    actuator_pubs: HashMap<String, Registered<Publisher<Env>>>,
    describe: Registered<ReqServer<Env, Env>>,
    joint_command: Registered<ReqServer<Env, Env>>,
    control: Registered<ReqServer<Env, Env>>,
    joint_state_pub: Registered<Publisher<Env>>,
    /// The manifest `description` answers with.
    pub description: MachineDescription,
    /// Joint command batches waiting for the sim to validate and answer.
    pub pending_joint_commands: Vec<(JointCommand, ReqReplyToken)>,
    /// Lease requests waiting for the sim to grant, refuse or release.
    pub pending_control: Vec<(ControlRequest, ReqReplyToken)>,
}

impl MachineAgent {
    pub fn new(config: MachineConfig, host: EndpointId) -> agentio::Result<Self> {
        let identity = if config.ephemeral {
            IdentitySource::Random
        } else {
            IdentitySource::Name(format!("gearbox/{}/{}", config.instance, config.machine_id))
        };
        let mut builder = Agent::builder()
            .name(format!("{}/{}", config.instance, config.machine_id))
            .identity(identity)
            .bootstrap([host])
            .directory(DirectoryMode::FrontDoor(host))
            .local_config(crate::host::shm_limits())
            .allow_peers(config.allow.iter().cloned());
        if config.allow_any {
            builder = builder.allow_any_peer();
        }
        if !config.relay {
            builder = builder.no_relay();
        }
        if let Some(trust) = &config.trust {
            builder = builder.trust(trust);
        }
        let agent = builder.build()?;
        let machine_id = config.machine_id.clone();
        let t = |leaf: &str| machine_topic(&machine_id, leaf);
        let agent_emit = agent.req_server(&t(topics::MACHINE_EMIT))?;
        let agent_actuate = agent.req_server(&t(topics::MACHINE_ACTUATE))?;
        let describe = agent.req_server(&t(topics::MACHINE_DESCRIPTION))?;
        let joint_command = agent.req_server(&t(topics::MACHINE_JOINT_COMMAND))?;
        let control = agent.req_server(&t(topics::MACHINE_CONTROL))?;
        let joint_state_pub = agent.publish(&t(topics::MACHINE_JOINT_STATE))?;
        Ok(Self {
            describe,
            joint_command,
            control,
            joint_state_pub,
            description: MachineDescription::default(),
            pending_joint_commands: Vec::new(),
            pending_control: Vec::new(),
            info: agent.req_server(&t(topics::MACHINE_INFO))?,
            session_q: agent.req_server(&t(topics::MACHINE_SESSION))?,
            cmd: agent.req_server(&t(topics::MACHINE_CMD))?,
            lane: Arc::new(MachineLane(Mutex::new(Lane {
                claim: agent.req_server(&t(topics::MACHINE_CLAIM))?,
                release: agent.req_server(&t(topics::MACHINE_RELEASE))?,
                cmd_vel: agent.req_server(&t(topics::MACHINE_CMD_VEL))?,
                state_pub: agent.publish(&t(topics::MACHINE_STATE))?,
                odom_pub: agent.publish(&t(topics::MACHINE_ODOM))?,
                encoders_pub: agent.publish(&t(topics::MACHINE_ENCODERS))?,
                imu_pub: agent.publish(&t(topics::MACHINE_IMU))?,
                gnss_pub: agent.publish(&t(topics::MACHINE_GNSS))?,
                turn_radius_pub: agent.publish(&t(topics::MACHINE_TURN_RADIUS))?,
                session: None,
                next_session: 1,
                twist: Twist::zero(),
                attached_to: None,
                slaves: Vec::new(),
            }))),
            links: agent.que_server(&t(topics::MACHINE_LINKS))?,
            tf_pub: agent.publish(&t(topics::MACHINE_TF))?,
            sensor_pubs: HashMap::new(),
            attach: agent.req_server(&t(topics::MACHINE_TOOLS_ATTACH))?,
            detach: agent.req_server(&t(topics::MACHINE_TOOLS_DETACH))?,
            tools_q: agent.que_server(&t(topics::MACHINE_TOOLS))?,
            tools: Vec::new(),
            tool_links: Vec::new(),
            pending_attach: Vec::new(),
            pending_detach: Vec::new(),
            agent,
            config,
            commands: Vec::new(),
            emit: agent_emit,
            emits: Vec::new(),
            actuate: agent_actuate,
            actuations: Vec::new(),
            actuator_pubs: HashMap::new(),
        })
    }

    pub fn did(&self) -> String {
        self.agent.did_key().unwrap_or_default()
    }

    pub fn addr_hex(&self) -> String {
        crate::registry::endpoint_addr_hex(&self.agent.endpoint_addr())
    }

    pub fn machine_id(&self) -> &str {
        &self.config.machine_id
    }

    pub fn machine_ref(&self) -> MachineRef {
        let mut r = MachineRef::new(&self.did(), &self.config.kind, &self.config.machine_id);
        r.props = Props::from_bytes(&r.props)
            .with("addr", &self.addr_hex())
            .into_bytes();
        r
    }

    pub fn info(&self) -> MachineInfo {
        machine_info(
            &self.agent,
            &self.config,
            self.lane.attached_to().as_deref(),
            &self.tools,
            self.lane.session_id() != 0,
        )
    }

    /// The session, twist and telemetry half, shared with the physics thread.
    pub fn lane(&self) -> &Arc<MachineLane> {
        &self.lane
    }

    pub fn session(&self) -> Option<Session> {
        self.lane.session()
    }

    pub fn session_id(&self) -> u64 {
        self.lane.session_id()
    }

    /// The twist the sim should apply right now. Zero once the holder has
    /// been silent longer than its hold time.
    pub fn twist(&self) -> Twist {
        self.lane.twist()
    }

    /// Answer every pending request and apply silence rules.
    pub fn poll(&mut self) {
        self.lane.serve();
        // Built only for a request that asks for them.
        let attached = self.lane.attached_to();
        let session = self.lane.session();
        let (agent, config, tool_descs) = (&self.agent, &self.config, &self.tools);
        let _ = self.info.serve_packed(|_: Ping| {
            machine_info(agent, config, attached.as_deref(), tool_descs, session.is_some())
        });
        let tool_links = &self.tool_links;
        let _ = self.links.answer_packed(|_: Ping| {
            let all_links: Vec<LinkDesc> =
                config.links.iter().chain(tool_links.iter()).cloned().collect();
            link_records_for(&all_links)
        });
        let master = self.config.machine_id.clone();
        let tools = &self.tools;
        let _ = self.tools_q.answer_packed(|_: Ping| {
            tools.iter().map(|t| t.record(&master)).collect::<Vec<_>>()
        });
        while let Ok(Some(pending)) = self.attach.take_message() {
            let (sample, token) = pending.into_parts();
            match sample.unpack::<AttachRequest>() {
                Ok(req) => self.pending_attach.push((req, token)),
                Err(err) => {
                    let _ = self.attach.respond_packed(token, &Status::err(code::USAGE, &err.to_string()));
                }
            }
        }
        while let Ok(Some(pending)) = self.detach.take_message() {
            let (sample, token) = pending.into_parts();
            match sample.unpack::<DetachRequest>() {
                Ok(req) => self.pending_detach.push((req, token)),
                Err(err) => {
                    let _ = self.detach.respond_packed(token, &Status::err(code::USAGE, &err.to_string()));
                }
            }
        }
        let description = &self.description;
        let _ = self.describe.serve_packed(|_: Ping| MachineDescription {
            generation: description.generation,
            manifest: description.manifest.clone(),
        });
        while let Ok(Some(pending)) = self.joint_command.take_message() {
            let (sample, token) = pending.into_parts();
            match sample.unpack::<JointCommand>() {
                Ok(req) => self.pending_joint_commands.push((req, token)),
                Err(err) => {
                    let ack = JointCommandAck {
                        status: command_status::REJECTED,
                        code: code::USAGE,
                        message: err.to_string().into_bytes(),
                        ..Default::default()
                    };
                    let _ = self.joint_command.respond_packed(token, &ack);
                }
            }
        }
        while let Ok(Some(pending)) = self.control.take_message() {
            let (sample, token) = pending.into_parts();
            match sample.unpack::<ControlRequest>() {
                Ok(req) => self.pending_control.push((req, token)),
                Err(err) => {
                    let response = ControlResponse {
                        code: code::USAGE,
                        props: Props::from_pairs(&[("message", err.to_string().as_str())]).into_bytes(),
                        ..Default::default()
                    };
                    let _ = self.control.respond_packed(token, &response);
                }
            }
        }
        let now = Instant::now();
        let mut commands = std::mem::take(&mut self.commands);
        let _ = self.cmd.serve_packed(|req: ControllerCommand| {
            match &session {
                Some(held) if held.id == req.session => {
                    commands.push(req);
                    Status::ok()
                }
                None if req.session == 0 => {
                    commands.push(req);
                    Status::ok()
                }
                _ => Status::err(code::REFUSED, "session id does not match holder"),
            }
        });
        self.commands = commands;

        let mut emits = std::mem::take(&mut self.emits);
        let _ = self.emit.serve_packed(|req: EmitRequest| {
            if req.link().is_empty() {
                return Status::err(code::REFUSED, "emit request names no link");
            }
            emits.push(req);
            Status::ok()
        });
        self.emits = emits;

        let mut actuations = std::mem::take(&mut self.actuations);
        let _ = self.actuate.serve_packed(|req: ActuatorCommand| {
            if req.device().is_empty() {
                return Status::err(code::REFUSED, "actuator command names no device");
            }
            actuations.push(req);
            Status::ok()
        });
        self.actuations = actuations;

        let info = SessionInfo {
            session: session.as_ref().map(|s| s.id).unwrap_or(0),
            age_ms: session
                .as_ref()
                .map(|s| now.duration_since(s.since).as_millis() as u64)
                .unwrap_or(0),
            idle_ms: session
                .as_ref()
                .map(|s| now.duration_since(s.last_cmd).as_millis() as u64)
                .unwrap_or(0),
            held: session.is_some() as u32,
            _pad: 0,
            props: Props::from_pairs(&[(
                "holder",
                session.as_ref().map(|s| s.holder.as_str()).unwrap_or(""),
            )])
            .into_bytes(),
        };
        let _ = self.session_q.serve_packed(|_: Ping| info.clone_for_response());
    }

    pub fn attached_to(&self) -> Option<String> {
        self.lane.attached_to()
    }

    pub fn set_attached_to(&mut self, master: Option<String>) {
        let mut lane = self.lane.lock();
        if master.is_some() {
            lane.session = None;
            lane.twist = Twist::zero();
        }
        lane.attached_to = master;
    }

    pub fn tools(&self) -> &[ToolDesc] {
        &self.tools
    }

    /// Replace the composite below this machine: its attachments and the
    /// slaves' links re-parented under the hitch links.
    pub fn set_tools(&mut self, tools: Vec<ToolDesc>, tool_links: Vec<LinkDesc>) {
        self.lane.lock().slaves = tools.iter().map(|t| t.slave.clone()).collect();
        self.tools = tools;
        self.tool_links = tool_links;
    }

    pub fn respond_joint_command(&mut self, token: ReqReplyToken, ack: &JointCommandAck) {
        let _ = self.joint_command.respond_packed(token, ack);
    }

    pub fn respond_control(&mut self, token: ReqReplyToken, response: &ControlResponse) {
        let _ = self.control.respond_packed(token, response);
    }

    pub fn publish_joint_state(&mut self, state: &JointState) {
        let _ = self.joint_state_pub.send_packed(state);
    }

    pub fn publish_tf(&mut self, tf: &Tf) {
        let _ = self.tf_pub.send_packed(tf);
    }

    pub fn respond_attach(&mut self, token: ReqReplyToken, status: &Status) {
        let _ = self.attach.respond_packed(token, status);
    }

    pub fn respond_detach(&mut self, token: ReqReplyToken, status: &Status) {
        let _ = self.detach.respond_packed(token, status);
    }

    fn sensor_pub(&mut self, link: &str) -> Option<&mut Registered<Publisher<Env>>> {
        if !self.sensor_pubs.contains_key(link) {
            let topic = machine_sensor_topic(&self.config.machine_id, link);
            let publisher = self.agent.publish(&topic).ok()?;
            let stream = SensorStream { publisher, qos: TopicQos::default(), advert: None };
            self.sensor_pubs.insert(link.to_string(), stream);
        }
        self.sensor_pubs.get_mut(link).map(|stream| &mut stream.publisher)
    }

    /// Hosts the named sensor link's stream with `advert` in its signed
    /// directory record and queue room for its bursts; a changed advert
    /// re-hosts it with the delivery settings it was first hosted with.
    /// `false` when the record was refused and the stream runs without it.
    pub fn advertise_sensor(&mut self, link: &str, advert: &SensorAdvert) -> bool {
        if self.sensor_advert(link) == Some(advert) {
            return true;
        }
        let topic = machine_sensor_topic(&self.config.machine_id, link);
        let qos = self.sensor_pubs.remove(link).map_or_else(|| advert.qos(), |stream| stream.qos);
        let options = advert.host_options(&self.config.machine_id, link, qos);
        let (publisher, advert) = match self.agent.publish_with(&topic, &options) {
            Ok(publisher) => (publisher, Some(advert.clone())),
            Err(_) => match self.agent.publish_with(&topic, &HostOptions::new().qos(qos)) {
                Ok(publisher) => (publisher, None),
                Err(_) => return false,
            },
        };
        let advertised = advert.is_some();
        self.sensor_pubs.insert(link.to_string(), SensorStream { publisher, qos, advert });
        advertised
    }

    /// What the named sensor link's record advertises.
    pub fn sensor_advert(&self, link: &str) -> Option<&SensorAdvert> {
        self.sensor_pubs.get(link)?.advert.as_ref()
    }

    /// Whether anyone subscribes to the named sensor link's topic right now.
    /// Registers the topic, so a subscriber can find it before its first frame.
    pub fn sensor_subscribed(&mut self, link: &str) -> bool {
        self.sensor_pub(link)
            .is_some_and(|publisher| publisher.subscriber_count() > 0)
    }

    /// A simulated IMU reading of the named sensor link (`datapod.imu.v1`);
    /// `false` when the link's publisher could not be registered or the
    /// send was refused.
    pub fn publish_sensor_imu(&mut self, link: &str, imu: &Imu) -> bool {
        self.sensor_pub(link)
            .is_some_and(|publisher| publisher.send_packed(imu).is_ok())
    }

    /// One chunk of a simulated LiDAR sweep of the named sensor link.
    pub fn publish_sensor_lidar(&mut self, link: &str, scan: &LidarScan) -> bool {
        self.sensor_pub(link)
            .is_some_and(|publisher| publisher.send_packed(scan).is_ok())
    }

    /// One row band of a simulated camera frame of the named sensor link.
    pub fn publish_sensor_camera(&mut self, link: &str, frame: &CameraFrame) -> bool {
        self.sensor_pub(link)
            .is_some_and(|publisher| publisher.send_packed(frame).is_ok())
    }

    /// One reading of a generic sensor link.
    pub fn publish_sensor_measurement(&mut self, link: &str, reading: &Measurement) -> bool {
        self.sensor_pub(link)
            .is_some_and(|publisher| publisher.send_packed(reading).is_ok())
    }

    /// One reading of an actuator device on `actuators/<device>`.
    pub fn publish_actuator_measurement(&mut self, device: &str, reading: &Measurement) -> bool {
        if !self.actuator_pubs.contains_key(device) {
            let topic = topics::machine_actuator_topic(&self.config.machine_id, device);
            let Ok(publisher) = self.agent.publish(&topic) else {
                return false;
            };
            self.actuator_pubs.insert(device.to_string(), publisher);
        }
        self.actuator_pubs
            .get_mut(device)
            .is_some_and(|publisher| publisher.send_packed(reading).is_ok())
    }

    /// Links whose sensor stream has been registered so far.
    pub fn sensor_links(&self) -> Vec<String> {
        let mut links: Vec<String> = self.sensor_pubs.keys().cloned().collect();
        links.sort();
        links
    }

    pub fn clear_session(&mut self) {
        let mut lane = self.lane.lock();
        lane.session = None;
        lane.twist = Twist::zero();
    }
}

trait CloneForResponse {
    fn clone_for_response(&self) -> Self;
}

impl CloneForResponse for SessionInfo {
    fn clone_for_response(&self) -> Self {
        Self {
            session: self.session,
            age_ms: self.age_ms,
            idle_ms: self.idle_ms,
            held: self.held,
            _pad: 0,
            props: self.props.clone(),
        }
    }
}

/// One slave hanging on a hitch of this machine.
#[derive(Debug, Clone, PartialEq)]
pub struct ToolDesc {
    pub slave: String,
    pub hitch: String,
    pub coupler: String,
    pub kind: String,
    pub controlled: bool,
    pub depth: u32,
    /// Requests of the slave the master does not grant, comma-separated.
    pub denied: String,
}

impl ToolDesc {
    pub fn record(&self, master: &str) -> AttachmentRecord {
        AttachmentRecord {
            controlled: self.controlled as u32,
            depth: self.depth,
            props: Props::from_pairs(&[
                ("master", master),
                ("slave", self.slave.as_str()),
                ("hitch", self.hitch.as_str()),
                ("coupler", self.coupler.as_str()),
                ("type", self.kind.as_str()),
                ("denied", self.denied.as_str()),
            ])
            .into_bytes(),
        }
    }
}

/// Records for a link list, parents resolved by name within the list.
fn machine_info(
    agent: &Agent,
    config: &MachineConfig,
    attached_to: Option<&str>,
    tools: &[ToolDesc],
    held: bool,
) -> MachineInfo {
    let mut props = Props::from_pairs(&[
        ("machine_id", config.machine_id.as_str()),
        ("kind", config.kind.as_str()),
        ("did", &agent.did_key().unwrap_or_default()),
        ("addr", &crate::registry::endpoint_addr_hex(&agent.endpoint_addr())),
        ("link_count", &config.links.len().to_string()),
        ("links_derived", &config.links_derived.to_string()),
        ("attached_to", attached_to.unwrap_or("")),
        (
            "tools",
            &tools
                .iter()
                .map(|t| t.slave.as_str())
                .collect::<Vec<_>>()
                .join(","),
        ),
        (
            "base_link",
            config
                .links
                .iter()
                .find(|l| l.role == "base")
                .map(|l| l.prim.as_str())
                .unwrap_or(""),
        ),
    ]);
    for (n, c) in config.controllers.iter().enumerate() {
        props.set(&format!("controller.{n}.instance"), &c.instance);
        props.set(&format!("controller.{n}.type"), &c.controller_type);
        if let Some(cmd) = &c.command_interface {
            props.set(&format!("controller.{n}.command_interface"), cmd);
        }
        props.set(
            &format!("controller.{n}.state_interfaces"),
            &c.state_interfaces.join(","),
        );
    }
    MachineInfo {
        controller_count: config.controllers.len() as u32,
        held: held as u32,
        props: props.into_bytes(),
    }
}

pub fn link_records_for(links: &[LinkDesc]) -> Vec<LinkRecord> {
    let index_of = |name: &str| {
        links
            .iter()
            .position(|l| l.name == name)
            .map(|i| i as u32)
            .unwrap_or(LinkRecord::NO_PARENT)
    };
    links
        .iter()
        .enumerate()
        .map(|(i, l)| {
            let mut props = Props::from_pairs(&[
                ("name", l.name.as_str()),
                ("role", l.role.as_str()),
                ("prim", l.prim.as_str()),
            ]);
            if let Some(p) = &l.parent {
                props.set("parent", p);
            }
            if let Some(j) = &l.joint {
                props.set("joint", j);
            }
            if let Some(b) = &l.body {
                props.set("body", b);
            }
            if let Some(c) = &l.coupling {
                props.set("coupling", c);
            }
            if let Some(e) = &l.element {
                props.set("element", e);
            }
            if let Some(n) = l.number {
                props.set("number", &n.to_string());
            }
            if let Some(d) = &l.designator {
                props.set("designator", d);
            }
            for (k, v) in &l.values {
                props.set(&format!("value.{k}"), &v.to_string());
            }
            LinkRecord {
                x: l.offset[0],
                y: l.offset[1],
                z: l.offset[2],
                qw: l.offset[3],
                qx: l.offset[4],
                qy: l.offset[5],
                qz: l.offset[6],
                index: i as u32,
                parent_index: l
                    .parent
                    .as_deref()
                    .map(index_of)
                    .unwrap_or(LinkRecord::NO_PARENT),
                props: props.into_bytes(),
            }
        })
        .collect()
}
