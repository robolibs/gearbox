//! Sensor stream records: what each `/machines/<machine>/sensors/<link>`
//! topic tells the agentio directory about its sensor, and the delivery
//! settings the stream is hosted with.

use agentio::{Directory, ExchangeKind, HostOptions, RecordQos, TopicEntry};
use peerbus::{EndpointId, TopicQos};

use crate::topics::{MACHINE_SENSORS, MACHINES, machine_topic};

const KEY_PREFIX: &str = "sensor.";
const KIND: &str = "sensor.kind";
const MACHINE: &str = "sensor.machine";
const LINK: &str = "sensor.link";
const RATE_HZ: &str = "sensor.rate_hz";
const TYPES: &str = "sensor.types";
const BURST: &str = "sensor.burst";
const FRAME: &str = "sensor.frame";
const PARENT: &str = "sensor.parent";
const CHILDREN: &str = "sensor.children";
const MOUNT: &str = "sensor.mount";
const TF: &str = "sensor.tf";

/// Samples' worth of messages a stream's queue holds.
const SAMPLES_QUEUED: usize = 4;
/// Largest queue a sensor stream is hosted with.
const MAX_QUEUE: usize = 1 << 16;

/// What a sensor link advertises about itself in its stream's record.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SensorAdvert {
    /// Sensor kind token (`camera`, `lidar`, `imu`, `gps`, ...).
    pub kind: String,
    /// Samples per simulated second.
    pub rate_hz: f64,
    /// Canonical datapod names of every type the stream carries.
    pub types: Vec<String>,
    /// About how many messages one sample sends.
    pub burst: u32,
    /// Kind-specific settings (`width`, `hfov_rad`, ...).
    pub specs: Vec<(String, String)>,
    /// The sensor's place in its machine's `tf` tree.
    pub frame: Option<SensorFrame>,
}

/// A sensor's frame in its machine's `/machines/<machine>/tf` tree.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SensorFrame {
    /// The sensor's frame name in `tf`.
    pub name: String,
    /// The frame it hangs from.
    pub parent: String,
    /// The frames hanging from it.
    pub children: Vec<String>,
    /// Its pose in the parent: x, y, z, then qw, qx, qy, qz.
    pub mount: [f64; 7],
    /// Whether the edge from its parent moves (`dynamic`) or not (`static`).
    pub dynamic: bool,
}

impl SensorFrame {
    fn meta(&self) -> [(&'static str, String); 5] {
        let mount: Vec<String> = self.mount.iter().map(f64::to_string).collect();
        [
            (FRAME, self.name.clone()),
            (PARENT, self.parent.clone()),
            (CHILDREN, self.children.join(",")),
            (MOUNT, mount.join(" ")),
            (TF, if self.dynamic { "dynamic" } else { "static" }.to_string()),
        ]
    }

    fn from_entry(entry: &TopicEntry) -> Option<Self> {
        let mount: Vec<f64> = entry.meta_value(MOUNT)?.split_whitespace().map(str::parse).collect::<Result<_, _>>().ok()?;
        Some(Self {
            name: entry.meta_value(FRAME)?.to_string(),
            parent: entry.meta_value(PARENT)?.to_string(),
            children: entry.meta_value(CHILDREN)?.split(',').filter(|name| !name.is_empty()).map(str::to_string).collect(),
            mount: mount.try_into().ok()?,
            dynamic: entry.meta_value(TF)? == "dynamic",
        })
    }
}

impl SensorAdvert {
    pub fn new(kind: &str, rate_hz: f64) -> Self {
        Self { kind: kind.to_string(), rate_hz, burst: 1, ..Self::default() }
    }

    /// Adds `T` to the types the stream carries.
    pub fn carries<T: datapod::DataPod>(mut self) -> Self {
        if let Some(name) = datapod::registry::canonical_name::<T>()
            && !self.types.iter().any(|known| known == name)
        {
            self.types.push(name.to_string());
        }
        self
    }

    pub fn burst(mut self, messages: u32) -> Self {
        self.burst = messages.max(1);
        self
    }

    pub fn spec(mut self, key: &str, value: impl ToString) -> Self {
        self.specs.retain(|(known, _)| known != key);
        self.specs.push((key.to_string(), value.to_string()));
        self
    }

    pub fn frame(mut self, frame: SensorFrame) -> Self {
        self.frame = Some(frame);
        self
    }

    pub fn spec_value(&self, key: &str) -> Option<&str> {
        self.specs.iter().find(|(known, _)| known == key).map(|(_, value)| value.as_str())
    }

    /// Reliable delivery with queue room for a few samples' messages, so a
    /// camera's row bands or a LiDAR sweep's chunks fit while they are sent.
    pub fn qos(&self) -> TopicQos {
        let default = TopicQos::reliable();
        let queue = (self.burst as usize).saturating_mul(SAMPLES_QUEUED);
        default.with_subscriber_queue(queue.clamp(default.subscriber_queue, MAX_QUEUE))
    }

    /// Record metadata naming `link` of `machine` and this advert.
    pub fn meta(&self, machine: &str, link: &str) -> Vec<(String, String)> {
        let mut meta = vec![
            (KIND.to_string(), self.kind.clone()),
            (MACHINE.to_string(), machine.to_string()),
            (LINK.to_string(), link.to_string()),
            (RATE_HZ.to_string(), self.rate_hz.to_string()),
            (TYPES.to_string(), self.types.join(",")),
            (BURST.to_string(), self.burst.to_string()),
        ];
        meta.extend(self.specs.iter().map(|(key, value)| (format!("{KEY_PREFIX}{key}"), value.clone())));
        if let Some(frame) = &self.frame {
            meta.extend(frame.meta().into_iter().map(|(key, value)| (key.to_string(), value)));
        }
        meta
    }

    /// Hosting options carrying this advert with the given delivery settings.
    pub fn host_options(&self, machine: &str, link: &str, qos: TopicQos) -> HostOptions {
        self.meta(machine, link)
            .into_iter()
            .fold(HostOptions::new().qos(qos), |options, (key, value)| options.meta(key, value))
    }
}

/// A sensor stream found in the directory.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorRecord {
    pub machine: String,
    pub link: String,
    pub topic: String,
    /// The machine agent hosting the stream.
    pub owner: EndpointId,
    pub advert: SensorAdvert,
    /// Delivery the stream is hosted with, when its record states it.
    pub qos: Option<RecordQos>,
}

impl SensorRecord {
    /// The sensor a stream record describes; `None` for any other record.
    pub fn from_entry(entry: &TopicEntry) -> Option<Self> {
        if entry.exchange() != ExchangeKind::PubSub {
            return None;
        }
        let kind = entry.meta_value(KIND)?;
        let mut advert = SensorAdvert::new(kind, 0.0);
        for (key, value) in entry.meta() {
            match key.as_str() {
                KIND | MACHINE | LINK | FRAME | PARENT | CHILDREN | MOUNT | TF => {}
                RATE_HZ => advert.rate_hz = value.parse().unwrap_or(0.0),
                TYPES => advert.types = value.split(',').filter(|name| !name.is_empty()).map(str::to_string).collect(),
                BURST => advert.burst = value.parse().unwrap_or(1),
                _ => {
                    if let Some(spec) = key.strip_prefix(KEY_PREFIX) {
                        advert.specs.push((spec.to_string(), value.clone()));
                    }
                }
            }
        }
        advert.frame = SensorFrame::from_entry(entry);
        Some(Self {
            machine: entry.meta_value(MACHINE)?.to_string(),
            link: entry.meta_value(LINK)?.to_string(),
            topic: entry.topic().to_string(),
            owner: entry.endpoint_id(),
            advert,
            qos: entry.qos(),
        })
    }
}

/// The sensor streams in `directory`, of one machine or of all, by topic.
pub fn sensor_records(directory: &Directory, machine: Option<&str>) -> Vec<SensorRecord> {
    let prefix = machine.map_or_else(|| MACHINES.to_string(), |id| machine_topic(id, MACHINE_SENSORS));
    let mut records: Vec<SensorRecord> = directory
        .entries_under(&prefix)
        .unwrap_or_default()
        .iter()
        .filter_map(SensorRecord::from_entry)
        .filter(|record| machine.is_none_or(|wanted| record.machine == wanted))
        .collect();
    records.sort_by(|a, b| a.topic.cmp(&b.topic));
    records
}
