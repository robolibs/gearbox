use std::time::{Duration, Instant};

use gearbox_api::agentio::Delivery;
use gearbox_api::{
    CameraFrame, Client, HostBus, HostConfig, IdentitySource, MachineAgent, MachineConfig, Measurement, RecvPacked,
    SensorAdvert, SensorRecord,
};

fn camera(width: u32, burst: u32) -> SensorAdvert {
    SensorAdvert::new("camera", 5.0)
        .carries::<CameraFrame>()
        .carries::<Measurement>()
        .burst(burst)
        .spec("width", width)
        .spec("height", 720)
}

fn listed_when(client: &Client, ready: impl Fn(&[SensorRecord]) -> bool) -> Vec<SensorRecord> {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        let records = client.sensors(Some("rover"));
        if ready(&records) || Instant::now() > deadline {
            return records;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

#[test]
fn sensor_streams_describe_themselves_in_the_directory() {
    let host = HostBus::new(HostConfig::new("test-sensors", "test").ephemeral()).expect("host");
    let mut config = MachineConfig::new("test-sensors", "rover").with_minimal_links();
    config.ephemeral = true;
    config.allow_any = true;
    let mut rover = MachineAgent::new(config, host.endpoint_id()).expect("machine");
    assert!(rover.advertise_sensor("cam_front", &camera(1280, 480)));
    assert!(rover.advertise_sensor("cam_front", &camera(1280, 480)));

    let client = Client::connect_id(host.endpoint_id(), IdentitySource::Random, "sensors").expect("client");
    let records = listed_when(&client, |records| !records.is_empty());
    assert_eq!(records.len(), 1);
    let record = &records[0];
    assert_eq!((record.machine.as_str(), record.link.as_str()), ("rover", "cam_front"));
    assert_eq!(record.topic, "/machines/rover/sensors/cam_front");
    assert_eq!(record.owner, rover.agent.endpoint_id());
    assert_eq!(record.advert, camera(1280, 480));
    assert_eq!(record.advert.types, ["gearbox.camera_frame.v1", "gearbox.measurement.v1"]);
    let qos = record.qos.expect("delivery settings");
    assert_eq!(qos.delivery, Delivery::Reliable);
    assert_eq!(qos.subscriber_queue, 480 * 4);
    assert_eq!(client.sensors(None).len(), 1);
    assert!(client.sensors(Some("other")).is_empty());

    let direct = client.machine_by_did("rover", &rover.did()).expect("direct machine");
    assert_eq!(direct.sensors(), records);
    let mut stream = direct.sensor("cam_front").expect("sensor stream");
    let frame = CameraFrame { width: 4, height: 1, rows: 1, data: vec![7; 16], ..Default::default() };
    let deadline = Instant::now() + Duration::from_secs(10);
    let received = loop {
        assert!(rover.publish_sensor_camera("cam_front", &frame));
        if let Some(received) = stream.recv_packed::<CameraFrame>(Duration::from_millis(100)).expect("recv") {
            break received;
        }
        assert!(Instant::now() < deadline, "no frame reached the subscriber");
    };
    assert_eq!(received.data, frame.data);

    let wider = camera(1920, 1080);
    assert!(rover.advertise_sensor("cam_front", &wider));
    let records = listed_when(&client, |records| records.first().is_some_and(|record| record.advert == wider));
    assert_eq!(records[0].advert, wider);
    assert_eq!(records[0].qos.expect("delivery settings").subscriber_queue, 480 * 4);
}

#[test]
fn sensor_queues_hold_a_few_samples_of_their_bursts() {
    let queue = |burst| SensorAdvert::new("lidar", 10.0).burst(burst).qos().subscriber_queue;
    assert_eq!(queue(1), 256);
    assert_eq!(queue(146), 584);
    assert_eq!(queue(100_000), 1 << 16);
}

#[test]
fn adverts_name_built_in_datapod_types() {
    let imu = SensorAdvert::new("imu", 100.0).carries::<gearbox_api::datapod::robot::Imu>();
    assert_eq!(imu.types, ["datapod.imu.v1"]);
}
