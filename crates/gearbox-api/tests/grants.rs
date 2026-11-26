use gearbox_api::peerbus::SecretKey;
use gearbox_api::{HostBus, HostConfig, MachineAgent, MachineConfig};

fn machine(host: &HostBus, machine_id: &str) -> MachineAgent {
    let mut config = MachineConfig::new("test-grants", machine_id).with_minimal_links();
    config.ephemeral = true;
    config.trust = Some(host.trust().clone());
    MachineAgent::new(config, host.endpoint_id()).expect("machine")
}

#[test]
fn a_grant_reaches_the_host_and_machines_loaded_before_and_after_it() {
    let host = HostBus::new(HostConfig::new("test-grants", "test").ephemeral()).expect("host");
    let guest = SecretKey::generate().public();
    let early = machine(&host, "early");
    assert!(!early.agent.allows_peer(&guest));

    host.trust().allow(guest).expect("grant");
    let late = machine(&host, "late");
    for agent in [&host.agent, &early.agent, &late.agent] {
        assert!(agent.allows_peer(&guest), "{} misses the grant", agent.name());
    }
    assert_eq!(host.trust().members(), 3);

    drop(early);
    assert_eq!(host.trust().members(), 2);
}
