# botsim-mqtt

botsim's messages as VDA 5050 over an MQTT broker: the robots' side (`Robots`, one
connection for each robot, because the last will belongs to a connection) and the
fleet server's side (`Fleet`, one connection for all). The translation of the
messages is [botsim-vda](../vda/README.md)'s; this crate has the JSON, the topics and
the connections. The MQTT client is [`rumqttc`](https://crates.io/crates/rumqttc),
over plain TCP.

## Running it in botsim

A scenario with an `[mqtt]` section runs through your broker; its keys are in
[botsim-scenario](../scenario/README.md#mqtt). Two examples:
`scenarios/mqtt/ring_mqtt.toml` (botsim's own controller) and
`scenarios/mqtt/ring_robots_only.toml` (your controller; only the robots run here).

Without a broker of your own, start the example one on this machine (127.0.0.1:1883, the
default) in a second terminal:

```sh
cargo run --release -p botsim-mqtt --example broker
cargo run --release -p botsim -- scenarios/mqtt/ring_mqtt.toml
```

## Topics

`interfaceName/v3/manufacturer/serialNumber/topic`, with QoS 0, and 1 for
`connection`, which is retained.

| Topic | From |
|---|---|
| `state`, `factsheet`, `connection` | the robots |
| `order`, `instantActions`, `responses`, `zoneSet` | the fleet controller |

With `version = "2.1"` the robots speak VDA 5050 2.1: the topics start with `v2`, the
messages are converted (what differs: the documentation of the `v21` module), and the
robots take `order` and `instantActions` only. botsim's own controller speaks 3.0.1.

## Tests

The tests run a broker inside themselves:

```sh
cargo test -p botsim-mqtt
```
