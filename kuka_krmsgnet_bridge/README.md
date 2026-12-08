# KRMsgNet bridge

This package receives KRMsgNet UDP messages from a KUKA controller and publishes them as
`kuka_driver_interfaces/msg/KRMsgNetEvent` ROS 2 messages.

## KRMsgNet configuration

The KRMsgNet sender must use this exact default message format:

```text
%HostName%; %Robname%; %MessageTime:MM/dd/yyyy HH:mm:ss%; %ModuleName%; %LocaleMessage%; %MessageNo%; %MessageType%; %EventType%
```

The parser is intentionally limited to this format. Custom message formats are not supported.

The KRMsgNet remote IP and port must match the ROS 2 host and the configured
`port` parameter.

### Multiple robots

Multiple robots can be handled in either of the following ways:

- Use one bridge when all robots send to the same configured `port`. Events from
  every robot are published on the same topic and can be distinguished by the
  controller hostname and robot name in each message.
- Run a separate, namespaced bridge for each robot. Give every bridge a unique
  `port` and configure each robot to send to that bridge's port.

## Usage

Build the workspace and source its environment, then start the bridge:

```bash
ros2 launch kuka_krmsgnet_bridge kuka_krmsgnet_bridge.launch.py
```

Received events are published on:

```text
/kuka_krmsgnet_bridge/events
```

By default, every parsed event is published except message number 414 and
5001, which are emitted repeatedly and can spam the topic. The
blocklist can be changed with the `message_number_filter` parameter.

Inspect events with:

```bash
ros2 topic echo /kuka_krmsgnet_bridge/events
```

## Parameters

The default configuration is available in `config/kuka_krmsgnet_bridge.yaml`.

| Parameter | Default | Description |
| --- | ---: | --- |
| `port` | `65000` | UDP port used by the KRMsgNet sender. |
| `message_number_filter` | `[414, 5001]` | Message numbers to suppress. An empty list publishes all parsed events. |

To use another parameter file:

```bash
ros2 launch kuka_krmsgnet_bridge kuka_krmsgnet_bridge.launch.py \
  config:=/path/to/kuka_krmsgnet_bridge.yaml
```
