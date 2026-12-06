# LAN direct

LAN direct lets the app reach the device on the local network with no server: it connects over TCP and runs the [secure channel](architecture.md#secure-channel) on that connection. The wire format (port, framing, discovery) is in the contracts' [`docs/lan.md`](https://github.com/OpenCarControls/contracts/blob/main/docs/lan.md); this page is how the firmware implements it.

## Configuration

```toml
[network.lan]
enabled = true
# port = 4734   # the contract's port when unset
mdns = true
```

Off by default. It is on the PC board only for now; ESP WiFi builds ignore it until firmware#121. An LTE build will never have it (one uplink per build).

## How it fits together

`core-interface/src/lan.rs` holds everything but the sockets, so boards stay dumb:

*   **Connection slots.** The board asks `lan_accept(now)` for a slot when a TCP connection arrives. There are `LAN_MAX_CLIENTS` (2) slots. When all are taken, a connection that hasn't completed a handshake loses its slot to the new one; when every connection has a session, the new one is refused, so someone else on the network can't push the phone off. The board closes a connection when `lan_should_close` says so (no handshake within `HANDSHAKE_TIMEOUT_MS`, all its sessions ended, or its slot was taken back) and reports every close with `lan_close`, which ends its sessions.
*   **Frames in.** The board strips the 2-byte length prefix (a length of 0 or above `MAX_FRAME_BYTES` closes the connection, `lan_frame_length_ok`) and hands each frame to `lan_receive_frame`, which runs the secure channel and the dispatcher, and returns the handshake response or unknown-session frame to send back.
*   **Frames out.** `lan_next_frame` (or `lan_try_next_frame` for a polling board) gives the next sealed frame for a connection, newest session first: command responses (a queue of 4 per connection, never waited on), then a system state with the session's client's command availability and `lan_address` (when the session starts, when either changes, and every `LAN_SYSTEM_STATE_REPEAT_MS` (5 s) even unchanged, which the app's receive timeout relies on), then the newest vehicle state, basic only like MQTT's (overwritten while unsent, so state never queues up; not throttled, the LAN is cheap). A client that handshakes again on the same connection moves to its new session.
*   **Permissions:** the LAN is the remote tier, like MQTT and the relay: being on the same network is no proof of being at the car. A validated phone may send basic vehicle commands; advanced commands are refused with `REJECTED_UNAVAILABLE` and always reported unavailable to the session; system commands stay BLE-only. A phone that isn't validated is told every command is unavailable.
*   **Address.** The board reports its `ip:port` with `set_lan_address` (and `None` when it has none). It goes out as `SystemState.lan_address` with the CAN access state over BLE, and to every LAN session, whenever it changes.
*   **UDP discovery.** The board hands each datagram on `LAN_UDP_DISCOVERY_PORT` to `lan_discovery_reply`, which checks the probe (length, magic, version, a key ID that is this device's or all zero), limits replies to `LAN_MAX_REPLIES_PER_SECOND`, and builds the reply to send back to the sender.
*   **mDNS.** `lan_mdns_txt()` gives the TXT records (`id`, the device key ID, and `v`); the board announces `LAN_MDNS_SERVICE` under `lan_mdns_instance_name` (the BLE name and the key ID's first four characters, so two devices with the same name stay apart), and again when its address changes. Nothing else is announced.

Nothing is served before the device has an identity: the handshake needs it, and the probe and mDNS name it.

## PC board

`board_pc::lan_task(port, name, mdns)` polls a non-blocking `TcpListener`, its connections and a UDP socket from one Embassy task, sleeping 5 ms when nothing moved, so a slow client never blocks the executor thread. It checks its IPv4 address every 30 s (the address the host would use to reach other machines; loopback isn't reported). mDNS uses the `mdns-sd` crate; if it can't start, the UDP probe and a manual address still work.

## Trying it

`tools/lan_client.py` plays the app's part. With the PC firmware running the virtual car and `[network.lan] enabled = true`:

```sh
python3 -m venv .venv && .venv/bin/pip install noiseprotocol==0.3.1
.venv/bin/python -I tools/lan_client.py setup          # pair, approve, validate, enroll (BLE mock)
.venv/bin/python -I tools/lan_client.py discover       # the UDP probe
.venv/bin/python -I tools/lan_client.py run --lock     # handshake, state, a door lock command
```

`setup` asks for the validation code the firmware logs (`the cluster shows the validation code ...`). The client's key and the device's public key are saved in `.lan-client.json` (gitignored). `run` without `--host` finds the device with the probe; it prints the handshake time, what the device sends, and the command's response.
