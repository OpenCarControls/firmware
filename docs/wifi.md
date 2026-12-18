# WiFi

The device joins one WiFi network, which the app sets over Bluetooth, usually from the vehicle setup wizard. Nothing about it is compiled into the firmware: until a phone sets a network, WiFi is off. The wire format (commands, status, scan, limits) is in the contracts' [`docs/device-network.md`](https://github.com/OpenCarControls/contracts/blob/main/docs/device-network.md); this page is how the firmware implements it.

Related docs: [LAN direct](lan.md) · [MQTT relay](mqtt-relay.md) · [LTE](lte.md) · [BLE](ble.md)

## Configuration

```toml
[network.wifi]
enabled = true   # the default
```

`enabled` only decides whether WiFi is built in, for an LTE-only build short of RAM. The SSID and the password are no longer in `config.toml`: xtask warns about an old `ssid` or `password` and ignores it. The PC board uses its host's network and has no WiFi of its own.

## How it fits together

`core-interface/src/wifi.rs` holds everything but the radio, so the board stays dumb:

*   **Commands.** `SetWifiNetworkCommand`, `ClearWifiNetworkCommand` and `ScanWifiNetworksCommand` are BLE only, from a phone validated in the car, like the broker settings. The dispatcher checks the SSID (1 to 32 bytes) and the password (empty for an open network, a WPA passphrase of 8 to 63 printable ASCII characters, or 64 hex digits) and refuses anything else with a `WifiRefusal`, keeping the old network. Without a password, the stored one is kept if the SSID is the same, and refused otherwise. Setting the network already set changes nothing, so it doesn't drop the connection.
*   **The board's side.** The board says it has WiFi with `set_wifi_supported(true)` at boot (without it, `SystemState.wifi` isn't sent and the commands answer `NOT_SUPPORTED`). Its WiFi task waits for `wifi_network_ready()` (the stored network restored), joins the network `take_wifi_network()` returns (which also clears a pending change), reports how it goes with `set_wifi_connection`, and joins again when `wifi_network_changed()` fires.
*   **Scans.** `ScanWifiNetworksCommand` queues its `message_id` (up to 4 at once) and wakes the board's WiFi task (`wifi_scan_requested()`). The task scans and hands what it found to `finish_wifi_scan`, which answers every queued request: hidden networks left out, one entry per SSID (a supported access point before an unsupported one, then the strongest), strongest first, at most 20.
*   **Status.** `wifi_state()` (SSID, password set, connection, and the signal and IPv4 address while connected) and `lte_state()` (from the modem task, see [LTE](lte.md#status)) go out over BLE with the CAN access state, when the app subscribes and whenever they change. Never through the secure channel.
*   **Storage.** The board stores `encode_wifi_network()` (a format version, the SSID and the password) whenever `wifi_network_to_store()` hands it a change, and gives it back with `restore_wifi_network` at boot. The password is never logged or reported.

## ESP board

`board_esp::init_wifi` starts the radio in station mode and spawns `wifi_connection_task` (`boards/esp/src/network.rs`):

*   **No network set:** WiFi stays idle (`NOT_CONFIGURED`), but the station runs, so it can still scan.
*   **Joining:** an open network accepts any security; with a password the device asks for at least WPA. Once joined it waits up to 20 s for a DHCP address before it reports `CONNECTED` with the address and the signal (refreshed every 30 s). A failed join is reported from its disconnect reason: no access point (`NOT_FOUND`), a failed authentication or a 4-way handshake that timed out (`WRONG_PASSWORD`, which is how access points answer a wrong password; on a network with a password, an expired or left authentication too, which is how some Android hotspots answer one), anything else `FAILED`. The device retries every 5 s, so a network that comes back in range is joined without the app.
*   **A change:** a new or cleared network leaves the current one at once. A join that has started finishes first (a few seconds), and its result isn't reported, since it is about the old network.
*   **Scans** run between attempts and while connected (a 10 s limit); a join isn't interrupted by one. ESP32 radios are 2.4 GHz only.
*   **Flash:** the network is an item of the access range (`BondStore`, see [BLE](ble.md#bond-persistence)), next to the approval and the client keys. The bond reset by power-cycling erases it, with the broker settings.

LAN direct runs on the WiFi stack whenever the device has an address on it (see [LAN direct](lan.md)).
