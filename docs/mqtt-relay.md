# MQTT relay

The MQTT relay lets the app reach the device from anywhere (LTE, another network) through any MQTT broker you run: a Mosquitto container, Home Assistant's Mosquitto add-on, a hosted broker. The broker only carries frames of the end-to-end encrypted [secure channel](architecture.md#secure-channel) between the app and the device, so it is **not trusted**: it can't read the state or send a command. The protocol (topics, client IDs, what the relay carries and how often) is in the contracts' [`docs/mqtt-relay.md`](https://github.com/OpenCarControls/contracts/blob/main/docs/mqtt-relay.md).

Nothing but secure channel frames is accepted from MQTT, and nothing else is published there: there is no plaintext MQTT any more. Older app builds lose remote access (Bluetooth still works).

Related docs: [Architecture](architecture.md) · [LAN direct](lan.md) · [LTE](lte.md)

## How the device uses the broker

The broker connection is the board's `mqtt_driver_task` (PC and ESP); everything else is in `core-interface`'s `relay.rs`.

*   **Identity.** The device connects with its device key ID as the MQTT client ID (`relay_client_id`) and subscribes to `opencar/{device_key_id}/d/+` (`relay_subscribe_filter`). Both come from the device identity made at first boot, so there is nothing to configure per device, and the app learns the key ID over BLE. Without an identity the driver waits.
*   **Inbound.** Each message on a device topic goes to `relay_receive_frame` with its topic. The topic's last level is the client's key ID; the secure channel drops a handshake whose key doesn't have it, and the reply goes to that client's topic, `opencar/{device_key_id}/c/{client_key_id}`. Messages on any other topic are ignored. The frame is dispatched like one from the LAN: a validated phone's basic commands reach the vehicle, advanced ones are refused with `REJECTED_UNAVAILABLE`, system commands are dropped except `GetStateKeyCommand` (see "Sealed retained state").
*   **Outbound.** The driver publishes whatever `relay_try_next_frame` gives it, before each poll: command responses (`SECURE_TX_CHANNEL`), then a system state when due (the session's command availability, the LAN address and the state key's epoch: when the session starts, when one changes, and every 30 s), then the basic vehicle state, throttled per session: at most once a second while the session had an inbound frame (the app's 15 s heartbeat) within 35 s, otherwise every 30 s. Only each client's newest session gets state. With no session nothing is published on the client topics. Last comes the sealed retained state (below), the only retained publication. Frames go out at QoS 1; frames the client can't take yet (four publications already waiting for their PUBACK), handshake replies included, wait in order for the next round (up to 8 replies).
*   **Broker sessions.** `relay_connect` starts a broker session once the broker accepted the subscription (if it refuses, the driver says so in the log and tries again a minute later); `relay_disconnect` ends it, and every channel session it carried with it. A client's next frame then gets an unknown session frame on its topic and it handshakes again.
*   **Dead connections.** On the ESP, a broker that leaves something unanswered for 30 s (a publication, a ping) is taken for gone, and the device connects again. Without a session the pings are the only traffic, so it can take about 85 s to notice.
*   **Uplink.** On an ESP build with WiFi and LTE, the driver connects over WiFi when the broker answers there and over LTE otherwise, and moves back to WiFi once it has been up for 20 s and the broker answers over it (see [LTE](lte.md#wifi-and-lte-together)). Each move is a new broker session.

## Sealed retained state

The device keeps a last-known state on the broker, which the app reads while the car can't be reached and polls in the background for notifications (contracts [`docs/sealed-state.md`](https://github.com/OpenCarControls/contracts/blob/main/docs/sealed-state.md)). It is `core-interface`'s `sealed_state.rs`, published by `relay.rs`:

*   **What.** The newest basic state, in a `DeviceToApp` with `wall_clock_ms`, sealed with XChaCha20-Poly1305 under the state key with a random nonce, published retained (QoS 1) on `opencar/{device_key_id}/state`. It doesn't depend on sessions.
*   **When.** Right after each broker session starts, when the basic state changed (at most once a minute, the newest wins), every 15 minutes while unchanged, and at once after the key rotates. Only while the device [knows the time](#wall-clock) and has a state from the vehicle: nothing is queued while the broker is unreachable. The driver calls `relay_try_next_frame` after every poll, so the time-driven publications need no wake-up.
*   **No client left.** Once the last client key is removed, the device publishes an empty retained message on the topic, which removes the state from the broker, and publishes nothing more until a client enrolls.
*   **The state key** is 32 random bytes and an epoch. It is made when the first client enrolls and rotated (a new key, epoch + 1) whenever a client key is removed or replaced (a phone removed, the phones cleared, the bond reset, a phone pairing again or enrolling another key), so a removed phone can't read what comes after. It is stored with the [client keys](ble.md#client-keys), in the same blob, and survives the last client: its epoch never goes back. An enrolled client gets it with `GetStateKeyCommand`, over BLE or through a secure channel session (the only system command the channel carries); a phone without a key is refused with `REJECTED_NOT_VALIDATED`. `SystemState.state_key_epoch` carries the epoch over BLE and to every session, so a connected app fetches the new key after a rotation.
*   **Broker ACL.** The device needs write access to its state topic, and each phone read access (see "Broker setup").

## Wall clock

`DeviceToApp.wall_clock_ms` (the Unix time) is set on every message once the device knows the time, and the sealed state waits for it (`core-interface`'s `wall_clock.rs`: the board reports a reading with `set_wall_clock(unix_ms, uptime_ms)`, then the time runs on the uptime clock). Readings before 2025 are a clock that was never set and are ignored. `timestamp_ms` stays the uptime.

*   **ESP on WiFi:** SNTP from `pool.ntp.org` (`boards/esp/src/sntp.rs`) once WiFi is up, then every 6 hours, every minute until one works. The request carries 8 random bytes that the reply has to echo.
*   **ESP on LTE:** the network's time from the modem (`AT+CTZU=1`, then `AT+CCLK?` once registered, at each bring-up). Some networks don't send it; the device then has no time over LTE alone, and logs it.
*   **PC:** the system clock, at start.

SNTP and the network's time aren't authenticated. A wrong clock can only make the app ignore the sealed state or show it as older than it is, never make an old state look new (see "Freshness" in the contracts doc). The time isn't used for certificate dates (see "Limits").

## Broker settings

The broker is set from the app over BLE, so nothing about it has to be compiled in (the contracts' [`docs/mqtt-relay.md`](https://github.com/OpenCarControls/contracts/blob/main/docs/mqtt-relay.md), "Broker settings"). `core-interface`'s `mqtt_broker.rs` holds the settings; the board drivers only read them.

*   **Commands.** `SetMqttBrokerCommand`, `SetMqttClientCertificateCommand` and `ClearMqttBrokerCommand` are handled by the BLE dispatcher, from a phone validated for the identified car only (`REJECTED_NOT_VALIDATED` otherwise). The secure channel drops them like every system command. Anything invalid (the URL, a size over `[mqtt.broker_settings]`, a certificate or key that isn't DER, a missing or extra trust mode, `mqtt://` on a build with LTE, `mqtts://` on a build without TLS) is refused with a `MqttBrokerRefusal` and changes nothing. Whether the client key matches its certificate shows when connecting (`TLS_FAILED`).
*   **Applied at once.** Valid settings are stored and the driver reconnects with them, without a reboot and without trying them first. It waits until they have stayed the same for 1.5 s (`MQTT_BROKER_SETTLE`), since one save in the app is two commands (the broker, then its client certificate). The app follows `SystemState.mqtt_broker` (sent with the access state over BLE, when it changes and every 5 s) to see whether they work.
*   **Built-in broker.** `[network.mqtt] broker_url` is now a development default, used while nothing is set over BLE (`MQTT_BROKER_SOURCE_BUILT_IN`). Leave it empty for none: the relay then stays off until the app sets a broker.
*   **Stored.** ESP: in their own four flash sectors, before the short-boot count (see [BLE](ble.md#persistence-power-cycle)), as chunks and a count, rewritten on each change. PC: in `[hardware.pc] mqtt_broker_file` (hex, owner-readable only). They hold the broker's password and the client key, which are never reported back or logged.
*   **Cleared** by `ClearMqttBrokerCommand` (back to the built-in broker), by the bond reset by power-cycling, and by erasing the flash.
*   **Status.** The driver reports each connection's outcome (`MqttBrokerConnection`): no network, connecting, connected, unreachable (DNS, TCP, or a broker that stopped answering), certificate not trusted, another TLS failure, login refused (CONNACK "bad user name or password" or "not authorized"), or refused (another CONNACK reason, or the subscription refused by the ACL). A failure stays reported while it retries.

### Trusting the broker

Every `mqtts://` broker is verified; there is no mode without verification.

| Trust | ESP (MbedTLS) | PC (rustls) |
|---|---|---|
| Public roots | The roots in `boards/esp/roots/` (Let's Encrypt, Google Trust Services, Amazon, DigiCert G2, USERTrust), in flash. The verify callback finds the root that issued the top of the broker's chain by its subject, parses only that one, and checks the signature; the name is checked as usual. | Mozilla's roots (`webpki-roots`). |
| CA certificate | The CA as the session's CA chain, and the name. | The CA as the only root, and the name. |
| Pinned key | The verify callback compares the SHA-256 of the broker certificate's public key (`pk_raw`) with the pin; the chain and the name aren't checked. | A custom verifier does the same, and still checks the handshake signatures. |

The verify callback needs `mbedtls-rs` 0.4: 0.2 had none in its API.

## Configuration

`[network.mqtt]` in `config.toml`:

```toml
[network.mqtt]
broker_url = ""                              # none: set it from the app. Or a development default:
# broker_url = "mqtt://192.168.0.100:1883"   # or mqtts://broker.example.com (port 8883 unless given)
tls_support = true                          # ESP: build TLS in (about 540 KB). Required with LTE.
auth_mode  = "basic"                        # none, basic or mtls
username   = "my-car"                       # auth_mode = "basic"
password   = "secret"

# TLS (mqtts://)
ca_cert_file     = "certs/ca.pem"           # the CA the broker's certificate chains to
client_cert_file = "certs/my-car.pem"       # auth_mode = "mtls": this device's certificate
client_key_file  = "certs/my-car.key"       # its private key, unencrypted
```

TLS and broker authentication are optional hardening, not the security model: they keep strangers off your broker and hide from the network which phones talk to the device. Every combination works on WiFi:

| `broker_url` | `auth_mode` | What the device does |
|---|---|---|
| `mqtt://` | `none` | Plain TCP, no credentials. |
| `mqtt://` | `basic` | Plain TCP with the username and password, which the network can see. xtask notes it. |
| `mqtts://` | `none` / `basic` | TLS, verifies the broker, then sends the username and password (if any) inside TLS. |
| `mqtts://` | `mtls` | TLS, verifies the broker, presents its certificate. `username` and `password` are ignored and not compiled in. |

A build with LTE requires TLS: xtask refuses `tls_support = false` and a `mqtt://` built-in broker there, and the device refuses a `mqtt://` broker set over BLE.

xtask refuses `mtls` with a `mqtt://` URL, an unknown `auth_mode`, a malformed URL, and a `mqtts://` URL without `ca_cert_file`, and checks that every file it needs exists. Paths are relative to the firmware directory (`certs/` is gitignored) or absolute. All files are PEM; the CA file and the certificate file may hold a chain. `client_id` is no longer used (xtask warns if it is still set).

Use the broker's DNS name in `broker_url`, the name its certificate is issued for. The device resolves it over DNS, on WiFi and on LTE.

## Where the certificates live

Set over BLE, the CA and the client certificate and key are stored in flash (DER), see "Broker settings". The built-in broker's PEM files are compiled into the image (`MQTT_TLS` in the generated `main.rs`, a `core_interface::MqttTls`). Either way, anyone who can read the device's flash can read the client key, so give each device its own certificate, and revoke it at the broker (by removing its ACL entry) if a device is lost. Most brokers only need a username and password.

## Making certificates

Use your own CA, not a public one: the broker should trust only certificates you issued. ECDSA P-256 keys are much faster than RSA on the ESP. With OpenSSL:

```bash
mkdir -p certs && cd certs

# The CA. Keep ca.key offline: whoever has it can mint certificates for your broker.
openssl req -x509 -newkey ec -pkeyopt ec_paramgen_curve:prime256v1 -nodes \
  -keyout ca.key -out ca.pem -days 3650 -subj "/CN=Open Car Controls CA" \
  -addext "basicConstraints=critical,CA:TRUE" -addext "keyUsage=critical,keyCertSign,cRLSign"

# The broker: its DNS name in the subjectAltName.
openssl req -newkey ec -pkeyopt ec_paramgen_curve:prime256v1 -nodes \
  -keyout broker.key -out broker.csr -subj "/CN=broker.example.com"
openssl x509 -req -in broker.csr -CA ca.pem -CAkey ca.key -CAcreateserial -days 825 \
  -extfile <(printf "subjectAltName=DNS:broker.example.com\nextendedKeyUsage=serverAuth") \
  -out broker.pem

# One per device: the CN is the broker username, e.g. the device key ID.
openssl req -newkey ec -pkeyopt ec_paramgen_curve:prime256v1 -nodes \
  -keyout my-car.key -out my-car.csr -subj "/CN=my-car"
openssl x509 -req -in my-car.csr -CA ca.pem -CAkey ca.key -CAcreateserial -days 825 \
  -extfile <(printf "extendedKeyUsage=clientAuth") -out my-car.pem
```

Make one for each phone the same way (CN `phone-<name>`, see the app's docs).

## Broker setup

Any MQTT 5 broker works. The simplest is a Mosquitto container on your network with a password file, or Home Assistant's Mosquitto add-on with a user for the device and one per phone.

A broker that others can reach should keep each client to its own topics. A Mosquitto ACL (`acl_file`), with one user per device (its device key ID, which the app shows) and per phone:

```conf
# The device
user 1e1c177be4a37ca2c0ea
topic read  opencar/1e1c177be4a37ca2c0ea/d/+
topic write opencar/1e1c177be4a37ca2c0ea/c/+
topic write opencar/1e1c177be4a37ca2c0ea/state

# A phone (its client key ID is in the app's relay settings)
user phone-michael
topic write opencar/1e1c177be4a37ca2c0ea/d/6c9a288323521dc27247
topic read  opencar/1e1c177be4a37ca2c0ea/c/6c9a288323521dc27247
topic read  opencar/1e1c177be4a37ca2c0ea/state
```

With mTLS, have Mosquitto take the username from the certificate (`mosquitto.conf`):

```conf
listener 8883
cafile   /etc/mosquitto/certs/ca.pem
certfile /etc/mosquitto/certs/broker.pem
keyfile  /etc/mosquitto/certs/broker.key
tls_version tlsv1.2
require_certificate true
use_identity_as_username true
allow_anonymous false
acl_file /etc/mosquitto/acl
```

**When the ACL is wrong**, the device connects and logs `MQTT: relay ready`, but the app says the device isn't answering. Mosquitto accepts a subscription its `acl_file` doesn't allow and then delivers nothing, so the device can't notice a missing `read` rule. A missing `write` rule shows in its log as a rejected publication.

To watch the relay from a computer (you only see ciphertext):

```bash
mosquitto_sub -h 192.168.0.100 -u phone-michael -P secret -t 'opencar/+/c/#' -v
```

The sealed retained state stays on the broker after the device goes offline; this prints the one it holds (a frame starting with `04`), or nothing:

```bash
mosquitto_sub -h 192.168.0.100 -u phone-michael -P secret -t 'opencar/1e1c177be4a37ca2c0ea/state' -C 1 -W 3 | xxd | head -3
```

## On the device

*   **ESP:** MbedTLS through `mbedtls-rs` 0.4, from its prebuilt libraries with software crypto (no chip feature, so it doesn't depend on esp-hal). It is behind `board-esp`'s `mqtt-tls` feature, which xtask turns on for every build with an uplink unless `tls_support = false`: it adds about 540 KB of flash. The handshake allocates its buffers from the heap (two 16 KB records plus the handshake state), each in one piece, so a fragmented heap can fail it with more than that free in total. The device logs the free heap and the largest block it can allocate after each handshake and each failure (`MQTT: TLS established, … B heap free, … B in one block`). A handshake during which any allocation failed is reported as `OUT_OF_MEMORY`, whatever MbedTLS returns: besides `MBEDTLS_ERR_SSL_ALLOC_FAILED`, running out while copying the broker's chain shows up as an untrusted certificate. The device knows through esp-alloc's allocation hook (`alloc-hooks`). after three in a row the device restarts, writing what it still has to store first, since on the ESP32-C3 a fragmented heap was seen to fail every later handshake until a reset. TLS 1.2 and 1.3 are offered. RISC-V builds (ESP32-C3/C6) need Rust 1.100 or newer: `mbedtls-rs` uses `wcslen`, which older `compiler_builtins` lack, and xtask stops an older build with a message.
*   **PC:** rustls with ring, always built in.
*   Both log a failed handshake with its reason (on the ESP, MbedTLS's verify flags), report it to the app, and retry like any other failed connection. Bad TLS settings (a certificate that doesn't parse) are reported as `TLS_FAILED` and retried, never replaced by plain TCP. With TLS 1.3, a broker that wants a client certificate rejects a missing one only after the client has finished its side of the handshake, so the device sees an established TLS session and then a refused or dropped MQTT CONNECT, reported as `UNREACHABLE` rather than `TLS_FAILED`.
*   The secure channel's own cost (Noise, ChaCha20-Poly1305, BLAKE2s, protobuf) is shared with the LAN; the relay adds only its driver.
*   The TCP and TLS stacks get their randomness from the hardware RNG, which is a true random source while the radio runs (BLE always does).

## Limits

*   **Certificate dates aren't checked on the ESP.** It has no clock when it first connects (the [wall clock](#wall-clock) may come later, or never on LTE), and the prebuilt MbedTLS is built without date checks, so an expired or not-yet-valid certificate is accepted (chain, signature and hostname are still checked). Revoke a certificate at the broker (its ACL entry), not by letting it expire. This only matters for who may use the broker: what reaches the car is decided by the secure channel. Checking dates would need MbedTLS built from source with its `hook-wall-clock` feature, fed by the wall clock. The PC checks dates.
*   **No hardware crypto on the ESP:** MbedTLS's hardware hooks need a newer esp-hal, held back until esp-radio supports it. A handshake takes noticeably longer than on a PC; it happens once per connection.
*   **No session resumption:** each reconnect does a full handshake.
*   **Flash size:** the prebuilt libraries carry features the device doesn't use (DTLS, a TLS server, X.509 writing). A from-source build with only the client parts would be much smaller, but needs a C cross-compiler in the build.
