# Architecture

Open Car Firmware is an embedded Rust monorepo for the hardware controller (ESP32 / Raspberry Pi). It handles CAN bus reading/writing, BLE/WiFi/LTE connections, and OTA updates.

Related docs: [BLE](ble.md) · [CAN bus](can.md) · [LTE](lte.md) · [Vehicle commands](commands.md) · [Testing](testing.md) · [Releases & OTA](releases.md) · [Hardware setup](hardware-setup.md)

## Cargo workspace & xtask

### `core-interface`
The intermediary between transport layers (BLE/MQTT) and vehicle logic. Knows nothing about specific cars or boards. Uses Embassy throughout (`embassy_time`, `embassy_sync`, `embassy_executor`).

*   Defines 12 static `Channel`s as the inter-crate contract (see [Channels](#channels)).
*   Defines shared types: `Transport`, `InboundCommand`, `VehicleStatePayload`, `CanLogFrame`.
*   Defines pure-logic `#[embassy_executor::task]` functions: `process_ble_commands_task`, `process_mqtt_commands_task`, `route_responses_task`, `publish_state_task`, `publish_can_access_task`, `publish_command_availability_task`, `publish_can_bus_health_task`.
*   Exposes `pub fn passes_filter()`, `pub fn is_can_read_only()`, `pub fn set_can_read_only(bool)`, the CAN read-write policy (car identity, owner approval, dev lock; see [CAN](can.md#read-write-policy)), the CAN TX classes (`CanTxFrame`, `CommandAuthorization`; see [CAN](can.md#tx-classes)), phone trust and validation sessions (see [BLE](ble.md#phone-trust)), the secure channel's keys (the device identity and the client key registry, see [BLE](ble.md#device-identity)), and the SavvyCAN logging API (`is_can_logging`, `log_can_frame`, `run_can_log_session`).
*   Has 4 inner async helpers (`handle_ble_message`, `handle_mqtt_message`, `route_single_response`, `publish_single_state`) extracted from the task loops so they can be unit-tested without running an executor.
*   **`publish_single_state` is intentionally non-blocking:** state updates don't go through the TX queues. Each transport has a single-value slot (`BLE_STATE_TX`, `MQTT_STATE_TX`, embassy `Signal`s) that the newest update overwrites. This guarantees `publish_state_task` never stalls, keeping `VEHICLE_STATE_CHANNEL` always drainable and preventing a deadlock cascade through `state_update_task` and command-handler tasks, and a state update can never push a command response out of a queue.
*   Uses `#![cfg_attr(not(test), no_std)]` so host tests compile without a `no_std` target.
*   Internally organised into modules (`types`, `channels`, `can`, `can_log`, `dispatch`, `routing`, …); all public symbols are re-exported from `lib.rs`.

### Board crates (`board-esp`, `board-pc`)
Compiled as `rlib`. Each exports a single `pub fn start(spawner: &Spawner)` that spawns the `core-interface` tasks. Board crates have no knowledge of vehicle logic or protos — they only drive hardware peripherals (radio, CAN, LTE) by reading/writing the edge channels (`BLE_RX_CHANNEL`, `BLE_TX_CHANNEL`, `MQTT_RX_CHANNEL`, `MQTT_TX_CHANNEL`, and the `BLE_STATE_TX` / `MQTT_STATE_TX` state slots), and report each transport's link with `set_link_up` (see [Transport links](#transport-links-and-responses)).

### Vehicle crates (`cars/*`)
Compiled as `rlib`. Each exports 3 `#[embassy_executor::task]` functions: `handle_basic_commands_task`, `handle_advanced_commands_task`, and `state_update_task`. They read from `BASIC_CMD_CHANNEL` / `ADVANCED_CMD_CHANNEL`, write results to `CMD_RESP_CHANNEL`, and push state updates to `VEHICLE_STATE_CHANNEL`. They depend on `core-interface` for the channel statics and shared types, but never touch board code.

Vehicle crates that use CAN also export a `can_rx_task` (reads `CAN_RX_CHANNEL`) and a `pub static CAN_FILTERS: &[CanFilter]` that xtask passes to the board's CAN init functions.

### `cars/virtual-car` (`virtual-car-controller`)
A mock vehicle implementation used strictly for UI/UX testing without physical hardware. Contains real Embassy tasks and real proto encoding, just no CAN bus.

*   `VirtualCarState` is `pub` with `pub` fields and initialises with concrete defaults (`odometer: 0`, `is_driving: false`, `are_doors_locked: false`, `speed: 0`, `gear: Park`).
*   `pub fn tick_simulation(state: &mut VirtualCarState, tick: u64)` advances a 20-tick (≈ 100 s) drive cycle: ticks 0–4 ramp speed 0 → 80 kph, 5–9 cruise at 80 kph, 10–14 ramp 80 → 0 kph, 15–19 park at 0 kph. `gear` (`Gear::Drive` / `Gear::Park`) and `is_driving` are derived from `speed`; `odometer` increments by 1 km at tick 19; `are_doors_locked` is intentionally untouched (command-controlled only).
*   `state_update_task` calls `tick_simulation` on each 5-second fire while the simulation runs, so the app receives realistic-looking state updates without any CAN frames. The simulation exists only in debug builds and is switched on with `core_interface::set_simulation_enabled` (see [Vehicle commands](commands.md) for how).

### `.app_build` (ephemeral, xtask-generated)
The actual binary entry point. Generated fresh by `xtask` before every build from a `main.template.rs` file living in the board's folder. It is the only crate that imports both the board crate and the vehicle crate, wiring them together by spawning all tasks. It is excluded from the Cargo workspace.

## Dynamic builds (xtask)

`xtask` reads `config.toml`, resolves the board and vehicle crate paths, reads the vehicle's `contracts/.../meta.toml` to inject the `PLATFORM_ID` constant, and writes `.app_build/Cargo.toml` + `.app_build/src/main.rs` before invoking `cargo build`.

*   The `board` and `platform` values in `config.toml` can be overridden at the CLI with `--board` and `--platform`, e.g. `cargo xtask build --board pc`.
*   `--debug` produces an unoptimised build (no `--release`; default is release) for `build`, `flash` and `run`; `clippy` always lints the release build. The debug binary is what the VS Code probe-rs debugger launch config points at, and the only one with the vehicle simulation (`[debug] start_simulation`).
*   `--production` builds a release image: the generated `main.rs` calls `core_interface::declare_production_build()`, which removes the CAN dev write lock (see [CAN](can.md#read-write-policy)). Only the release workflow passes it; every other build is a development build and keeps the lock. It is independent of `--debug`.
*   **`config.toml` is gitignored.** It holds per-developer settings (WiFi credentials, CAN pins, etc.) and must never be committed. The tracked template is `config.toml.example`. On first invocation, if `config.toml` is absent and `config.toml.example` exists, xtask copies the example into place so a bare clone compiles without manual setup. This auto-copy only triggers for the default `"config.toml"` path — passing an explicit positional config path bypasses it.
*   For ESP builds, the generated `.app_build/Cargo.toml` carries `esp-radio = { version = "0.18.0", features = ["wifi", "ble", "unstable"] }` and `esp-storage = { version = "0.9.0", features = ["critical-section"] }` as **direct** dependencies so xtask can forward chip features as `esp-radio/{mcu}` and `esp-storage/{mcu}`; it also pins `esp-alloc = "0.10.0"`.
*   **`bitvec` patch (ESP):** the released `bitvec` 1.0 pulls in `radium`, which doesn't build for Xtensa (no 64-bit atomics), so the root `Cargo.toml` patches `bitvec` to a git rev. xtask copies that `[patch]` table into the generated `.app_build`/`.app_test_build` crates and deletes their `Cargo.lock` on every generation (ESP builder only) so the patch is always resolved afresh. The cost is that those builds aren't locked; both go away once a `bitvec` release with the fix ships (tracked with the reproducible-builds item in contracts#11).
*   All ESP-specific crate versions are sourced by xtask from `boards/esp/Cargo.toml`: direct deps use `[dependencies]`; versions needed only in the generated `.app_build` crate (e.g. `esp-backtrace`, `esp-bootloader-esp-idf`, `embedded-test`) live in `[package.metadata.xtask-only-deps]` so they are co-located with the crates they apply to.

### Template files
*   **`main.template.rs`:** Each board folder contains one with placeholder tokens (`{PLATFORM_ID}`, `{VEHICLE_CRATE_IDENT}`, `{CAN_TX_PIN}`, `{MQTT_TLS}`, etc.). xtask substitutes the tokens to produce `.app_build/src/main.rs`. Edit the template to change the entry-point structure; edit the builder (`xtask_builder.rs`) to change what gets substituted.
*   **`tests.template.rs` (ESP only):** `boards/esp/tests.template.rs` is the counterpart for on-hardware testing. xtask generates `.app_test_build/src/main.rs` from it, injects `{PLATFORM_ID}` and the contents of `boards/esp/tests/hardware.rs` (`{ON_HARDWARE_TESTS}`), then compiles and flashes via `probe-rs`. The template uses `embedded-test` with the Embassy executor. See [Testing](testing.md).

## Channels

**Channels are the contract.** No traits connect the board, vehicle, and core — only `static Channel` statics defined in `core-interface`. All crates are compiled independently and cooperate purely through these shared memory queues. All channels use `CriticalSectionRawMutex`.

| Channel | Direction | Type | Notes |
|---|---|---|---|
| `BLE_RX_CHANNEL` | board → core | `AppToDevice` | Raw inbound proto from BLE driver |
| `BLE_TX_CHANNEL` | core → board | `DeviceToApp` | Responses and system state to the BLE driver; only filled while the link is up |
| `BLE_STATE_TX` | core → board | `DeviceToApp` | Newest vehicle state for BLE (a `Signal`: one value, overwritten); sent after `BLE_TX_CHANNEL` |
| `MQTT_RX_CHANNEL` | board → core | `AppToDevice` | Raw inbound proto from MQTT driver |
| `MQTT_TX_CHANNEL` | core → board | `DeviceToApp` | Responses and system state to the MQTT driver; only filled while the session is up |
| `MQTT_STATE_TX` | core → board | `DeviceToApp` | Newest vehicle state for MQTT, basic only and throttled (a `Signal`); sent after `MQTT_TX_CHANNEL` |
| `SYSTEM_COMMAND_CHANNEL` | core → board | `SystemCommand` | BLE only; board handles restart (already answered by core, see [BLE](ble.md#restart)) and phone removal (the CAN read-write commands, `ListPairedPhones` and phone validation are handled in core) |
| `BASIC_CMD_CHANNEL` | core → vehicle | `InboundCommand` | From BLE and the secure channel (plain MQTT is rejected) |
| `ADVANCED_CMD_CHANNEL` | core → vehicle | `InboundCommand` | From BLE and the secure channel |
| `CMD_RESP_CHANNEL` | vehicle → core | `(Transport, CommandResponse)` | Transport tag routes response back |
| `SECURE_TX_CHANNEL` | core → transport | `(SessionHandle, DeviceToApp)` | Responses for a [secure channel](#secure-channel) session on the relay, for it to `seal`; never waited on. LAN sessions use a queue per connection inside core ([LAN direct](lan.md)) |
| `VEHICLE_STATE_CHANNEL` | vehicle → core | `VehicleStatePayload` | BLE gets full; MQTT and the secure channel (LAN) get basic only |
| `CAN_RX_CHANNEL` | board → vehicle | `CanFrame` | Hardware-received CAN frame |
| `CAN_TX_CHANNELS[bus_id]` | vehicle → board | `CanTxFrame` | Frame to transmit on that CAN bus, with its TX class (one queue per bus; see [CAN bus](can.md#tx-classes)) |
| `CAN_LOG_CHANNEL` | board → logger session | `CanLogFrame` | Raw (pre-filter) frames for the SavvyCAN logger, only filled while a client is connected; see [CAN bus](can.md#savvycan-logging) |

**`InboundCommand`** carries `{ message_id: u64, transport: Transport, source_device_id: Vec<u8>, bytes: Vec<u8>, authorization: Option<CommandAuthorization> }`; the authorization is set for a command from a phone validated in the car, and is what the vehicle needs to send the command's frames (see [BLE](ble.md#phone-trust)). The vehicle echoes the `Transport` tag back in `CMD_RESP_CHANNEL` so `route_responses_task` can route the response to the correct radio without the vehicle knowing anything about transports.

### Transport links and responses
A response goes back on the transport its command came in on. If that transport is gone, the response is dropped: the app re-reads the state, which stays the source of truth (contracts#7).

*   Each board driver calls `set_link_up(Transport, bool)`: the ESP BLE transport when a phone connects and when the connection closes, both MQTT drivers when the session is ready and when it ends. The PC BLE mock (HTTP, no connections) reports BLE up once at start. Links are down at boot.
*   Everything core queues on `BLE_TX_CHANNEL` / `MQTT_TX_CHANNEL` (responses, CAN access state, command availability) goes through `routing::send_to` / `try_send_to`, which drop the message while the link is down. Going down clears that transport's queue, so a message queued for one phone is never delivered to the next.
*   `send_to` (responses) waits for room while the link stays up, but gives up once the link goes down, even if another peer connected since (a per-link generation counter). Clearing the queue wakes it. So with no phone connected, `route_responses_task` never waits on BLE, and MQTT responses never queue up behind it.
*   While a phone is connected but not reading, a BLE response still waits for room, which holds MQTT responses behind it until the link drops.
*   A response the vehicle is still working on when its phone leaves isn't tied to that connection: if another phone connects before it is sent, that phone gets it. `CMD_RESP_CHANNEL` only carries the `Transport`.

### Duplicate commands
The app may resend a command with the same `message_id` after switching transport or reconnecting, and the broker redelivers an MQTT QoS 1 message it didn't see acknowledged. Both dispatchers drop a command whose (source, `message_id`) pair they saw in the last `DEDUPE_WINDOW_MS` (5 min, at most `DEDUPE_CAPACITY` = 16 entries, oldest forgotten first), without answering it (`dedupe.rs`). Heartbeats aren't commands and aren't remembered; `message_id` 0 (the proto default) never counts as a duplicate. The source is the transport-verified one: the BLE address, or a secure channel session's client ID, which for a phone is the same `ble:` ID, so a resend from BLE to the secure channel (or back) is caught. Plain MQTT has none, so its commands are keyed by `message_id` alone and only match each other.

**`platform_id`** is a CRC32 of the proto package name (e.g. `0xF7544D7E` for `opencar.cars.virtual_car.v1`), pre-computed and stored in `contracts/.../meta.toml`. xtask injects it as a compile-time constant into `.app_build/src/main.rs`. `core_interface::init(platform_id)` stores it in an `AtomicU32`; the dispatcher tasks validate every inbound message against it and silently drop mismatches.

**Read-only devices:** while the device is CAN read-only, both dispatchers answer `BasicCommandBytes` and `AdvancedCommandBytes` with a failed `CommandResponse` giving the reason instead of routing them (see [CAN](can.md#read-write-policy)). Over BLE they are then refused from a phone that isn't validated in the car (`REJECTED_NOT_VALIDATED`, see [BLE](ble.md#phone-trust)).

**Secure channel:** see [Secure channel](#secure-channel): vehicle commands get the same checks as over BLE for the session's client, and system commands are dropped.

**MQTT restrictions:** `SystemCommand` and `AdvancedCommandBytes` are restricted to BLE and silently dropped from MQTT. `BasicCommandBytes` are **rejected for now** as well: MQTT commands aren't authenticated (anyone the broker lets publish to the command topic, with credentials or a certificate that ship in the app, could send or replay one; TLS protects the link, not the commands), so `handle_mqtt_message` answers them with a failed `CommandResponse` saying so and never queues them to `BASIC_CMD_CHANNEL`. The gate is the `MQTT_COMMANDS_AUTHENTICATED` constant in `dispatch.rs`; remove it once MQTT commands are authenticated (contracts#8, firmware#16). State updates and heartbeats over MQTT are unaffected.

### Secure channel
The device side of the end-to-end encrypted channel ([contracts `docs/secure-channel.md`](https://github.com/OpenCarControls/contracts/blob/main/docs/secure-channel.md)): `Noise_IK_25519_ChaChaPoly_BLAKE2s` between an enrolled client and the device, the same on every transport that carries its frames. `noise.rs` implements the handshake (the device is the responder) and the cipher states from the Noise specification on `x25519-dalek`, `chacha20poly1305` and `blake2`, and its tests pass the contracts' `secure-channel-vectors.json` byte for byte. (`clatter`, a `no_std` Noise crate, was considered; the IK pattern alone is short, and doing it directly gives the explicit nonces and the fixed ephemeral keys the vectors need without its generic layers.) Its constants come from `[secure_channel]` in `transport.toml`, generated by the build script.

*   **Transports stay dumb.** A transport hands each received frame to `process_secure_frame(link, bytes)` with the `ChannelLink` it came on (its kind, `Lan` or `Relay`, and a connection number), sends back the reply it returns on that link, and reports a closed connection with `close_link`. All the crypto is in `core-interface`. The LAN goes through `lan.rs`, which wraps these per connection and also decides what each session is sent (see [LAN direct](lan.md)); the relay (firmware#122) will drain `SECURE_TX_CHANNEL`, sealing each message with `seal(session, msg)` (which also gives the link).
*   **Handshake rate.** At most `MAX_HANDSHAKE_INITS_PER_SECOND` (8) inits are processed per second, all transports together, checked before any X25519 work; the rest are dropped unanswered.
*   **Handshake.** A valid handshake init from a key in the registry (`client_for_key`, [BLE](ble.md#client-keys)) creates a session and is answered with the handshake response. An unknown key, or a failed handshake, gets no answer, and an init whose ephemeral key was seen recently is refused (a replay). The ephemeral key comes from the board's random source; without it, or without a device identity, the channel is off.
*   **Sessions** (`secure_channel.rs`) are RAM-only, keyed by session ID and link, at most `MAX_SESSIONS` (4) and `MAX_SESSIONS_PER_CLIENT` (2); a new one replaces the client's idlest session at its limit, else the idlest one. A session ends after `SESSION_IDLE_TIMEOUT_MS` without a valid frame, `MAX_SESSION_MS` after its handshake, after `MAX_SESSION_MESSAGES` frames one way, when its link closes, and when its client's key leaves the registry (checked on every frame and seal). A transport frame for a session the device doesn't have on that link is answered with an unknown session frame.
*   **Frames.** Transport frames carry an explicit counter (the nonce); a 64-wide replay window drops duplicates and counters too far behind, and is only updated once a frame decrypts. An empty plaintext is a keepalive.
*   **Identity and authorization.** Each `AppToDevice` a session carries is stamped with its client's ID (a phone's `ble:` ID) as `source_device_id`, whatever the client put there, and goes to `handle_secure_message`: every channel transport is the remote tier, so basic vehicle commands get the same checks as that phone over BLE (read-only, validated for this car, controller lease) and a `CommandAuthorization`, and advanced commands are refused with `REJECTED_UNAVAILABLE` (they need Bluetooth). Responses come back through the session (`Transport::Secure(SessionHandle)`, routed to its LAN connection's queue, or to `SECURE_TX_CHANNEL` for the relay). System commands are dropped: they stay BLE-only. The `MQTT_COMMANDS_AUTHENTICATED` gate only applies to plain MQTT, until MQTT carries only channel frames (firmware#122).
*   **Memory.** A session's table entry is about 200 bytes (`SESSION_BYTES`, in a static, not the heap). A handshake only allocates a few small buffers. `seal` builds a frame in one buffer, encrypted in place, and an inbound frame is decrypted into one buffer, so a message costs about its own size on the heap (up to 4 KB for the largest).

### Channel flow

```
BLE driver  ──BLE_RX──▶  core-interface  ──BASIC_CMD────▶  vehicle
            ◀─BLE_TX──                  ◀─CMD_RESP─────
            ◀─BLE_STATE_TX─             ◀─VEHICLE_STATE─
                         ──ADVANCED_CMD──▶
                         ──SYSTEM_CMD───▶  board

MQTT driver ──MQTT_RX─▶  core-interface  ──BASIC_CMD────▶  vehicle
            ◀─MQTT_TX─                  ◀─CMD_RESP─────
            ◀─MQTT_STATE_TX─

CAN driver  ──CAN_RX──▶  vehicle
            ◀─CAN_TX──
```

### MQTT driver resilience
Both board MQTT driver tasks (`board-pc` and `board-esp`) apply two rules to stay live under all broker conditions:

1.  **Inbound `try_send`:** When a PUBLISH arrives, the payload is forwarded to `MQTT_RX_CHANNEL` via `try_send` (not `.send().await`). Blocking here would deadlock if downstream tasks (`process_mqtt_commands_task` → `BASIC_CMD_CHANNEL` → vehicle → `CMD_RESP_CHANNEL` → `route_responses_task` → `MQTT_TX_CHANNEL`) are all simultaneously full, preventing the driver from draining its own outbound channel. A full `MQTT_RX_CHANNEL` logs a warning and drops the inbound command; the app can retry.
2.  **`abort()` skipped for broker `DISCONNECT`:** When the broker sends a `DISCONNECT` packet (e.g. `SessionTakenOver` from a duplicate `client_id`), `poll()` returns `Err(MqttError::Disconnect { .. })` while the TCP stream is still healthy. Calling `abort()` in this case panics inside rust-mqtt. The driver only calls `abort()` for IO/protocol errors, never for `MqttError::Disconnect`. Either way the session ends and the reconnect loop retries after 5 s.

## Board / core-interface contract

Embassy is used freely inside `core-interface`. Boards adapt to it — not the other way around.

**Task pattern:** `#[embassy_executor::task]` cannot take generic (`impl Trait`) parameters. The split is:
*   `core-interface` defines all `static Channel`s and `#[embassy_executor::task]` functions containing all protocol logic.
*   Board crates define thin **driver tasks** with concrete hardware types that read/write only the four edge channels (`BLE_RX/TX`, `MQTT_RX/TX`). These are the only hardware-specific tasks.
*   Vehicle crates define their own Embassy tasks that read/write only the four inner channels (`BASIC_CMD`, `ADVANCED_CMD`, `CMD_RESP`, `VEHICLE_STATE`).
*   `.app_build` spawns all tasks from all three layers in `main`.

**Per-subsystem approach:**
*   **CAN:** Vehicle crates define their filter list (`&'static [CanFilter]`). Board crates own all hardware; `CAN_RX_CHANNEL` and the per-bus `CAN_TX_CHANNELS` are the shared contract. Each board provides driver functions (`init_*` / `run_*_loop`) and async loop tasks that software-filter received frames against the vehicle's filter list. See [CAN bus](can.md).
*   **MQTT / networking:** `core-interface` logic uses `embassy-net::TcpSocket`. Each board provides an `embassy-net::driver::Driver` implementation (on ESP, `esp-radio` WiFi or PPP over an LTE modem with `embassy-net-ppp`, see [LTE](lte.md); tuntap shim on PC). The ESP MQTT driver takes whichever stack the build has and resolves the broker's hostname with the stack's DNS.
*   **BLE:** No single cross-platform embassy BLE abstraction exists. `core-interface` defines its own traits (e.g. `trait BleGatt`). ESP implements them with `esp-radio` + `trouble-host`; PC implements them as mocks. See [BLE](ble.md).

## Board-specific requirements

### ESP (`board-esp`)
*   Compiled as `rlib`. `esp-rtos` (Embassy executor + time driver), `esp-alloc` (global heap), `esp-backtrace`, and `RUSTFLAGS="-C link-arg=-Tlinkall.x"` all live in `.app_build`, not in `board-esp` itself, because they must be in the final binary crate.
*   xtask uses `+esp -Zbuild-std=core,alloc` for xtensa targets.
*   Embassy crate versions must match what `esp-rtos` uses (currently `embassy-executor = "0.10.0"`). In 0.10 the spawn API changed: task constructors return `Result<SpawnToken, SpawnError>` and `spawner.spawn()` returns `()` — pattern is `spawner.spawn(task(args).unwrap())`.
*   CAN driver loops run on **core 1** via `esp_rtos::start_second_core` (4-arg form: `cpu_ctrl`, `SoftwareInterrupt::<1>`, `&mut stack`, `closure`); comms and vehicle tasks run on core 0.
*   All ESP HAL, radio and peripheral-driver dependencies are behind an optional `hardware` Cargo feature; firmware builds (via xtask) enable it automatically. Without the feature, the crate compiles on the host for unit testing. Crates that build on any target (`core-interface`, `embedded-can`, `heapless`, `bt-hci`, `trouble-host`, `sequential-storage`) are unconditional, so pure logic that uses them (e.g. `compute_mcp_masks`, `to_core_frame`, the `StoredBond` flash format) is kept outside `#[cfg(feature = "hardware")]` blocks and host-tested.
*   WiFi/MQTT is wired against **`esp-radio 0.18.0`**. There is no shared radio controller — BLE and WiFi initialise independently.
*   `board-esp` enables esp-radio's `coex` feature: every ESP has a single 2.4 GHz RF front end, and without `coex` WiFi and BLE are not time-sliced and interfere with each other.
*   BLE: `ble::controller::BleConnector::new(peripherals.BT, ble::Config::default())` (2 args, no `init_radio()` call).
*   WiFi: `esp_radio::wifi::new(peripherals.WIFI, WifiControllerConfig::default())` returns `(controller, interfaces)`; use `interfaces.station` (not `.sta`); configure with `WifiModeConfig::Station(StationConfig::default().with_ssid(...).with_password(...))`.
*   **One uplink per build:** WiFi (`[network.wifi]`) or LTE (`[network.lte]`, needs a `[hardware.esp.modem]`; see [LTE](lte.md)). xtask generates the matching init as `net_stack` and spawns `mqtt_driver_task` on it. With both disabled, xtask omits the network constants and the `mqtt_driver_task` spawn from the generated `main.rs`; `ble_transport_task` is always spawned.
*   **LAN direct:** with `[network.lan] enabled = true` on a WiFi build, xtask enables `board-esp`'s `lan` feature (UDP and multicast in embassy-net) and spawns `start_lan` on `net_stack`: a task per connection and a spare, the UDP probe, and the address and mDNS task. An LTE build leaves it out. See [LAN direct](lan.md#esp-board).
*   **MQTT over TLS:** for a `mqtts://` broker xtask enables `board-esp`'s `mqtt-tls` feature (MbedTLS, about 540 KB of flash) and passes the certificates as `MQTT_TLS`; plain builds leave it out. See [MQTT over TLS](mqtt-tls.md).
*   With `embassy-net 0.9`, the stack handle is `Stack<'static>` and TCP sockets are created with `TcpSocket::new(*stack, ...)`.
*   In the final binary crate, `esp-rtos` must enable `features = ["embassy", "esp-radio", "esp-alloc"]`; omitting `esp-radio` leads to unresolved `esp_rtos_*` linker errors.
*   **Heap/stack tuning warning:** `esp_alloc::heap_allocator!(size = ...)` and the linker-defined CPU0 stack share the same SRAM budget. If heap is too small, esp-radio/RTOS task creation can panic with `Failed to allocate stack`; if heap is too large, CPU0 can hit stack-guard panics. Keep large BLE/network buffers (for example `HostResources`) in `StaticCell` instead of task locals, and for ESP32-S3 with the current task mix prefer around `160 * 1024` heap unless profiling indicates otherwise.
*   On the RISC-V chips (C3/C6) xtask also adds a 64 KB heap region in RAM reclaimed from the 2nd-stage bootloader (`#[esp_hal::ram(reclaimed)]`, a separate region from stack/heap), on top of the `83 * 1024` main heap.

### PC (`board-pc`)
*   Compiled as `rlib`. `embassy-executor` with `platform-std` + `executor-thread` features, `embassy-time` with `std` feature, and `critical-section` with `std` feature all live in `.app_build`. No `tokio` — embassy's std driver covers timing and critical sections.
*   CAN is implemented via SocketCAN (`socketcan` crate) using an `#[embassy_executor::task(pool_size = 4)]` per bus. Frame conversion between `socketcan` and `core-interface` types is extracted into `pub(crate) fn socketcan_to_core_frame` / `core_to_socketcan_frame` helpers for unit testing.
*   LAN direct (`lan_task`, with `[network.lan] enabled = true`) polls non-blocking std sockets (TCP, the UDP probe) from one Embassy task, and announces over mDNS with `mdns-sd`, which runs its own thread. See [LAN direct](lan.md).
*   `board-pc` is always `std`.

## `no_std` / test gating pattern
*   `core-interface` and all vehicle crates use `#![cfg_attr(not(test), no_std)]`.
*   `board-esp` uses `#![cfg_attr(not(test), no_std)]` — always `no_std` except during host tests. HAL deps are optional behind the `hardware` feature (enabled by xtask for firmware builds); only HAL-free code is available without it. The chip features (`esp32`, `esp32s3`, `esp32c3`, `esp32c6`) enable `hardware` plus that chip on every ESP dependency, for rust-analyzer.
*   `board-pc` is always `std` and has no Cargo features: it only ever builds for the host.
