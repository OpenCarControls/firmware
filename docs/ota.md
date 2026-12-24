# Firmware updates over Bluetooth

The app updates the device over BLE: it downloads a release, sends it, and the device checks it, restarts into it and keeps it only if it works. The messages, limits and rules are the contract's: [firmware update](https://github.com/OpenCarControls/contracts/blob/main/docs/firmware-update.md). This page is about the device's side.

A device can be updated when its chip has a bootloader in `boards/esp/bootloader/` (ESP32-C3) and its firmware trusts at least one key. The others report `FirmwareState.update_supported = false` and keep espflash's bootloader and flash layout. So does a `--debug` build, which is too large for a slot.

## Who does what
*   **`core-interface/src/firmware_update.rs`** decides: who may update, whether the car is in park, whether the manifest is genuine and meant for this device, and which piece comes next. It hands the board one `FirmwareOp` at a time (erase and write, hash, activate) and answers the phone once the board reports it done.
*   **`boards/esp/src/ble/firmware_slots.rs`** does the ops. The BLE task owns the flash, so they run there, between the bond and settings writes. An op cut short by the end of a connection is done again: each can be repeated.
*   **The bootloader** starts the selected slot, and goes back to the other one when a new firmware wasn't confirmed.
*   The PC board has no slots and refuses updates.

## Flash layout
`boards/esp/partitions.csv`, for 4 MB of flash: two firmware slots of the same size, the record of which one to start (`otadata`), and the settings at the end of the flash (see [Persistence](ble.md#persistence-power-cycle)). An update writes only the slot that isn't running and `otadata`, so the bonds and settings stay.

**The layout and the bootloader can't be updated over Bluetooth.** Changing either means flashing every device over USB again.

The image has to fit in a slot. Release builds are optimised for size with link-time optimisation for that reason (`boards/esp/xtask_builder.rs`), and `cargo xtask package` prints the room left and fails when there is none.

## Is the car parked?
The vehicle crate reports it about once a second with `core_interface::report_car_parked`: `Some(true)` in park, `Some(false)` when the car is awake and not known to be in park, `None` when it hears no car. Only `Some(false)` refuses an update. It is checked when the update starts and again before the device restarts.

*   **E-GMP:** any gear other than Park counts as not parked, also after the bus went quiet. A car that is awake and whose gear isn't known yet counts as not parked.
*   **Virtual car:** its simulated gear.

A new vehicle crate has to report it: until it does, it counts as hearing no car, which allows updates.

## Rollback
The first boot of a new firmware is a trial. It is confirmed after 20 s of running (`TRIAL_S`), which marks the slot valid. Any reset before that makes the bootloader go back to the previous slot: a panic, a power cut, or the boot watchdog. If the confirmation can't be written to flash, it is tried again every 5 s until the boot watchdog resets the device.

The **boot watchdog** (the RTC watchdog, 60 s) is started first thing in `main` and stopped once the BLE task has read the slots, or at the confirmation for a firmware on trial. A firmware that hangs while starting then rolls back too, instead of needing a cable. The bootloader has its own watchdog for an image that doesn't even reach `main`, and refuses one that isn't valid.

`FirmwareState.rolled_back` is set while the selected slot isn't the running one. It stays until the next update.

## Moving to another car
The vehicle platform is compiled in, so moving a device means installing another platform's firmware. The settings range holds the platform it was written for. On another platform's first boot the device doesn't load the CAN read-write approval and the validations, but leaves them in flash until the firmware is confirmed, so a rollback finds the old car's still there. An approval or a validation made during the trial is only held in memory (`BondStore::keep_other_car`). The confirmation then replaces them with what the user set for the new car meanwhile, if anything, and records the new platform. Bonds, identity, client keys, Wi-Fi and broker settings are kept.

## Keys
A build only accepts packages signed with a key it carries:

| Build | Accepts |
| --- | --- |
| `--production` | The release key |
| Any other | The release key and the developer's own key |

*   **Release key:** its public half is `boards/esp/release-key.pub`, in hex. Its private half is the `OPENCAR_FIRMWARE_SIGNING_KEY` secret of the release workflow. **Losing it means no device in use can be updated over Bluetooth any more; leaking it lets anyone sign firmware for them.** Keep an offline copy. Without `release-key.pub`, release builds can't be updated and releases have no update package.
*   **Development key:** `.firmware-dev-key`, made on the first build and gitignored. A device running your build accepts what your workspace signs.

The development key needs no setup. To make the release key, once, as the maintainer:

1.  `cargo xtask keygen ~/open-car-release.key` writes the private half to that new file (give a path outside the repo) and prints the public half.
2.  Put the public half alone in `boards/esp/release-key.pub`.
3.  `gh secret set OPENCAR_FIRMWARE_SIGNING_KEY --repo OpenCarControls/firmware < ~/open-car-release.key`. Do this before the public half is on `main`: the release workflow fails without the secret.
4.  Copy the file's content to a password manager and to an offline copy, then delete the file. GitHub never shows a secret again.

Firmware from before updates over Bluetooth was never signed, so it can't be installed this way, only over USB. Every release since the key exists can itself be updated.

Any signed version installs, older ones too: the device doesn't compare versions. The app offers older versions only with its developer options on.

## Making a package
```
cargo xtask package --platform egmp --version 1.2.3
```
builds the release profile and writes to `dist/`:

*   `open-car-<platform>-<profile>-v<version>.bin`: the whole flash image, to flash over USB (see [Releases](releases.md)).
*   `open-car-<platform>-<profile>-v<version>.ocfw`: the signed update.

Without `--version` it is `0.0.0-dev+<commit>`, which the app takes as older than any release. `--production` signs with the release key and needs a `--version`.

## Testing an update
1.  Flash a development build: `cargo xtask flash`. It also writes the bootloader and the partition table, and starts from the first slot. A device flashed before they existed needs this once.
2.  Make two packages with different versions.
3.  Serve them to a debug build of the app (its `docs/firmware-update.md`).

To see a rollback, package a firmware that panics or loops before the 20 s are over.
