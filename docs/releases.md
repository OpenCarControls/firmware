# Releases & flash images

## Versioning & CI/CD
*   **Independent crates:** managed via `release-plz` (not implemented yet, waiting for at least one car implementation to work). Changes to the core cascade safely to vehicle crates.
*   **Tagging:** prefixed tags (e.g. `car-virtual-car-v0.2.1`).
*   **Release workflow (`auto-release.yml`):** on every push to `main`, each platform with changes since its last tag (in `cars/<platform>/`, or in what every platform is built from: `SHARED_PATHS` in the workflow) gets a new `car-<platform>-v<semver>` tag, bumped from the conventional commits. Several platforms can be tagged on the same commit.
*   **Release assets:** `checksums.sha256` and, per hardware profile in `hardware-profiles/`, what `cargo xtask package --production` makes: `open-car-<platform>-<profile>-v<version>.bin`, the whole flash image, and `.ocfw`, the signed update the app sends to the device (only for the chips that [can be updated](ota.md), and once there is a release key). The app finds a release by its tag and this file name, so don't change either. Pins, LEDs and the CAN transceiver are specific to each device, so there is no generic per-MCU image; releasing for a new device means adding its profile. Profiles with fewer CAN buses than the platform needs are skipped (`.github/scripts/release_profiles.py`). The PC board isn't released.
*   Release images are built from `config.toml.example` with only `hardware_profile` changed, so they carry its placeholder WiFi and MQTT settings.

## Updates over Bluetooth
See [Firmware updates](ota.md) for how a device is updated, the signing keys and the flash layout. The release workflow needs the `OPENCAR_FIRMWARE_SIGNING_KEY` secret as soon as `boards/esp/release-key.pub` exists, and fails without it.

## Building a flashable BIN
Building inside a dev container? Generate the image in-container and flash it later from your host machine.

1.  `cargo xtask package` writes `dist/open-car-<platform>-<profile>-v<version>.bin`.
2.  Copy it to your local machine and flash it at address 0: `espflash write-bin 0x0 <file>.bin`.

The image holds the bootloader, the partition table and the firmware. It isn't padded to the size of the flash, so flashing it keeps the bonds and settings, which are at the end. It leaves the record of which firmware slot to start blank, so the device starts the firmware just flashed.

Target triples by MCU (the `<target-triple>` in the paths below):

*   `esp32` → `xtensa-esp32-none-elf`
*   `esp32s3` → `xtensa-esp32s3-none-elf`
*   `esp32c3` → `riscv32imc-unknown-none-elf`
*   `esp32c6` → `riscv32imac-unknown-none-elf`

## ESP images (espflash)
*   `cargo xtask build --board esp` produces an `esp-hal` ELF at `.app_build/target/<target-triple>/release/app-build`.
*   `--ignore-app-descriptor` and `--min-chip-rev` are not needed. `espflash save-image` works on `esp-hal` binaries because the firmware calls `esp_bootloader_esp_idf::esp_app_desc!()`, which emits a valid `esp_app_desc_t` struct with `min_efuse_blk_rev_full = 0`. Without this, the ESP-IDF 2nd stage bootloader reads garbage from that field and rejects the image with `Image requires efuse blk rev >= vXXX.XX`.
