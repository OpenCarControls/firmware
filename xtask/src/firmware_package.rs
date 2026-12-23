//! What a build says about itself for firmware updates, and the signed package the app
//! sends to a device (docs/ota.md).

use crate::Config;
use ed25519_dalek::{Signer, SigningKey, VerifyingKey};
use prost::Message;
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::fs;
use std::io::{Read, Write};
use std::path::Path;
use std::process::Command;

// The commands to the device are in the same file, and not used here.
#[allow(dead_code)]
mod proto {
    include!(concat!(env!("OUT_DIR"), "/opencar.core.v1.rs"));
}

/// The public half of the key releases are signed with, in hex. Its private half is a
/// secret of the release workflow.
const RELEASE_KEY: &str = "boards/esp/release-key.pub";
/// Each developer's own key: development builds accept what it signs. Gitignored.
const DEV_KEY: &str = ".firmware-dev-key";
/// Holds the release's private key, in hex, for `package --production`.
pub const SIGNING_KEY_ENV: &str = "OPENCAR_FIRMWARE_SIGNING_KEY";
/// The profile name of a build whose config lists its hardware itself.
const NO_PROFILE: &str = "custom";

/// `[firmware_update]` in the contract's `transport.toml`.
#[derive(Deserialize)]
struct UpdateContract {
    signature_label: String,
    max_manifest_bytes: usize,
    package_extension: String,
}

fn update_contract() -> UpdateContract {
    #[derive(Deserialize)]
    struct Contract {
        firmware_update: UpdateContract,
    }
    let path = "contracts/opencar/core/v1/transport.toml";
    let toml_str = fs::read_to_string(path).unwrap_or_else(|_| panic!("Could not read {path}"));
    let contract: Contract =
        toml::from_str(&toml_str).expect("transport.toml has no valid [firmware_update]");
    contract.firmware_update
}

// ── Keys ──────────────────────────────────────────────────────────────────────

pub fn to_hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

fn key_from_hex(hex: &str) -> Result<[u8; 32], String> {
    let hex = hex.trim();
    if hex.len() != 64 || !hex.is_ascii() {
        return Err("a key is 64 hex digits".into());
    }
    let mut key = [0u8; 32];
    for (i, byte) in key.iter_mut().enumerate() {
        *byte = u8::from_str_radix(&hex[2 * i..2 * i + 2], 16)
            .map_err(|_| "a key is 64 hex digits".to_string())?;
    }
    Ok(key)
}

/// Creates a private key in a new file only its owner can read.
pub fn create_key(path: &str) -> Result<VerifyingKey, String> {
    let mut seed = [0u8; 32];
    fs::File::open("/dev/urandom")
        .and_then(|mut f| f.read_exact(&mut seed))
        .map_err(|e| format!("no random source: {e}"))?;
    let mut options = fs::OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut options, 0o600);
    options
        .open(path)
        .and_then(|mut f| writeln!(f, "{}", to_hex(&seed)))
        .map_err(|e| format!("couldn't create {path}: {e}"))?;
    Ok(SigningKey::from_bytes(&seed).verifying_key())
}

fn dev_key() -> Result<SigningKey, String> {
    if !Path::new(DEV_KEY).exists() {
        create_key(DEV_KEY)?;
        println!("Created {DEV_KEY}: your development builds accept the updates it signs.");
    }
    let hex = fs::read_to_string(DEV_KEY).map_err(|e| format!("couldn't read {DEV_KEY}: {e}"))?;
    let seed = key_from_hex(&hex).map_err(|e| format!("{DEV_KEY}: {e}"))?;
    Ok(SigningKey::from_bytes(&seed))
}

fn release_key() -> Result<Option<[u8; 32]>, String> {
    match fs::read_to_string(RELEASE_KEY) {
        Ok(hex) => key_from_hex(&hex)
            .map(Some)
            .map_err(|e| format!("{RELEASE_KEY}: {e}")),
        Err(_) => Ok(None),
    }
}

/// The keys the build accepts updates from. A `--production` build never accepts a
/// development key.
fn trusted_keys(production: bool) -> Result<Vec<[u8; 32]>, String> {
    let mut keys: Vec<_> = release_key()?.into_iter().collect();
    if !production {
        keys.push(dev_key()?.verifying_key().to_bytes());
    }
    Ok(keys)
}

/// The key a package is signed with: one its own kind of build accepts.
fn signing_key(production: bool) -> Result<SigningKey, String> {
    if !production {
        return dev_key();
    }
    let hex = std::env::var(SIGNING_KEY_ENV).map_err(|_| {
        format!("a --production package needs the release key in {SIGNING_KEY_ENV}")
    })?;
    let key =
        SigningKey::from_bytes(&key_from_hex(&hex).map_err(|e| format!("{SIGNING_KEY_ENV}: {e}"))?);
    if release_key()? != Some(key.verifying_key().to_bytes()) {
        return Err(format!(
            "{SIGNING_KEY_ENV} is not the private half of {RELEASE_KEY}: no device would \
             accept the package"
        ));
    }
    Ok(key)
}

// ── The build ─────────────────────────────────────────────────────────────────

/// The version of a build without `--version`: the commit, on a version older than any
/// release.
pub fn dev_version() -> String {
    let git = |args: &[&str]| {
        let output = Command::new("git").args(args).output().ok()?;
        output
            .status
            .success()
            .then(|| String::from_utf8_lossy(&output.stdout).trim().to_string())
    };
    match git(&["rev-parse", "--short=8", "HEAD"]) {
        Some(commit) => format!("0.0.0-dev+{commit}"),
        None => "0.0.0-dev".to_string(),
    }
}

fn hardware_profile(config: &Config) -> &str {
    config
        .target
        .hardware_profile
        .as_deref()
        .unwrap_or(NO_PROFILE)
}

/// The generated `main.rs` line that says what the firmware is. `keys` are the ones it
/// accepts updates from.
fn build_declaration(
    version: &str,
    hardware_profile: &str,
    hardware_type: &str,
    keys: &[[u8; 32]],
) -> String {
    let string = crate::escape_rust_string;
    format!(
        "    core_interface::declare_firmware_build(core_interface::FirmwareBuild {{\n        \
         version: \"{}\",\n        hardware_profile: \"{}\",\n        hardware_type: \"{}\",\n        \
         trusted_keys: &{keys:?},\n    }});\n",
        string(version),
        string(hardware_profile),
        string(hardware_type),
    )
}

/// [`build_declaration`] of this build. `updatable` is whether the board has a slot to
/// put an update in: without one, no key is needed.
pub fn firmware_build_init(config: &Config, hardware_type: &str, updatable: bool) -> String {
    let keys = match updatable {
        true => trusted_keys(config.production).unwrap_or_else(|e| crate::fail(&e)),
        false => Vec::new(),
    };
    if updatable && keys.is_empty() {
        println!("No {RELEASE_KEY}: this build can't be updated over Bluetooth.");
    }
    build_declaration(
        &config.version,
        hardware_profile(config),
        hardware_type,
        &keys,
    )
}

// ── The package ───────────────────────────────────────────────────────────────

/// The package of `image`: its signed manifest, then the image itself.
fn package(
    contract: &UpdateContract,
    key: &SigningKey,
    manifest: proto::FirmwareManifest,
    image: Vec<u8>,
) -> Result<Vec<u8>, String> {
    let manifest = manifest.encode_to_vec();
    if manifest.len() > contract.max_manifest_bytes {
        return Err(format!("the manifest is too long ({} B)", manifest.len()));
    }
    let mut message = contract.signature_label.as_bytes().to_vec();
    message.push(0);
    message.extend_from_slice(&manifest);
    Ok(proto::FirmwarePackage {
        signed_manifest: Some(proto::SignedFirmwareManifest {
            signature: key.sign(&message).to_bytes().to_vec(),
            manifest,
        }),
        image,
    }
    .encode_to_vec())
}

/// What a release's files are called, without their extension. The app finds the update
/// package by this name.
pub fn release_name(config: &Config) -> String {
    format!(
        "open-car-{}-{}-v{}",
        config.target.platform,
        hardware_profile(config),
        config.version
    )
}

/// Whether there is a key to sign with: before the first release key exists, releases
/// have no update package.
pub fn can_sign(config: &Config) -> bool {
    !config.production || Path::new(RELEASE_KEY).exists()
}

/// Signs `image` and writes it to `dist/`. `slot_bytes` is the room a device has for it.
pub fn write_package(config: &Config, image: Vec<u8>, slot_bytes: u32) -> Result<String, String> {
    if image.len() > slot_bytes as usize {
        return Err(format!(
            "the image is {} B, {} B more than a firmware slot holds",
            image.len(),
            image.len() - slot_bytes as usize
        ));
    }
    let contract = update_contract();
    let meta = crate::load_platform_meta(&config.target.platform);
    let manifest = proto::FirmwareManifest {
        platform_name: meta.platform_name,
        platform_id: meta.platform_id,
        hardware_profile: hardware_profile(config).to_string(),
        version: config.version.clone(),
        image_size: image.len() as u32,
        image_sha256: Sha256::digest(&image).to_vec(),
    };
    println!(
        "Image: {} B, {} B left in its slot.",
        image.len(),
        slot_bytes as usize - image.len()
    );
    let bytes = package(&contract, &signing_key(config.production)?, manifest, image)?;
    let path = format!(
        "dist/{}.{}",
        release_name(config),
        contract.package_extension
    );
    fs::write(&path, bytes).map_err(|e| format!("couldn't write {path}: {e}"))?;
    Ok(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ed25519_dalek::Verifier;

    #[test]
    fn keys_are_read_from_hex() {
        let key = [0xa5u8; 32];
        assert_eq!(key_from_hex(&format!("{}\n", to_hex(&key))), Ok(key));
        assert!(key_from_hex("a5").is_err());
        assert!(key_from_hex(&"zz".repeat(32)).is_err());
        assert!(key_from_hex(&"é".repeat(32)).is_err());
    }

    #[test]
    fn the_declaration_escapes_its_strings() {
        let code = build_declaration("1.2.3", "a\"b", "ESP32-C3", &[[1; 32]]);
        assert!(code.contains("version: \"1.2.3\""));
        assert!(code.contains(r#"hardware_profile: "a\"b""#));
        assert!(code.contains("trusted_keys: &[[1, 1,"));
        assert!(build_declaration("1", "p", "PC", &[]).contains("trusted_keys: &[],"));
    }

    #[test]
    fn a_package_carries_a_manifest_its_key_signed() {
        let contract = UpdateContract {
            signature_label: "label".into(),
            max_manifest_bytes: 512,
            package_extension: "x".into(),
        };
        let key = SigningKey::from_bytes(&[7; 32]);
        let manifest = proto::FirmwareManifest {
            version: "1.0.0".into(),
            image_size: 3,
            ..Default::default()
        };
        let bytes = package(&contract, &key, manifest.clone(), vec![1, 2, 3]).unwrap();
        let package = proto::FirmwarePackage::decode(bytes.as_slice()).unwrap();
        assert_eq!(package.image, [1, 2, 3]);
        let signed = package.signed_manifest.unwrap();
        assert_eq!(
            proto::FirmwareManifest::decode(signed.manifest.as_slice()),
            Ok(manifest)
        );
        let mut message = b"label\0".to_vec();
        message.extend_from_slice(&signed.manifest);
        let signature = ed25519_dalek::Signature::from_slice(&signed.signature).unwrap();
        assert!(key.verifying_key().verify(&message, &signature).is_ok());
    }

    #[test]
    fn a_manifest_the_device_would_refuse_is_not_signed() {
        let contract = UpdateContract {
            signature_label: "label".into(),
            max_manifest_bytes: 16,
            package_extension: "x".into(),
        };
        let manifest = proto::FirmwareManifest {
            version: "1".repeat(20),
            ..Default::default()
        };
        assert!(
            package(
                &contract,
                &SigningKey::from_bytes(&[7; 32]),
                manifest,
                vec![]
            )
            .is_err()
        );
    }
}
