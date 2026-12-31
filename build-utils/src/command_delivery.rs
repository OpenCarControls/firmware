//! Checks that the contracts declare how each vehicle command is delivered
//! (`[command_delivery]` in the car's `meta.toml`, see the contracts' `docs/commands.md`).
//! The app resends a command after a link change only if its kind allows it, so a command
//! added without one must not go unnoticed.

use std::env;
use std::path::PathBuf;

use prost_types::FileDescriptorSet;

const KINDS: [&str; 3] = ["send_and_forget", "set_target", "wait_for_ack"];

/// Each command message, with its table in `[command_delivery]`.
const COMMAND_SETS: [(&str, &str); 2] =
    [("BasicCommand", "basic"), ("AdvancedCommand", "advanced")];

/// Fails the build unless `car_name`'s `meta.toml` declares a known delivery kind for every
/// command of its proto, and for nothing else.
pub fn check_command_delivery(car_name: &str) {
    let manifest_dir = env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR not set");
    let contracts = PathBuf::from(manifest_dir).join("../../contracts");
    let car_dir = contracts.join(format!("opencar/cars/{car_name}/v1"));
    let proto = car_dir.join(format!("{car_name}.proto"));
    let meta_path = car_dir.join("meta.toml");
    println!("cargo:rerun-if-changed={}", proto.display());
    println!("cargo:rerun-if-changed={}", meta_path.display());

    let meta = std::fs::read_to_string(&meta_path)
        .unwrap_or_else(|e| panic!("Failed to read {}: {e}", meta_path.display()));
    let meta: toml::Value = toml::from_str(&meta)
        .unwrap_or_else(|e| panic!("Failed to parse {}: {e}", meta_path.display()));
    let descriptors = prost_build::Config::new()
        .load_fds(&[proto], &[contracts])
        .expect("Failed to load the protobuf descriptors");

    let problems = problems(&meta, &descriptors);
    assert!(
        problems.is_empty(),
        "{}: {}",
        meta_path.display(),
        problems.join("; ")
    );
}

fn problems(meta: &toml::Value, descriptors: &FileDescriptorSet) -> Vec<String> {
    let mut problems = Vec::new();
    for (message, set) in COMMAND_SETS {
        let commands: Vec<&str> = descriptors
            .file
            .iter()
            .flat_map(|file| &file.message_type)
            .filter(|m| m.name() == message)
            .flat_map(|m| &m.field)
            .map(|field| field.name())
            .collect();
        let declared = meta
            .get("command_delivery")
            .and_then(|delivery| delivery.get(set))
            .and_then(|set| set.as_table());
        for command in &commands {
            match declared.and_then(|d| d.get(*command)) {
                None => problems.push(format!(
                    "[command_delivery.{set}] is missing {command} (update the contracts submodule?)"
                )),
                Some(kind) if !kind.as_str().is_some_and(|k| KINDS.contains(&k)) => {
                    problems.push(format!(
                        "[command_delivery.{set}] {command} must be one of {KINDS:?}, not {kind}"
                    ));
                }
                Some(_) => {}
            }
        }
        for name in declared.into_iter().flat_map(|d| d.keys()) {
            if !commands.contains(&name.as_str()) {
                problems.push(format!(
                    "[command_delivery.{set}] {name} is not a command of {message}"
                ));
            }
        }
    }
    problems
}

#[cfg(test)]
mod tests {
    use super::*;
    use prost_types::{DescriptorProto, FieldDescriptorProto, FileDescriptorProto};

    fn descriptors() -> FileDescriptorSet {
        let message = |name: &str, fields: &[&str]| DescriptorProto {
            name: Some(name.into()),
            field: fields
                .iter()
                .map(|field| FieldDescriptorProto {
                    name: Some((*field).into()),
                    ..Default::default()
                })
                .collect(),
            ..Default::default()
        };
        FileDescriptorSet {
            file: vec![FileDescriptorProto {
                message_type: vec![
                    message("BasicCommand", &["lock", "lights"]),
                    message("AdvancedCommand", &["toggle"]),
                    message("BasicState", &["odometer"]),
                ],
                ..Default::default()
            }],
        }
    }

    fn check(meta: &str) -> Vec<String> {
        problems(&toml::from_str(meta).unwrap(), &descriptors())
    }

    #[test]
    fn every_command_declared_is_fine() {
        let found = check(
            r#"
            [command_delivery.basic]
            lock = "set_target"
            lights = "send_and_forget"
            [command_delivery.advanced]
            toggle = "wait_for_ack"
            "#,
        );
        assert!(found.is_empty(), "{found:?}");
    }

    #[test]
    fn a_missing_command_is_reported() {
        let found = check(
            r#"
            [command_delivery.basic]
            lock = "set_target"
            "#,
        );
        assert_eq!(found.len(), 2, "{found:?}");
        assert!(found[0].contains("missing lights"), "{found:?}");
        assert!(found[1].contains("missing toggle"), "{found:?}");
    }

    #[test]
    fn an_unknown_kind_or_command_is_reported() {
        let found = check(
            r#"
            [command_delivery.basic]
            lock = "sometimes"
            lights = "send_and_forget"
            horn = "send_and_forget"
            [command_delivery.advanced]
            toggle = "wait_for_ack"
            "#,
        );
        assert_eq!(found.len(), 2, "{found:?}");
        assert!(found[0].contains("lock must be one of"), "{found:?}");
        assert!(found[1].contains("horn is not a command"), "{found:?}");
    }
}
