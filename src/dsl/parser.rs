//! YAML parser for DSL specifications

use super::types::{
    junction_actor_key_error, RoadSpec, ScenarioSpec, ValueOrRange, UNUSED_ON_A_JUNCTION,
};
use crate::error::{Result, ScenarioGenError};
use serde::Deserialize;
use std::path::Path;

/// Parse YAML string into ScenarioSpec
pub fn parse_yaml(yaml_content: &str) -> Result<ScenarioSpec> {
    if let Ok(value) = serde_saphyr::from_str::<serde_json::Value>(yaml_content) {
        if is_junction(&value) {
            return finish_spec(junction_spec(value)?);
        }
    }
    let spec: ScenarioSpec =
        serde_saphyr::from_str(yaml_content).map_err(|e| yaml_error(e, yaml_content))?;
    finish_spec(spec)
}

/// The actor key of the start on a `t_junction` road: the distance in metres along the path
/// from the start of the actor to the start of its conflict zone.
const DISTANCE_TO_ZONE: &str = "distance_to_zone";

/// True if the road of `document` is a `t_junction`.
fn is_junction(document: &serde_json::Value) -> bool {
    document
        .get("road")
        .and_then(|road| road.get("t_junction"))
        .is_some()
}

/// Deserialize a document with a `t_junction` road.
///
/// The scenario type gives the path of each actor (D6), and the paths cross. Thus:
/// - An actor has no `lane`, `direction` or `position`. It gives `distance_to_zone` (a number
///   or `[min, max]`), the distance from its start to its conflict zone. Its `position` is the
///   `s` on its path at that distance before the zone, its `lane` is 0 and its `direction` is
///   +1.
/// - The spec has no `min_ttc` and no `min_distance`. Both get [`UNUSED_ON_A_JUNCTION`].
///
/// A document that also gives each straight-road key is validated first as it is. Thus a
/// scenario type with no path on a junction gives the validation error that names the road.
fn junction_spec(mut value: serde_json::Value) -> Result<ScenarioSpec> {
    let invalid = |message: String| ScenarioGenError::InvalidSpec(message);
    if let Ok(spec) = ScenarioSpec::deserialize(&value) {
        spec.validate().map_err(invalid)?;
    }
    let document = value.as_object_mut().ok_or_else(|| {
        ScenarioGenError::YamlStructure(
            "Expected a YAML mapping at the top level of the scenario file".to_string(),
        )
    })?;
    for key in ["min_ttc", "min_distance"] {
        if document.contains_key(key) {
            return Err(invalid(format!(
                "a `t_junction` road takes no `{key}`: the paths of the actors cross and have \
                 no shared frame. Remove `{key}`; give the time margin of the pair as `pet`"
            )));
        }
        document.insert(key.to_string(), UNUSED_ON_A_JUNCTION.into());
    }

    let mut starts = Vec::new();
    let actors = document
        .get_mut("actors")
        .and_then(serde_json::Value::as_array_mut);
    for actor in actors.into_iter().flatten() {
        let Some(actor) = actor.as_object_mut() else {
            continue;
        };
        let id = actor
            .get("id")
            .and_then(serde_json::Value::as_str)
            .unwrap_or("?")
            .to_string();
        for key in ["lane", "direction", "position"] {
            if actor.contains_key(key) {
                return Err(invalid(junction_actor_key_error(&id, key)));
            }
        }
        let distance = actor.remove(DISTANCE_TO_ZONE).ok_or_else(|| {
            invalid(format!(
                "Actor {id}: a `t_junction` road needs `{DISTANCE_TO_ZONE}`, the distance in \
                 metres from the start of the actor to its conflict zone (a number or [min, max])"
            ))
        })?;
        let distance = ValueOrRange::deserialize(distance)
            .map_err(|e| invalid(format!("Actor {id}: {DISTANCE_TO_ZONE}: {e}")))?;
        actor.insert("lane".to_string(), 0.into());
        actor.insert("direction".to_string(), 1.into());
        actor.insert("position".to_string(), 0.0.into());
        starts.push((id, distance));
    }

    let mut spec = ScenarioSpec::deserialize(value)
        .map_err(|e| ScenarioGenError::YamlParse(serde::de::Error::custom(e)))?;
    place_at_zone_distance(&mut spec, &starts)?;
    Ok(spec)
}

/// Set the `position` of each actor of `starts` to the `s` on its path at its distance before
/// its conflict zone.
///
/// # Errors
/// `InvalidSpec` if the spec is not valid, if the scenario type gives the actor no zone, or if
/// the distance is not positive or is longer than the path before the zone.
fn place_at_zone_distance(
    spec: &mut ScenarioSpec,
    starts: &[(String, ValueOrRange)],
) -> Result<()> {
    // The road, the scenario type and the paths must be valid before the zones exist.
    spec.validate().map_err(ScenarioGenError::InvalidSpec)?;
    let zones = spec.scenario_type.get_model().actor_zones(spec)?;
    for (id, distance) in starts {
        let invalid = |message: String| {
            ScenarioGenError::InvalidSpec(format!("Actor {id}: {DISTANCE_TO_ZONE} {message}"))
        };
        let zone = zones.get(id).ok_or_else(|| {
            invalid(format!(
                "has no meaning: the scenario type {} gives this actor no conflict zone",
                spec.scenario_type
            ))
        })?;
        if let ValueOrRange::Range([min, max]) = distance {
            if min >= max {
                return Err(invalid("range invalid: min >= max".to_string()));
            }
        }
        if distance.min() <= 0.0 {
            return Err(invalid(format!("must be positive, got {}", distance.min())));
        }
        let zone_start = zone.s.lo;
        if distance.max() > zone_start {
            return Err(invalid(format!(
                "{} is longer than the {zone_start} m of the path before the zone",
                distance.max()
            )));
        }
        let position = match distance {
            ValueOrRange::Value(d) => ValueOrRange::Value(zone_start - d),
            ValueOrRange::Range([min, max]) => {
                ValueOrRange::Range([zone_start - max, zone_start - min])
            }
        };
        if let Some(actor) = spec.actors.iter_mut().find(|a| &a.id == id) {
            actor.position = position;
        }
    }
    Ok(())
}

/// The message for a file that still sets the removed top-level `lane_width`.
const REMOVED_LANE_WIDTH: &str = "lane_width at the top level was removed; use road.lane_width";

/// The message for a file that still sets the removed actor key `speed`.
const REMOVED_ACTOR_SPEED: &str = "speed was renamed; use initial_speed";

/// True if an actor of `document` sets the removed key `speed`.
fn has_actor_speed(document: &serde_json::Map<String, serde_json::Value>) -> bool {
    document
        .get("actors")
        .and_then(serde_json::Value::as_array)
        .is_some_and(|actors| actors.iter().any(|actor| actor.get("speed").is_some()))
}

/// Wrap a YAML error. serde reports a removed key as an unknown field, and it gives
/// the same error for a key of the same name in a nested mapping. This function gives
/// the message that names the replacement only when the key is where the removed key
/// was: `lane_width` at the top level of `yaml_content`, or `speed` in an actor.
fn yaml_error(error: serde_saphyr::Error, yaml_content: &str) -> ScenarioGenError {
    let unknown_field = match error.without_snippet() {
        serde_saphyr::Error::SerdeUnknownField { field, .. } => Some(field.clone()),
        _ => None,
    };
    let message = unknown_field.and_then(|field| {
        let value = serde_saphyr::from_str::<serde_json::Value>(yaml_content).ok()?;
        let document = value.as_object()?;
        match field.as_str() {
            "lane_width" => document.get("lane_width").map(|_| REMOVED_LANE_WIDTH),
            "speed" => has_actor_speed(document).then_some(REMOVED_ACTOR_SPEED),
            _ => None,
        }
    });
    match message {
        Some(message) => ScenarioGenError::InvalidSpec(message.to_string()),
        None => ScenarioGenError::YamlParse(error),
    }
}

/// Validate a deserialized spec and fill in its derived `road_length`.
fn finish_spec(mut spec: ScenarioSpec) -> Result<ScenarioSpec> {
    // Validate the parsed specification
    spec.validate().map_err(ScenarioGenError::InvalidSpec)?;

    // Calculate and store road length for consistency
    if let Some(RoadSpec::Straight(road)) = &mut spec.road {
        // Use provided road_length, or calculate based on duration + max speed buffer
        let road_length = road.road_length.unwrap_or({
            // Calculate road length based on duration + max speed assumption
            // `rules.road_length_per_second` defaults to 30 m/s (~108 km/h)
            spec.duration * spec.rules.road_length_per_second
        });

        // Store calculated road_length back in RoadSpec for consistency
        road.road_length = Some(road_length);
    }

    // This used to unconditionally overwrite each actor's
    // `direction` from `road.lane_directions[actor.lane]` here, silently
    // discarding whatever the user wrote — even though `spec.validate()`
    // (above) had just validated that same field, misleading the user into
    // thinking it mattered. `ScenarioSpec::validate` now rejects a spec whose
    // `actor.direction` disagrees with its lane's `lane_directions` entry, so
    // by the time execution reaches here every actor's `direction` already
    // equals its lane's direction and this rewrite is provably a no-op —
    // removed rather than kept as dead code.

    Ok(spec)
}

/// Parse YAML file into ScenarioSpec with import preprocessing
pub fn parse_yaml_file(path: &Path) -> Result<ScenarioSpec> {
    let content = std::fs::read_to_string(path)?;

    // Preprocess imports relative to the file's directory
    let base_dir = path.parent().unwrap_or_else(|| Path::new("."));
    let spec = preprocess_imports(&content, base_dir)?;

    finish_spec(spec)
}

/// Deserialize a scenario file, resolving its imports
///
/// Supports simple import syntax:
/// ```yaml
/// imports:
///   - roads/4_lane_bidirectional.yaml
///   - another_file.yaml
/// ```
///
/// Imported content is merged into the main YAML (flattened).
/// Currently only supports importing road specifications.
///
/// `serde-saphyr` has no YAML value type, so the document is read into a
/// `serde_json::Value` to find and merge the imports. A file without imports is then
/// deserialized again from its text: there, the Rust types act as the YAML schema and
/// errors keep their line and column. A file with imports is deserialized from the
/// merged value.
fn preprocess_imports(yaml_content: &str, base_dir: &Path) -> Result<ScenarioSpec> {
    let mut value: serde_json::Value =
        serde_saphyr::from_str(yaml_content).map_err(ScenarioGenError::YamlParse)?;
    let document = value.as_object_mut().ok_or_else(|| {
        ScenarioGenError::YamlStructure(
            "Expected a YAML mapping at the top level of the scenario file".to_string(),
        )
    })?;

    let Some(imports) = document.remove("imports") else {
        if is_junction(&value) {
            return junction_spec(value);
        }
        return serde_saphyr::from_str(yaml_content).map_err(|e| yaml_error(e, yaml_content));
    };

    if document.contains_key("lane_width") {
        return Err(ScenarioGenError::InvalidSpec(
            REMOVED_LANE_WIDTH.to_string(),
        ));
    }

    if has_actor_speed(document) {
        return Err(ScenarioGenError::InvalidSpec(
            REMOVED_ACTOR_SPEED.to_string(),
        ));
    }

    let entries = imports.as_array().ok_or_else(|| {
        ScenarioGenError::InvalidSpec(format!(
            "`imports` must be a list of file paths, got: {imports}"
        ))
    })?;
    let import_paths = entries
        .iter()
        .enumerate()
        .map(|(index, entry)| {
            entry.as_str().ok_or_else(|| {
                ScenarioGenError::InvalidSpec(format!(
                    "import entry {index} must be a string path, got: {entry}"
                ))
            })
        })
        .collect::<Result<Vec<&str>>>()?;

    for import_path in import_paths {
        let full_path = base_dir.join(import_path);

        // Read imported file
        let imported_content = std::fs::read_to_string(&full_path).map_err(|e| {
            ScenarioGenError::InvalidSpec(format!("Failed to read import '{}': {}", import_path, e))
        })?;

        // Parse imported YAML
        let imported: serde_json::Value =
            serde_saphyr::from_str(&imported_content).map_err(|e| {
                ScenarioGenError::InvalidSpec(format!(
                    "Failed to parse import '{}': {}",
                    import_path, e
                ))
            })?;

        // Merge imported content into main value
        // Currently only supports importing road specs: either a `road:` key, or a
        // flat road spec (a file with `num_lanes` or `t_junction`). A road in the main
        // file wins.
        let road = if let Some(road) = imported.get("road") {
            road.clone()
        } else if imported.get("num_lanes").is_some() || imported.get("t_junction").is_some() {
            imported
        } else {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "Import '{import_path}' has no `road:` key, no `num_lanes` and no `t_junction`"
            )));
        };
        document.entry("road").or_insert(road);
    }

    if is_junction(&value) {
        return junction_spec(value);
    }
    ScenarioSpec::deserialize(value)
        .map_err(|e| ScenarioGenError::YamlParse(serde::de::Error::custom(e)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_valid_yaml() {
        let yaml = r#"
scenario_type: cut_in_left

time_step: 0.5
duration: 10.0

road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, 1]

actors:
  - id: ego
    role: ego
    lane: 1
    position: 50.0
    initial_speed: 15.0
    direction: 1
    acceleration: [-8.0, 3.0]

  - id: npc
    role: npc
    lane: 0
    position: 60.0
    initial_speed: 13.0
    direction: 1
    acceleration: [-8.0, 3.0]
min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#;

        let result = parse_yaml(yaml);
        assert!(result.is_ok());
        let spec = result.unwrap();
        assert_eq!(
            spec.scenario_type,
            super::super::types::ScenarioType::CutInLeft
        );
        assert_eq!(spec.time_step, 0.5);
        assert_eq!(spec.ego().unwrap().lane, 1);
        assert_eq!(spec.npcs()[0].position.min(), 60.0);
        assert_eq!(spec.ego().unwrap().direction, 1);
        assert_eq!(spec.npcs()[0].direction, 1);
    }

    #[test]
    fn test_parse_fixed_values() {
        let yaml = r#"
scenario_type: cut_in_left
time_step: 0.5
duration: 10.0
road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, 1]
actors:
  - id: ego
    role: ego
    lane: 0
    position: 50.0
    initial_speed: 15.0
    direction: 1
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 1
    position: 65.0
    initial_speed: 15.0
    direction: 1
    acceleration: [-2.0, 0.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#;

        let spec = parse_yaml(yaml).unwrap();
        let npc = spec.npcs()[0];
        assert!(npc.position.is_fixed());
        assert_eq!(npc.position.min(), 65.0);
        assert_eq!(npc.direction, 1);
        assert_eq!(spec.ego().unwrap().direction, 1);
    }

    #[test]
    fn test_parse_range_values() {
        let yaml = r#"
scenario_type: cut_in_left
time_step: 0.5
duration: 10.0
road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, 1]
actors:
  - id: ego
    role: ego
    lane: 0
    position: [0.0, 55.0]
    initial_speed: 15.0
    direction: 1
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 1
    position: [20.0, 80.0]
    initial_speed: 15.0
    direction: 1
    acceleration: [-2.0, 0.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#;

        let spec = parse_yaml(yaml).unwrap();
        let npc = spec.npcs()[0];
        assert!(!npc.position.is_fixed());
        assert_eq!(npc.position.min(), 20.0);
        assert_eq!(npc.position.max(), 80.0);
        let ego = spec.ego().unwrap();
        assert!(!ego.position.is_fixed());
        assert_eq!(ego.position.min(), 0.0);
        assert_eq!(ego.position.max(), 55.0);
        assert!(ego.initial_speed.is_fixed());
    }

    /// The scenario that the import rows below share. Lanes 0 and 1 drive forward in
    /// every road of the table, so only the road decides the outcome.
    const IMPORT_SCENARIO: &str = r#"scenario_type: cut_in_left
time_step: 0.5
duration: 10.0
actors:
  - id: ego
    role: ego
    lane: 0
    position: 50.0
    initial_speed: 15.0
    direction: 1
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 1
    position: 60.0
    initial_speed: 13.0
    direction: 1
    acceleration: [-8.0, 3.0]
min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#;

    /// Write `files` into a scratch directory and parse `scenario.yaml` from it.
    fn parse_in_dir(files: &[(&str, &str)]) -> Result<ScenarioSpec> {
        let dir = tempfile::TempDir::new().unwrap();
        for (name, content) in files {
            std::fs::write(dir.path().join(name), content).unwrap();
        }
        parse_yaml_file(&dir.path().join("scenario.yaml"))
    }

    /// `parse_yaml_file` merges the road of an imported file into the scenario: a flat
    /// road file, a file with a `road:` key, and a scenario that has its own road (that
    /// road wins). The `imports:` key does not reach `ScenarioSpec`, which denies unknown
    /// fields.
    #[test]
    fn test_parse_yaml_file_merges_imported_road() {
        let flat_road = "num_lanes: 4\nlane_width: 3.5\nlane_directions: [1, 1, -1, -1]\n";
        let wrapped_road = "road:\n  num_lanes: 2\n  lane_width: 3.0\n  lane_directions: [1, 1]\n";
        let own_road = "road:\n  num_lanes: 3\n  lane_width: 3.75\n  lane_directions: [1, 1, -1]\n";

        let rows: &[(&str, String, &str, (usize, f64, Vec<i32>))] = &[
            (
                "flat road file",
                format!("imports:\n  - road.yaml\n{IMPORT_SCENARIO}"),
                flat_road,
                (4, 3.5, vec![1, 1, -1, -1]),
            ),
            (
                "file with a road: key",
                format!("imports:\n  - road.yaml\n{IMPORT_SCENARIO}"),
                wrapped_road,
                (2, 3.0, vec![1, 1]),
            ),
            (
                "the scenario's own road wins",
                format!("imports:\n  - road.yaml\n{own_road}{IMPORT_SCENARIO}"),
                flat_road,
                (3, 3.75, vec![1, 1, -1]),
            ),
        ];

        for (case, scenario, road_file, (lanes, width, directions)) in rows {
            let spec = parse_in_dir(&[("scenario.yaml", scenario), ("road.yaml", road_file)])
                .unwrap_or_else(|e| panic!("{case}: must parse: {e}"));
            let road = spec
                .road
                .unwrap_or_else(|| panic!("{case}: the spec has no road"));
            let road = road.expect_straight();
            assert_eq!(
                (road.num_lanes, road.lane_width, &road.lane_directions),
                (*lanes, *width, directions),
                "{case}"
            );
        }
    }

    /// A top-level `lane_width` in a file with `imports:` gets the same error that
    /// `parse_yaml` gives, because this path reads the file as a value first.
    /// `dsl::types::tests::test_top_level_lane_width_is_rejected_with_the_replacement` owns the other path.
    #[test]
    fn test_parse_yaml_file_rejects_top_level_lane_width_with_imports() {
        let scenario = format!("imports:\n  - road.yaml\nlane_width: 3.5\n{IMPORT_SCENARIO}");
        let road = "num_lanes: 2\nlane_width: 3.0\nlane_directions: [1, 1]\n";
        let err = parse_in_dir(&[("scenario.yaml", &scenario), ("road.yaml", road)])
            .expect_err("a top-level lane_width must be rejected")
            .to_string();
        assert!(err.contains("use road.lane_width"), "got: {err}");
    }

    /// An actor `speed` key in a file with `imports:` gets the same error that `parse_yaml`
    /// gives, because this path deserializes from the merged value.
    /// `dsl::types::tests::test_actor_speed_is_rejected_with_the_replacement` owns the other path.
    #[test]
    fn test_parse_yaml_file_rejects_actor_speed_with_imports() {
        let scenario = format!(
            "imports:\n  - road.yaml\n{}",
            IMPORT_SCENARIO.replacen("    initial_speed: 15.0\n", "    speed: 15.0\n", 1)
        );
        let road = "num_lanes: 2\nlane_width: 3.0\nlane_directions: [1, 1]\n";
        let err = parse_in_dir(&[("scenario.yaml", &scenario), ("road.yaml", road)])
            .expect_err("an actor speed key must be rejected")
            .to_string();
        assert!(err.contains("use initial_speed"), "got: {err}");
    }

    /// A scenario file whose top level is not a mapping cannot hold `imports:` or a road
    /// to merge into, and `parse_yaml_file` says so with `YamlStructure`.
    #[test]
    fn test_parse_yaml_file_rejects_non_mapping_document() {
        let err = parse_in_dir(&[("scenario.yaml", "- road.yaml\n- cut_in_left\n")])
            .expect_err("a sequence is not a scenario");
        assert!(
            matches!(&err, ScenarioGenError::YamlStructure(msg) if msg.contains("mapping")),
            "expected YamlStructure, got: {err:?}"
        );
    }
}
