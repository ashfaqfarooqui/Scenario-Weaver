//! Integration tests for road import/library functionality

mod common;

use std::path::PathBuf;

use tempfile::TempDir;

use common::project_root;
use scenario_weaver::dsl::parse_yaml_file;
use scenario_weaver::error::ScenarioGenError;

/// A scratch copy of the repo layout that `with_import.yaml` needs: the YAML sits in
/// `<tmp>/examples/` and its `imports: ../roads/4_lane_bidirectional.yaml` resolves, relative
/// to the YAML's own directory, to `<tmp>/roads/`. Nothing is written into the repository.
/// The directory is removed when the value is dropped, also when a test panics.
struct ImportFixture {
    _dir: TempDir,
    yaml: PathBuf,
}

impl ImportFixture {
    /// Copy `roads/4_lane_bidirectional.yaml` into `<tmp>/roads/` and write
    /// `with_import.yaml`, with the `imports:` entry replaced by `import_line`, into
    /// `<tmp>/examples/`.
    fn new(import_line: &str) -> Self {
        let dir = TempDir::new().expect("temp dir");
        let roads = dir.path().join("roads");
        let examples = dir.path().join("examples");
        std::fs::create_dir(&roads).unwrap();
        std::fs::create_dir(&examples).unwrap();
        std::fs::copy(
            project_root().join("roads/4_lane_bidirectional.yaml"),
            roads.join("4_lane_bidirectional.yaml"),
        )
        .unwrap();

        let original = common::load_example("with_import.yaml");
        let default_line = "  - ../roads/4_lane_bidirectional.yaml";
        assert!(
            original.contains(default_line),
            "examples/with_import.yaml no longer has the import line this fixture replaces"
        );
        let yaml = examples.join("with_import.yaml");
        std::fs::write(&yaml, original.replace(default_line, import_line)).unwrap();
        Self { _dir: dir, yaml }
    }

    /// Write `content` to `<tmp>/roads/<name>`, next to the copied road file.
    fn write_road_file(&self, name: &str, content: &str) {
        std::fs::write(self._dir.path().join("roads").join(name), content).unwrap();
    }
}

#[test]
fn test_road_files_are_valid_yaml() {
    let roads_dir = project_root().join("roads");

    let files = [
        ("2_lane_rural.yaml", 2, 3.0, vec![1, -1]),
        ("3_lane_highway.yaml", 3, 3.75, vec![1, 1, -1]),
        ("4_lane_bidirectional.yaml", 4, 3.5, vec![1, 1, -1, -1]),
    ];

    for (filename, expected_lanes, expected_width, expected_dirs) in &files {
        let content = std::fs::read_to_string(roads_dir.join(filename))
            .unwrap_or_else(|_| panic!("should read {}", filename));

        let road: scenario_weaver::dsl::types::RoadSpec = serde_saphyr::from_str(&content)
            .unwrap_or_else(|_| panic!("should parse {}", filename));
        let road = road.as_straight().expect("a straight road");

        assert_eq!(
            road.num_lanes, *expected_lanes,
            "lanes mismatch in {}",
            filename
        );
        assert_eq!(
            road.lane_width, *expected_width,
            "width mismatch in {}",
            filename
        );
        assert_eq!(
            road.lane_directions, *expected_dirs,
            "directions mismatch in {}",
            filename
        );
    }
}

/// Each row breaks the `imports:` block of the valid `with_import.yaml` in one way, so only
/// the import can fail. Every rejection is an `InvalidSpec` that names the import.
#[test]
fn test_bad_import_is_rejected() {
    let rows = [
        (
            "missing file",
            "  - ../roads/nonexistent_road.yaml",
            "Failed to read import '../roads/nonexistent_road.yaml'",
        ),
        (
            "value is not a list",
            "  road_file: ../roads/4_lane_bidirectional.yaml",
            "`imports` must be a list of file paths",
        ),
        (
            "entry is not a string",
            "  - 42",
            "import entry 0 must be a string path",
        ),
        (
            "file has no road",
            "  - ../roads/no_road.yaml",
            "Import '../roads/no_road.yaml' has no `road:` key, no `num_lanes` and no `t_junction`",
        ),
    ];

    for (name, import_line, expected) in rows {
        let fixture = ImportFixture::new(import_line);
        fixture.write_road_file("no_road.yaml", "name: not a road\n");

        let err = parse_yaml_file(&fixture.yaml)
            .expect_err(&format!("{name}: a bad import must be rejected"));
        assert!(
            matches!(&err, ScenarioGenError::InvalidSpec(msg) if msg.contains(expected)),
            "{name}: expected InvalidSpec containing {expected:?}, got: {err:?}"
        );
    }
}

#[test]
fn test_imported_road_matches_file_content() {
    let road_file = project_root().join("roads/4_lane_bidirectional.yaml");
    let road_content = std::fs::read_to_string(&road_file).unwrap();
    let road_direct: scenario_weaver::dsl::types::RoadSpec =
        serde_saphyr::from_str(&road_content).unwrap();
    let road_direct = road_direct.as_straight().expect("a straight road");

    let fixture = ImportFixture::new("  - ../roads/4_lane_bidirectional.yaml");
    let spec = parse_yaml_file(&fixture.yaml).expect("should parse");
    let road_imported = spec.road.expect("should have road");
    let road_imported = road_imported.as_straight().expect("a straight road");

    assert_eq!(road_imported.num_lanes, road_direct.num_lanes);
    assert_eq!(road_imported.lane_width, road_direct.lane_width);
    assert_eq!(road_imported.lane_directions, road_direct.lane_directions);
}

/// A flat road file with a `t_junction` key is read as the junction road, as a flat straight
/// file is read as the straight road. `with_import.yaml` is a `cut_in_left` scenario, which
/// has no path on a junction. Its validation error names the `t_junction` form, so the error
/// shows that the import read the junction road. The import error for a file with no road is
/// a different message.
#[test]
fn test_flat_t_junction_file_imports_as_junction_road() {
    let fixture = ImportFixture::new("  - ../roads/junction.yaml");
    fixture.write_road_file(
        "junction.yaml",
        "t_junction: { lane_width: 3.5, corner: 2.0, arm_length: 50.0 }\n",
    );

    let err = parse_yaml_file(&fixture.yaml)
        .expect_err("cut_in_left has no path on a junction, so validation must fail");
    assert!(
        matches!(&err, ScenarioGenError::InvalidSpec(msg)
            if msg.contains("scenario type `cut_in_left` does not accept a `t_junction` road")),
        "expected the validation error for a t_junction road, got: {err:?}"
    );
}
