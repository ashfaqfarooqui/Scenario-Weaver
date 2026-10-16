//! The YAML examples of the Markdown docs must parse with the real parser.
//!
//! The test reads each ```` ```yaml ```` block of `README.md`, `docs/*.md` and
//! `examples/README.md`. The words after `yaml` in the fence info string select the check:
//!
//! - ```` ```yaml ````: a block with a top-level `scenario_type:` key is a full spec. It must
//!   parse as it is. Any other block is a fragment: its top-level keys replace the same keys
//!   of `examples/cut_in_left.yaml`, and the result must parse.
//! - ```` ```yaml fragment ````: a fragment, also when it has `scenario_type:`.
//! - ```` ```yaml new-type ````: a full spec for a scenario type that the guide adds. It must
//!   fail only with `unknown variant`, and it must parse with `scenario_type: cut_in_left`.
//! - ```` ```yaml skip ````: a part of a mapping that cannot parse alone or as a top-level
//!   fragment, for example one actor field. The test does not read it.
//!
//! A block with `imports:` is written next to a copy of each imported file, in a temporary
//! directory with the layout of the repository, and parsed with `parse_yaml_file`. The
//! import paths then resolve as they do for a reader of the doc.

mod common;

use std::path::{Path, PathBuf};

use common::project_root;
use scenario_weaver::dsl::{parse_yaml, parse_yaml_file};
use scenario_weaver::error::Result;

/// The spec that a fragment goes into.
const FRAGMENT_BASE: &str = "examples/cut_in_left.yaml";

/// The scenario type that a `new-type` block gets for its second parse.
const EXISTING_TYPE: &str = "cut_in_left";

/// One ```` ```yaml ```` block of a Markdown file.
struct YamlBlock {
    /// Path relative to the repository root, for example `docs/optimizer.md`.
    doc: PathBuf,
    /// Line of the opening fence, from 1.
    line: usize,
    /// The words after `yaml` in the fence info string.
    tags: Vec<String>,
    text: String,
}

impl YamlBlock {
    fn location(&self) -> String {
        format!("{}:{}", self.doc.display(), self.line)
    }
}

/// The Markdown files that the test reads, relative to the repository root.
fn markdown_files() -> Vec<PathBuf> {
    let docs = project_root().join("docs");
    let mut files: Vec<PathBuf> = std::fs::read_dir(&docs)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", docs.display()))
        .map(|entry| entry.expect("directory entry").path())
        .filter(|p| p.extension().is_some_and(|ext| ext == "md"))
        .map(|p| p.strip_prefix(project_root()).unwrap().to_path_buf())
        .collect();
    files.sort();
    files.insert(0, PathBuf::from("README.md"));
    files.push(PathBuf::from("examples/README.md"));
    files
}

/// Every fenced block of `doc` whose info string starts with `yaml` or `yml`.
fn yaml_blocks(doc: &Path) -> Vec<YamlBlock> {
    let path = project_root().join(doc);
    let markdown = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()));

    let mut blocks = Vec::new();
    // The open block: its fence width, its line, its info string and its text.
    let mut open: Option<(usize, usize, String, String)> = None;
    for (index, line) in markdown.lines().enumerate() {
        let trimmed = line.trim_start();
        let fence = trimmed.len() - trimmed.trim_start_matches('`').len();
        match open.as_mut() {
            None if fence >= 3 => {
                let info = trimmed[fence..].trim().to_string();
                open = Some((fence, index + 1, info, String::new()));
            }
            None => {}
            Some((width, _, _, _)) if fence >= *width && trimmed[fence..].trim().is_empty() => {
                let (_, start, info, text) = open.take().unwrap();
                let mut words = info.split_whitespace();
                if matches!(words.next(), Some("yaml" | "yml")) {
                    blocks.push(YamlBlock {
                        doc: doc.to_path_buf(),
                        line: start,
                        tags: words.map(str::to_string).collect(),
                        text,
                    });
                }
            }
            Some((_, _, _, text)) => {
                text.push_str(line);
                text.push('\n');
            }
        }
    }
    assert!(
        open.is_none(),
        "{}: a code fence is not closed",
        doc.display()
    );
    blocks
}

/// Read YAML text into a top-level mapping. Duplicate keys are an error.
fn yaml_mapping(
    text: &str,
) -> std::result::Result<serde_json::Map<String, serde_json::Value>, String> {
    match serde_saphyr::from_str::<serde_json::Value>(text).map_err(|e| e.to_string())? {
        serde_json::Value::Object(map) => Ok(map),
        other => Err(format!("the block is not a YAML mapping: {other}")),
    }
}

/// Parse `text` as the doc's reader does: with `parse_yaml_file` next to the doc if it has
/// `imports:`, else with `parse_yaml`.
fn parse_as_reader(block: &YamlBlock, text: &str) -> Result<()> {
    let Some(imports) = yaml_mapping(text)
        .ok()
        .and_then(|mut map| map.remove("imports"))
    else {
        return parse_yaml(text).map(drop);
    };
    let imports: Vec<&str> = imports
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(serde_json::Value::as_str)
        .collect();

    let scratch = tempfile::TempDir::new().expect("temp dir");
    let doc_dir = block.doc.parent().unwrap_or(Path::new(""));
    std::fs::create_dir_all(scratch.path().join(doc_dir)).expect("doc dir in temp dir");
    for import in &imports {
        let source = project_root().join(doc_dir).join(import);
        if source.is_file() {
            let target = scratch.path().join(doc_dir).join(import);
            std::fs::create_dir_all(target.parent().unwrap()).expect("import dir in temp dir");
            std::fs::copy(&source, &target).expect("copy of the imported file");
        }
    }
    let spec = scratch.path().join(doc_dir).join("block.yaml");
    std::fs::write(&spec, text).expect("write the block");
    parse_yaml_file(&spec).map(drop)
}

/// Put the top-level keys of `fragment` into the base spec, and give the result as YAML.
///
/// The doc of `imports:` says that the importing file has no inline `road` block, so a
/// fragment with `imports:` also removes the `road` of the base.
fn into_base(fragment: &str) -> std::result::Result<String, String> {
    let base_path = project_root().join(FRAGMENT_BASE);
    let base_text = std::fs::read_to_string(&base_path)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", base_path.display()));
    let mut spec = yaml_mapping(&base_text).expect("the base spec is a mapping");
    let fragment = yaml_mapping(fragment)?;
    if fragment.contains_key("imports") {
        spec.remove("road");
    }
    spec.extend(fragment);
    // JSON is a subset of YAML, so the YAML parser reads this text.
    Ok(serde_json::Value::Object(spec).to_string())
}

/// Run the check that the tags of `block` select. `Ok(false)` means the block is skipped.
fn check(block: &YamlBlock) -> std::result::Result<bool, String> {
    let tags: Vec<&str> = block.tags.iter().map(String::as_str).collect();
    let full_spec = block
        .text
        .lines()
        .any(|line| line.starts_with("scenario_type:"));
    match tags.as_slice() {
        ["skip"] => Ok(false),
        ["new-type"] => {
            match parse_as_reader(block, &block.text) {
                Err(e) if e.to_string().contains("unknown variant") => {}
                Err(e) => {
                    return Err(format!(
                        "fails with an error other than `unknown variant`: {e}"
                    ))
                }
                Ok(()) => {
                    return Err("parses, so the scenario type is not new: remove `new-type`".into())
                }
            }
            let existing: String = block
                .text
                .lines()
                .map(|line| {
                    if line.starts_with("scenario_type:") {
                        format!("scenario_type: {EXISTING_TYPE}\n")
                    } else {
                        format!("{line}\n")
                    }
                })
                .collect();
            parse_as_reader(block, &existing)
                .map(|()| true)
                .map_err(|e| format!("does not parse with `scenario_type: {EXISTING_TYPE}`: {e}"))
        }
        [] if full_spec => parse_as_reader(block, &block.text)
            .map(|()| true)
            .map_err(|e| format!("full spec does not parse: {e}")),
        [] | ["fragment"] => {
            let merged =
                into_base(&block.text).map_err(|e| format!("fragment is not a mapping: {e}"))?;
            parse_as_reader(block, &merged)
                .map(|()| true)
                .map_err(|e| format!("fragment does not parse in {FRAGMENT_BASE}: {e}"))
        }
        _ => Err(format!(
            "unknown fence info `yaml {}`; use `fragment`, `new-type` or `skip`",
            block.tags.join(" ")
        )),
    }
}

/// F1, F8 and F10 of the scenario-weaver-docs audit were doc examples that did not parse,
/// and no check read them. The `docs/optimizer.md` block keeps the contract of the old
/// doc-snippet test of `optimizer_test.rs`: the YAML spelling of `optimization_target`.
#[test]
fn every_yaml_block_of_the_docs_parses() {
    let mut checked = 0;
    let mut skipped = Vec::new();
    let mut failures = Vec::new();
    for doc in markdown_files() {
        for block in yaml_blocks(&doc) {
            match check(&block) {
                Ok(true) => checked += 1,
                Ok(false) => skipped.push(block.location()),
                Err(message) => failures.push(format!("FAIL {}: {message}", block.location())),
            }
        }
    }
    println!(
        "checked {checked} YAML blocks; skipped {}: {skipped:?}",
        skipped.len()
    );
    assert!(
        failures.is_empty(),
        "{} YAML block(s) of the docs do not pass:\n{}",
        failures.len(),
        failures.join("\n")
    );
    assert!(checked > 0, "the test found no YAML block to check");
}
