//! Error types for ScenarioWeaver

use thiserror::Error;

/// All errors that can occur during scenario generation, export, or validation.
///
/// A later version can add a variant. Thus a `match` on this enum needs a wildcard arm.
///
/// An error shows each inner error one time: in its text, or through
/// [`source()`](std::error::Error::source), not in both. Thus a report that prints the chain of
/// sources (`anyhow` prints it after "Caused by") shows each cause one time.
#[derive(Error, Debug)]
#[non_exhaustive]
pub enum ScenarioGenError {
    /// The input YAML could not be deserialized into a [`ScenarioSpec`](crate::dsl::types::ScenarioSpec).
    /// The field is the error of the parser, with the line and the column when the parser
    /// knows them. The text of this variant contains it, thus `source()` gives `None`. The
    /// type of the parser error is not part of the API.
    #[error("Failed to parse YAML: {0}")]
    YamlParse(Box<dyn std::error::Error + Send + Sync>),

    /// JSON serialization of the output scenario failed.
    /// The field is the error of the serializer. The text of this variant contains it, thus
    /// `source()` gives `None`. The type of the serializer error is not part of the API.
    #[error("Failed to serialize JSON: {0}")]
    JsonSerialize(Box<dyn std::error::Error + Send + Sync>),

    /// The Z3 solver proved no solution exists for the given constraints.
    /// This typically means the specification is over-constrained (e.g., impossible
    /// lane change duration at the given speed).
    #[error("Z3 solver returned UNSAT - no valid scenario exists")]
    Unsatisfiable,

    /// The parsed YAML is syntactically valid but semantically invalid
    /// (e.g., missing ego actor, lane index out of range).
    #[error("Invalid DSL specification: {0}")]
    InvalidSpec(String),

    /// The Z3 model was SAT but trajectory extraction failed
    /// (e.g., a variable could not be evaluated).
    #[error("Scenario extraction failed: {0}")]
    ExtractionFailed(String),

    /// OpenSCENARIO XML generation failed.
    #[error("OpenSCENARIO export failed: {0}")]
    XoscExport(String),

    /// GIF animation encoding failed (frame rendering or encoding error).
    #[error("GIF export failed: {0}")]
    GifExport(String),

    /// OpenLabel JSON export failed.
    #[error("OpenLabel export failed: {0}")]
    OpenLabelExport(String),

    /// File system I/O error (reading YAML, writing output files).
    /// `source()` gives the I/O error. The text of this variant does not contain it.
    #[error("I/O error")]
    Io(#[from] std::io::Error),

    /// A Z3 model value could not be parsed to a numeric type.
    #[error("Z3 model parsing failed: {0}")]
    Z3ModelParsing(String),

    /// The embedded font for GIF text rendering could not be loaded.
    #[error("Font loading failed: {0}")]
    FontLoading(String),

    /// The YAML has correct syntax but unexpected structure for import merging.
    #[error("YAML structure error: {0}")]
    YamlStructure(String),

    /// An actor ID referenced in a constraint or query does not exist in the spec.
    #[error("Actor not found: {0}")]
    ActorNotFound(String),

    /// Writing generated scenario output files (JSON/XOSC/XODR/SVG/GIF/OpenLabel) failed.
    /// Kept distinct from `ExtractionFailed` so a full disk or permissions error is
    /// reported as what it is, not laundered through "Scenario extraction failed".
    #[error("Failed to write scenario output: {0}")]
    OutputWrite(String),

    /// The Z3 solver returned UNKNOWN (timeout or incompleteness), not a proof that no
    /// scenario exists. Distinct from `Unsatisfiable` so callers can tell "we proved
    /// there is no solution" apart from "we could not decide" — the encoding is meant
    /// to stay in decidable linear arithmetic, and this variant is the signal that it
    /// drifted out of that fragment (or that Z3 timed out).
    #[error(
        "Z3 solver returned UNKNOWN (timeout or incompleteness) - unable to determine \
         whether a valid scenario exists; this does not mean none exists"
    )]
    SolverUnknown,
}

/// Convenience alias used throughout the crate.
pub type Result<T> = std::result::Result<T, ScenarioGenError>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn display_solver_unknown() {
        let e = ScenarioGenError::SolverUnknown;
        let msg = e.to_string().to_lowercase();
        assert!(msg.contains("unknown"), "got: {msg}");
        assert!(
            !msg.contains("unsat"),
            "SolverUnknown must not read as a proof of unsatisfiability, got: {msg}"
        );
    }

    /// A report that prints an error and its chain of sources (`anyhow` prints "Caused by")
    /// shows each inner error one time (F25). The rule is in the docs of
    /// `std::error::Error`: the outer error gives the inner error through `source()` or in
    /// its text, not both. `Io` gives it through `source()`, `YamlParse` in its text.
    #[test]
    fn each_cause_shows_one_time_in_the_chain() {
        let io: ScenarioGenError =
            std::io::Error::new(std::io::ErrorKind::NotFound, "file missing").into();
        assert!(matches!(io, ScenarioGenError::Io(_)), "got: {io:?}");
        let yaml = crate::dsl::parser::parse_yaml("{{{{not yaml").unwrap_err();
        let ScenarioGenError::YamlParse(parser_error) = &yaml else {
            panic!("expected YamlParse, got: {yaml:?}");
        };
        let parser_text = parser_error.to_string();
        for (error, cause) in [(&io, "file missing"), (&yaml, parser_text.as_str())] {
            let mut chain = Vec::new();
            let mut next: Option<&dyn std::error::Error> = Some(error);
            while let Some(link) = next {
                chain.push(link.to_string());
                next = link.source();
            }
            let shown = chain.iter().filter(|text| text.contains(cause)).count();
            assert_eq!(shown, 1, "`{cause}` must show one time in {chain:#?}");
        }
    }
}
