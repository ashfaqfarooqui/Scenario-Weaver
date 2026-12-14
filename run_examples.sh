#!/usr/bin/env bash

# run_examples.sh
#
# Build ScenarioWeaver and run all (or selected) examples, writing each
# scenario's outputs to output/<example_name>/.
#
# Standard examples are run without optimization flags.
# Optimizer examples (*_optimize_*) are run separately with --optimize <target>.
#
# Usage:
#   ./run_examples.sh                      # run all examples (standard + optimizer)
#   ./run_examples.sh cut_in_left          # run one standard example by name (no .yaml)
#   ./run_examples.sh cut_in_left_optimize_min_ttc  # run one optimizer example
#   ./run_examples.sh cut_in_left overtake_left  # run several
#   ./run_examples.sh --no-build           # skip cargo build
#
# Output:
#   output/<example_name>/scenario_*.json
#   output/<example_name>/scenario_*.xosc
#   output/<example_name>/scenario_*.xodr
#   output/<example_name>/scenario_*.svg
#   output/<example_name>/scenario_*.gif
#   output/<example_name>/scenario_*.ol.json

set -euo pipefail

EXAMPLES_DIR="examples"
OUTPUT_DIR="output"
BINARY="./target/release/scenario-weaver"

# ── Helpers ───────────────────────────────────────────────────────────────────
# Count the scenarios of one output folder: scenario.json and scenario_<n>.json.
# The OpenLABEL files (*.ol.json) are not scenarios.
count_scenarios() {
    find "$1" -maxdepth 1 -type f -name 'scenario*.json' ! -name '*.ol.json' | wc -l | tr -d ' '
}

# Remove the old output of one example. Never remove with an empty name.
clear_output() {
    local dir="$1"
    if [[ -z "$dir" || "$dir" == "/" || "$dir" == "$OUTPUT_DIR" || "$dir" == "$OUTPUT_DIR/" ]]; then
        fail "Refusing to clear '$dir'"
        exit 1
    fi
    command rm -rf -- "$dir"
}

# ── Colour helpers ────────────────────────────────────────────────────────────
GREEN='\033[0;32m'
RED='\033[0;31m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
RESET='\033[0m'

ok()   { echo -e "${GREEN}[ok]${RESET}  $*"; }
fail() { echo -e "${RED}[fail]${RESET} $*"; }
info() { echo -e "${CYAN}[info]${RESET} $*"; }
warn() { echo -e "${YELLOW}[warn]${RESET} $*"; }

# ── Parse arguments ───────────────────────────────────────────────────────────
BUILD=true
SELECTED=()

for arg in "$@"; do
    case "$arg" in
        --no-build) BUILD=false ;;
        *)          SELECTED+=("$arg") ;;
    esac
done

# ── Build ─────────────────────────────────────────────────────────────────────
if $BUILD; then
    info "Building release binary..."
    cargo build --release 2>&1 | tail -3
fi

if [[ ! -x "$BINARY" ]]; then
    fail "Binary not found at $BINARY. Run without --no-build."
    exit 1
fi

# ── Collect examples to run ───────────────────────────────────────────────────
# Optimizer examples are handled separately below; exclude them from the standard run.
is_optimizer_example() {
    local name="$1"
    [[ "$name" == *_optimize_* ]]
}

if [[ ${#SELECTED[@]} -gt 0 ]]; then
    EXAMPLES=()
    for name in "${SELECTED[@]}"; do
        yaml="$EXAMPLES_DIR/${name%.yaml}.yaml"
        if [[ ! -f "$yaml" ]]; then
            warn "Example not found: $yaml (skipping)"
        elif is_optimizer_example "$(basename "$yaml" .yaml)"; then
            : # handled in optimizer section
        else
            EXAMPLES+=("$yaml")
        fi
    done
else
    EXAMPLES=()
    for yaml in $(ls "$EXAMPLES_DIR"/*.yaml 2>/dev/null | sort); do
        name=$(basename "$yaml" .yaml)
        is_optimizer_example "$name" || EXAMPLES+=("$yaml")
    done
fi

if [[ ${#EXAMPLES[@]} -eq 0 ]] && [[ ${#SELECTED[@]} -eq 0 ]]; then
    fail "No examples found."
    exit 1
fi

# ── Run each example ──────────────────────────────────────────────────────────
PASS=0
FAIL=0
TOTAL=0
FAIL_NAMES=()

echo ""
info "Running ${#EXAMPLES[@]} example(s)..."
echo ""

for yaml in "${EXAMPLES[@]}"; do
    name=$(basename "$yaml" .yaml)
    out="$OUTPUT_DIR/$name"
    clear_output "$out"
    mkdir -p "$out"

    printf "  %-45s" "$name"

    start=$SECONDS
    if "$BINARY" -i "$yaml" -o "$out/" > "$out/run.log" 2>&1; then
        elapsed=$(( SECONDS - start ))
        count=$(count_scenarios "$out")
        ok "${count} scenario(s) in ${elapsed}s"
        TOTAL=$(( TOTAL + count ))
        PASS=$(( PASS + 1 ))
    else
        elapsed=$(( SECONDS - start ))
        fail "FAILED after ${elapsed}s  (see $out/run.log)"
        FAIL=$(( FAIL + 1 ))
        FAIL_NAMES+=("$name")
    fi
done

# ── Run optimizer examples ────────────────────────────────────────────────────
# Optimizer examples have optimization_target in their YAML, but we also pass
# --optimize on the CLI to demonstrate both approaches. Note the two spellings
# differ: YAML is snake_case (`minimize_ttc`), the CLI is kebab-case (`min-ttc`).
# `max-severity` maximises the highest same-lane closing speed — see docs/optimizer.md.

# The examples come from the file names: examples/*_optimize_*.yaml. The CLI
# target is the part after "_optimize_", with "_" changed to "-".
OPTIMIZER_EXAMPLES=()
for yaml in "$EXAMPLES_DIR"/*_optimize_*.yaml; do
    [[ -f "$yaml" ]] || continue
    name=$(basename "$yaml" .yaml)
    target="${name##*_optimize_}"
    OPTIMIZER_EXAMPLES+=("${name}:${target//_/-}")
done

# Only run optimizer examples if running all, or if a selected example matches
RUN_OPTIMIZER=false
if [[ ${#SELECTED[@]} -eq 0 ]]; then
    RUN_OPTIMIZER=true
else
    for sel in "${SELECTED[@]}"; do
        for entry in "${OPTIMIZER_EXAMPLES[@]}"; do
            name="${entry%%:*}"
            if [[ "$sel" == "$name" ]]; then
                RUN_OPTIMIZER=true
                break 2
            fi
        done
    done
fi

if $RUN_OPTIMIZER; then
    echo ""
    info "Running optimizer examples..."
    echo ""

    for entry in "${OPTIMIZER_EXAMPLES[@]}"; do
        name="${entry%%:*}"
        target="${entry##*:}"
        yaml="$EXAMPLES_DIR/${name}.yaml"

        # Skip if running selected and this isn't selected
        if [[ ${#SELECTED[@]} -gt 0 ]]; then
            found=false
            for sel in "${SELECTED[@]}"; do
                [[ "$sel" == "$name" ]] && found=true && break
            done
            $found || continue
        fi

        if [[ ! -f "$yaml" ]]; then
            warn "Optimizer example not found: $yaml (skipping)"
            continue
        fi

        out="$OUTPUT_DIR/${name}"
        clear_output "$out"
        mkdir -p "$out"

        printf "  %-45s" "$name (optimize: $target)"

        start=$SECONDS
        if "$BINARY" -i "$yaml" -o "$out/" --optimize "$target" > "$out/run.log" 2>&1; then
            elapsed=$(( SECONDS - start ))
            count=$(count_scenarios "$out")
            ok "${count} scenario(s) in ${elapsed}s"
            TOTAL=$(( TOTAL + count ))
            PASS=$(( PASS + 1 ))
        else
            elapsed=$(( SECONDS - start ))
            fail "FAILED after ${elapsed}s  (see $out/run.log)"
            FAIL=$(( FAIL + 1 ))
            FAIL_NAMES+=("$name")
        fi
    done
fi

# ── Summary ───────────────────────────────────────────────────────────────────
echo ""
echo "──────────────────────────────────────────"
info "Results: ${PASS} passed, ${FAIL} failed, ${TOTAL} scenario(s)"
if [[ ${#FAIL_NAMES[@]} -gt 0 ]]; then
    for n in "${FAIL_NAMES[@]}"; do
        fail "  $n"
    done
    exit 1
fi
echo ""
info "Outputs written to: $OUTPUT_DIR/"
