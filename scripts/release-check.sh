#!/usr/bin/env bash
#
# release-check.sh — local release gate for scenario-weaver.
#
# check.sh covers the commit gate. This script runs check.sh and then the
# checks that a crates.io release needs. There is no CI on the web, so
# this script is the only place where these checks run.
#
# Steps:
#   1. scripts/check.sh               gating
#   2. cargo doc --no-deps            gating (DOCS_CLEAN=1)
#   3. esmini replay                  gating when esmini is there; else one SKIP line
#   4. cargo publish --dry-run        gating; also fails on "yanked", "manifest has no"
#                                     and a package file list that differs from the expected one
#   5. cargo audit (RUSTSEC)          gating
#   6. MSRV build                     gating; the version comes from Cargo.toml
#   7. cargo tarpaulin                report-only; prints the src/ total
#
# Tools: cargo-nextest, cargo-tarpaulin and cargo-audit are in the dev shell
# (flake.nix). Run `nix develop` first.
#
# Usage:
#   SCENARIO_WEAVER_GATE=1 scripts/release-check.sh
#   SCENARIO_WEAVER_GATE=1 scripts/release-check.sh --skip-check   # skip step 1 when check.sh just passed

set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

SKIP_CHECK=0
for arg in "$@"; do
  case "$arg" in
    --skip-check) SKIP_CHECK=1 ;;
    *)
      echo "release-check.sh: unknown argument: $arg" >&2
      echo "usage: $0 [--skip-check]" >&2
      exit 2
      ;;
  esac
done

# --- Gate ownership guard -------------------------------------------------
#
# Step 1 runs check.sh (4-6 minutes), and tarpaulin adds more. Do not launch
# this script detached: a backgrounded run cannot be waited on usefully. The
# orchestrator owns it. A task agent runs the targeted commands that are
# documented at the top of the guard in scripts/check.sh.
#
if [[ "${SCENARIO_WEAVER_GATE:-}" != "1" ]]; then
  cat >&2 <<'GATE_EOF'
release-check.sh: refusing to run.

This is the full release gate (check.sh plus the release checks). It is owned
by the orchestrator, not by per-issue task agents. It must never be
backgrounded.

If you are a task agent: do not run this script. Run the targeted commands
documented at the top of the guard in scripts/check.sh, and ask the
orchestrator to run the gate for you.

If you are the orchestrator and you are running this in the FOREGROUND:

    SCENARIO_WEAVER_GATE=1 scripts/release-check.sh

GATE_EOF
  exit 3
fi

# Each entry: "name|status|gating(0/1)|detail"
declare -a RESULTS=()
OVERALL_FAIL=0

# record NAME STATUS GATING DETAIL — a failing gating step sets OVERALL_FAIL.
record() {
  local name="$1" status="$2" gating="$3" detail="$4"
  RESULTS+=("$name|$status|$gating|$detail")
  if [[ "$status" == "fail" && "$gating" -eq 1 ]]; then
    OVERALL_FAIL=1
  fi
}

# run_capture NAME CMD... — print the step header, run CMD, echo its output.
# Sets LAST_OUTPUT and LAST_STATUS for the caller.
run_capture() {
  local name="$1"
  shift
  echo
  echo "==> $name"
  LAST_OUTPUT="$("$@" 2>&1)"
  LAST_STATUS=$?
  echo "$LAST_OUTPUT"
}

# need_tool NAME TOOL — record a failure and return 1 when TOOL is not on PATH.
need_tool() {
  local name="$1" tool="$2"
  if ! command -v "$tool" >/dev/null 2>&1; then
    echo
    echo "==> $name"
    echo "$tool not found. Run this script inside 'nix develop' (see flake.nix)."
    record "$name" fail 1 "$tool not found; run inside 'nix develop'"
    return 1
  fi
  return 0
}

# 1. scripts/check.sh (gating)
if [[ "$SKIP_CHECK" -eq 1 ]]; then
  record "scripts/check.sh" skipped 1 "--skip-check"
else
  run_capture "scripts/check.sh" "$REPO_ROOT/scripts/check.sh"
  if [[ $LAST_STATUS -eq 0 ]]; then
    record "scripts/check.sh" pass 1 ""
  else
    record "scripts/check.sh" fail 1 "exit code $LAST_STATUS"
  fi
fi

# 2. cargo doc --no-deps with -D warnings.
# The docs are clean, so the step gates. Set DOCS_CLEAN=0 only to
# report without gating.
DOCS_CLEAN=1
doc_gating=$DOCS_CLEAN
run_capture "cargo doc --no-deps (RUSTDOCFLAGS=-D warnings)" env RUSTDOCFLAGS="-D warnings" cargo doc --no-deps
if [[ $LAST_STATUS -eq 0 ]]; then
  record "cargo doc --no-deps" pass "$doc_gating" ""
else
  doc_errors="$(grep -cE '^error' <<<"$LAST_OUTPUT" || true)"
  if [[ "$doc_gating" -eq 1 ]]; then
    record "cargo doc --no-deps" fail 1 "${doc_errors} rustdoc error line(s)"
  else
    record "cargo doc --no-deps" report 0 "${doc_errors} rustdoc error line(s), docs are not clean yet"
  fi
fi

# 3. esmini replay (gating when esmini is there).
# This step replays four examples in esmini and compares each logged pose with the solver
# trajectory (scripts/esmini_compare.py, position limit 0.1 m; the script turns the esmini
# trajectory filter off). esmini is the binary in ESMINI_BIN, else esmini-demo/bin/esmini
# next to the repository (the default of the script). If the binary is not an executable
# file, the step prints one SKIP line and does not fail. If it is there, a failure of any
# example fails the gate. Exit codes of the script: 0 pass, 1 a limit is exceeded, 2 esmini
# failed.
ESMINI_EXAMPLES="longitudinal_follow_lead pedestrian_crossing head_on_near_miss crossing_left_turn_after_straight"
esmini_bin="${ESMINI_BIN:-$REPO_ROOT/../esmini-demo/bin/esmini}"
if [[ ! -x "$esmini_bin" || -d "$esmini_bin" ]]; then
  echo
  echo "==> esmini replay"
  echo "SKIP esmini replay: no esmini binary at ${esmini_bin} (set ESMINI_BIN)"
  record "esmini replay" skipped 1 "no esmini binary at ${esmini_bin}"
else
  esmini_pass=0
  esmini_fail=0
  for esmini_example in $ESMINI_EXAMPLES; do
    run_capture "esmini replay: ${esmini_example}" python3 -I "$REPO_ROOT/scripts/esmini_compare.py" \
      --esmini "$esmini_bin" --max-position-error 0.1 "examples/${esmini_example}.yaml"
    if [[ $LAST_STATUS -eq 0 ]]; then
      esmini_pass=$((esmini_pass + 1))
    else
      esmini_fail=$((esmini_fail + 1))
      echo "esmini replay of ${esmini_example} failed (exit code ${LAST_STATUS})"
    fi
  done
  if [[ $esmini_fail -eq 0 ]]; then
    record "esmini replay" pass 1 "${esmini_pass} of 4 examples pass at 0.1 m"
  else
    record "esmini replay" fail 1 "${esmini_fail} of 4 examples fail at 0.1 m"
  fi
fi

# 4. cargo publish --dry-run (gating)
# Fails on a non-zero exit, on a yanked package, and on missing manifest fields.
# It also fails when the top-level paths of the package differ from the expected set.
# The check uses the top-level path of each file, so a new file under src/ or
# docs/ does not break it. Update PACKAGE_TOP_LEVEL when `include` changes in Cargo.toml.
# `--allow-dirty` only lets the list run on a dirty tree. The dry-run below does not use it.
PACKAGE_TOP_LEVEL=".cargo_vcs_info.json Cargo.lock Cargo.toml Cargo.toml.orig LICENSE README.md assets docs examples roads src"
run_capture "cargo publish --dry-run" cargo publish --dry-run --locked
publish_yanked="$(grep -ci 'yanked' <<<"$LAST_OUTPUT" || true)"
publish_missing="$(grep -ci 'manifest has no' <<<"$LAST_OUTPUT" || true)"
publish_status=$LAST_STATUS
package_list="$(cargo package --list --locked --allow-dirty 2>/dev/null)"
package_top="$(cut -d/ -f1 <<<"$package_list" | LC_ALL=C sort -u | paste -sd' ')"
package_expected="$(printf '%s\n' $PACKAGE_TOP_LEVEL | LC_ALL=C sort -u | paste -sd' ')"
if [[ $publish_status -ne 0 ]]; then
  record "cargo publish --dry-run" fail 1 "exit code $publish_status"
elif [[ "$package_top" != "$package_expected" ]]; then
  echo "package top-level paths: $package_top"
  echo "expected top-level paths: $package_expected"
  record "cargo publish --dry-run" fail 1 "package paths differ from the expected set: $package_top"
elif [[ "$publish_yanked" -gt 0 || "$publish_missing" -gt 0 ]]; then
  record "cargo publish --dry-run" fail 1 "${publish_yanked} 'yanked' line(s), ${publish_missing} 'manifest has no' line(s)"
else
  record "cargo publish --dry-run" pass 1 "0 yanked, 0 'manifest has no', file list matches the expected set"
fi

# 5. RUSTSEC audit (gating). cargo-audit exits non-zero when it finds a
# vulnerability. Warnings (unmaintained, unsound, yanked) do not fail it.
# Docs: https://github.com/rustsec/rustsec/blob/main/cargo-audit/README.md
if need_tool "cargo audit" cargo-audit; then
  run_capture "cargo audit" cargo audit
  audit_vulns="$(grep -oE '[0-9]+ vulnerabilit(y|ies) found' <<<"$LAST_OUTPUT" | grep -oE '^[0-9]+' || true)"
  if [[ $LAST_STATUS -eq 0 ]]; then
    record "cargo audit" pass 1 "no vulnerabilities"
  else
    record "cargo audit" fail 1 "${audit_vulns:-?} vulnerabilities (exit code $LAST_STATUS)"
  fi
fi

# 6. MSRV build (gating). The version is the `rust-version` field of Cargo.toml.
# The toolchain must be installed: `rustup toolchain install <version>`.
# `cargo` in some shells is not the rustup proxy, so use `rustup run`.
msrv="$(sed -nE 's/^rust-version *= *"([^"]+)".*/\1/p' Cargo.toml | head -n 1)"
# rustup does not accept "1.90" as a toolchain name; it needs "1.90.0".
[[ "$msrv" =~ ^[0-9]+\.[0-9]+$ ]] && msrv="${msrv}.0"
if [[ -z "$msrv" ]]; then
  record "MSRV build" fail 1 "no rust-version in Cargo.toml"
elif ! command -v rustup >/dev/null 2>&1; then
  record "MSRV build (${msrv})" fail 1 "rustup not found"
else
  CARGO_TARGET_DIR="$REPO_ROOT/target/msrv" run_capture "MSRV build: rustup run ${msrv} cargo check --locked" \
    rustup run "$msrv" cargo check --locked
  if [[ $LAST_STATUS -eq 0 ]]; then
    record "MSRV build (${msrv})" pass 1 ""
  else
    record "MSRV build (${msrv})" fail 1 "exit code $LAST_STATUS; is toolchain ${msrv} installed?"
  fi
fi

# 7. cargo tarpaulin (report only). Exclude tests/ and target/, so that the generated
# z3-sys bindings.rs is not counted. The src/ total is read from the JSON report.
if need_tool "cargo tarpaulin" cargo-tarpaulin; then
  cov_dir="$REPO_ROOT/target/tarpaulin-report"
  run_capture "cargo tarpaulin (src/ coverage)" cargo tarpaulin --engine llvm --skip-clean \
    --target-dir target/tarpaulin --timeout 600 --out Json --output-dir "$cov_dir" \
    --exclude-files 'tests/*' 'target/*'
  if [[ $LAST_STATUS -ne 0 ]]; then
    record "cargo tarpaulin" report 0 "exit code $LAST_STATUS"
  else
    cov_detail="$(python3 -I - "$cov_dir/tarpaulin-report.json" "$REPO_ROOT" <<'PY'
import json, os, sys
report = json.load(open(sys.argv[1]))
root = sys.argv[2].rstrip("/") + "/"
covered = coverable = 0
for f in report["files"]:
    path = os.path.join(*f["path"])
    rel = path[len(root):] if path.startswith(root) else path
    if rel.startswith("src/"):
        covered += f["covered"]
        coverable += f["coverable"]
pct = 100.0 * covered / coverable if coverable else 0.0
print(f"src/ line coverage {pct:.2f} % ({covered}/{coverable})")
PY
)"
    echo "$cov_detail"
    record "cargo tarpaulin" report 0 "$cov_detail"
  fi
fi

# ---- summary ----
echo
echo "============== release-check.sh summary =============="
printf '%-55s %-8s %-9s %s\n' "STEP" "STATUS" "GATING" "DETAIL"
for entry in "${RESULTS[@]}"; do
  IFS='|' read -r name status gating detail <<<"$entry"
  gate_label="report"
  [[ "$gating" -eq 1 ]] && gate_label="gating"
  printf '%-55s %-8s %-9s %s\n' "$name" "$status" "$gate_label" "$detail"
done
echo "======================================================"

if [[ "$OVERALL_FAIL" -eq 1 ]]; then
  echo "RESULT: FAIL — one or more gating steps failed. See details above."
  exit 1
else
  echo "RESULT: PASS — all gating steps passed."
  exit 0
fi
