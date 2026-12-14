#!/usr/bin/env bash

# sdb_package.sh
#
# Package the scenarios in a ScenarioWeaver output folder as ZIP files that
# `sdb-cli upload --zip <file>` (and the ScenarioDB web upload) accept.
# One scenario gives one ZIP.
#
# Usage:
#   scripts/sdb_package.sh [--with-extras] [OUTPUT_DIR] [ZIP_DIR]
#
#   OUTPUT_DIR     folder that run_examples.sh or `scenario-weaver -o` wrote
#                  (default: output). The script finds every scenario.xosc and
#                  scenario_<n>.xosc in
#                  it and in its sub-folders.
#   ZIP_DIR        folder for the ZIP files (default: sdb_upload)
#   --with-extras  also put the trajectory JSON, the SVG and the GIF in the
#                  ZIP, in the folder extras/
#
# Layout of one ZIP (output/cut_in_left/scenario_0.xosc → cut_in_left_0.zip;
# a folder with one scenario.xosc gives <folder>.zip):
#   cut_in_left_0.xosc     the scenario; the one .xosc at the root (sdb-cli rule)
#   scenario_0.xodr        the road, at the path of RoadNetwork/LogicFile
#   cut_in_left_0.json     the OpenLABEL tags (copy of scenario_0.ol.json).
#                          sdb-cli reads the manual tags from <xosc stem>.json,
#                          from its top-level "openlabel" key.
#   extras/                only with --with-extras
#
# sdb-cli gives the scenario the ID <xosc stem>_<16 hex of the content hash>,
# so the .xosc gets the name of its example folder.
#
# Upload all the ZIP files:
#   for z in sdb_upload/*.zip; do sdb-cli upload --zip "$z"; done

set -euo pipefail

WITH_EXTRAS=false
ARGS=()
for arg in "$@"; do
    case "$arg" in
        --with-extras) WITH_EXTRAS=true ;;
        -h|--help)     sed -n '5,34p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)             ARGS+=("$arg") ;;
    esac
done

OUTPUT_DIR="${ARGS[0]:-output}"
ZIP_DIR="${ARGS[1]:-sdb_upload}"

if ! command -v zip > /dev/null; then
    echo "error: the zip command is not installed" >&2
    exit 1
fi
if [[ ! -d "$OUTPUT_DIR" ]]; then
    echo "error: no folder $OUTPUT_DIR (run ./run_examples.sh first)" >&2
    exit 1
fi

mkdir -p "$ZIP_DIR"
ZIP_DIR_ABS="$(cd "$ZIP_DIR" && pwd)"
STAGE_ROOT="$(mktemp -d)"
trap 'command rm -rf "$STAGE_ROOT"' EXIT

# Remove the old ZIP files of ZIP_DIR, so an upload does not send stale ZIPs.
find "$ZIP_DIR_ABS" -maxdepth 1 -type f -name '*.zip' -delete

PACKED=0
WARNED=0
declare -A ZIP_SOURCE=()   # ZIP name -> source folder, to find equal names

while IFS= read -r -d '' xosc; do
    dir="$(dirname "$xosc")"
    stem="$(basename "$xosc" .xosc)"          # scenario or scenario_0
    # The example name is the folder name. For a scenario written straight
    # into OUTPUT_DIR, use the name of OUTPUT_DIR.
    example="$(basename "$(cd "$dir" && pwd)")"
    if [[ "$stem" == scenario ]]; then
        name="$example"                       # one scenario in the folder
    else
        name="${example}_${stem#scenario_}"   # batch: one of several
    fi

    if [[ -n "${ZIP_SOURCE[$name]:-}" ]]; then
        echo "error: two folders give the ZIP name $name.zip: '${ZIP_SOURCE[$name]}' and '$dir'" >&2
        exit 1
    fi
    ZIP_SOURCE[$name]="$dir"

    stage="$STAGE_ROOT/$name"
    mkdir -p "$stage"
    cp "$xosc" "$stage/$name.xosc"

    # Copy each file that a LogicFile references, at its relative path.
    missing=false
    while IFS= read -r ref; do
        [[ -z "$ref" ]] && continue
        if [[ "$ref" == /* || "$ref" == *..* ]]; then
            echo "warn: $xosc: LogicFile '$ref' is not a relative path in the folder; sdb-cli rejects it" >&2
            missing=true
            continue
        fi
        if [[ ! -f "$dir/$ref" ]]; then
            echo "warn: $xosc: LogicFile '$ref' not found" >&2
            missing=true
            continue
        fi
        mkdir -p "$stage/$(dirname "$ref")"
        cp "$dir/$ref" "$stage/$ref"
    done < <(grep -o 'filepath="[^"]*"' "$xosc" | sed 's/^filepath="//; s/"$//' | sort -u)

    if $missing; then
        echo "skip: $name (missing road file)" >&2
        WARNED=$(( WARNED + 1 ))
        continue
    fi

    if [[ -f "$dir/$stem.ol.json" ]]; then
        cp "$dir/$stem.ol.json" "$stage/$name.json"
    else
        echo "warn: $name: no $stem.ol.json, the ZIP has no OpenLABEL tags" >&2
        WARNED=$(( WARNED + 1 ))
    fi

    if $WITH_EXTRAS; then
        mkdir -p "$stage/extras"
        for ext in json svg gif; do
            [[ -f "$dir/$stem.$ext" ]] && cp "$dir/$stem.$ext" "$stage/extras/$stem.$ext"
        done
    fi

    zip_file="$ZIP_DIR_ABS/$name.zip"
    # -X: no extra file attributes. Run from the stage folder so the .xosc is
    # at the root of the ZIP.
    (cd "$stage" && zip -q -X -r "$zip_file" .)
    PACKED=$(( PACKED + 1 ))
done < <(find "$OUTPUT_DIR" -type f \( -name 'scenario.xosc' -o -name 'scenario_*.xosc' \) -print0 | sort -z)

echo "$PACKED ZIP file(s) in $ZIP_DIR/ ($WARNED warning(s))"
if (( PACKED == 0 )); then
    exit 1
fi
