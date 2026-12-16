#!/usr/bin/env bash
# Replay generated scenarios in esmini.
#
# A local inspection tool. It is not part of the build, and the crate does not
# ship it. The script looks for esmini 3.8.1 in ../esmini-demo. If esmini is
# missing, the script prints the command that downloads it.
#
# Options used here, from `esmini --help` (v3.8.1):
#   --osc <file>          OpenSCENARIO file to run
#   --window x y w h      viewer window geometry
#   --camera_mode <mode>  orbit | fixed | flex | flex-orbit | top | driver | custom
#   --headless            run without a viewer window
#   --disable_log         do not write log.txt next to the cwd
#   --info_text <mode>    0=none 1=current 2=per_object 3=both
#
# The generated .xosc references its road as a bare relative filepath
# (<LogicFile filepath="scenario_0.xodr"/>), so esmini must resolve it against
# the scenario's own directory - we cd there before launching.

set -euo pipefail

ESMINI_DIR="${ESMINI_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/esmini-demo}"
OUTPUT_DIR="${OUTPUT_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/output}"

list_only=0
headless=0
no_pause=0
index=""
camera="orbit"
declare -a patterns=()
declare -a extra=()

usage() {
    cat <<'USAGE'
usage: scripts/visualize_esmini.sh [options] [pattern ...]

Replays every generated scenario under output/ in esmini, one at a time.
A pattern filters by scenario directory name (substring match), e.g.

    scripts/visualize_esmini.sh cut_in            # every cut_in_* variant
    scripts/visualize_esmini.sh -n 0 cut_in_left  # just scenario_0
    scripts/visualize_esmini.sh -l                # list, run nothing

options:
  -l, --list            list what would be replayed, then exit
  -n, --index N         only the scenario with this index (batch runs only)
  -H, --headless        run without a viewer window (smoke test)
  -c, --camera MODE     camera mode: orbit (default), top, driver, flex, fixed
  -a, --no-pause        do not wait for a keypress between scenarios
      --esmini DIR      esmini install dir (default ../esmini-demo)
  -h, --help            this message
  --                    forward all remaining arguments to esmini

Set ESMINI_DIR or OUTPUT_DIR in the environment to override the defaults.
USAGE
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -l|--list)     list_only=1; shift ;;
        -H|--headless) headless=1; shift ;;
        -a|--no-pause) no_pause=1; shift ;;
        -n|--index)    index="$2"; shift 2 ;;
        -c|--camera)   camera="$2"; shift 2 ;;
        --esmini)      ESMINI_DIR="$2"; shift 2 ;;
        -h|--help)     usage; exit 0 ;;
        --)            shift; extra=("$@"); break ;;
        -*)            echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
        *)             patterns+=("$1"); shift ;;
    esac
done

esmini_bin="$ESMINI_DIR/bin/esmini"
if [[ ! -x "$esmini_bin" ]]; then
    cat >&2 <<EOF
esmini not found at $esmini_bin

Fetch it with:
  curl -sL -o /tmp/esmini.zip \\
    https://github.com/esmini/esmini/releases/download/v3.8.1/esmini-demo_Linux.zip
  unzip -q /tmp/esmini.zip -d "$(dirname "$ESMINI_DIR")"
EOF
    exit 1
fi

if [[ ! -d "$OUTPUT_DIR" ]]; then
    echo "no output directory at $OUTPUT_DIR - run the generator first" >&2
    exit 1
fi

# Collect scenarios. Batch runs produce scenario_<i>.xosc; single runs produce
# scenario.xosc. .ol.json siblings are not scenarios, and neither is anything
# without a matching .xodr.
declare -a files=()
while IFS= read -r -d '' f; do
    dir="$(dirname "$f")"
    name="$(basename "$dir")"

    if [[ ${#patterns[@]} -gt 0 ]]; then
        matched=0
        for p in "${patterns[@]}"; do
            [[ "$name" == *"$p"* ]] && matched=1 && break
        done
        [[ $matched -eq 1 ]] || continue
    fi

    if [[ -n "$index" ]]; then
        [[ "$(basename "$f")" == "scenario_${index}.xosc" ]] || continue
    fi

    [[ -f "${f%.xosc}.xodr" ]] || {
        echo "skipping $f - no matching .xodr" >&2
        continue
    }
    files+=("$f")
done < <(find "$OUTPUT_DIR" -name 'scenario*.xosc' -print0 | sort -z)

if [[ ${#files[@]} -eq 0 ]]; then
    echo "no scenarios matched" >&2
    exit 1
fi

if [[ $list_only -eq 1 ]]; then
    printf '%s\n' "${files[@]#"$OUTPUT_DIR/"}"
    echo "${#files[@]} scenario(s)"
    exit 0
fi

declare -a view_args=()
if [[ $headless -eq 1 ]]; then
    view_args=(--headless --fixed_timestep 0.05 --disable_stdout)
else
    view_args=(--window 60 60 1200 800 --camera_mode "$camera" --info_text 3)
fi

i=0
for f in "${files[@]}"; do
    i=$((i + 1))
    rel="${f#"$OUTPUT_DIR"/}"
    echo "[$i/${#files[@]}] $rel"

    # cd into the scenario dir so the relative LogicFile path resolves, and so
    # any stray esmini artifacts land in the already-gitignored output tree.
    (
        cd "$(dirname "$f")"
        "$esmini_bin" --osc "$(basename "$f")" \
            --disable_log \
            "${view_args[@]}" \
            ${extra[@]+"${extra[@]}"}
    ) || echo "  ! esmini exited $? on $rel" >&2

    if [[ $headless -eq 0 && $no_pause -eq 0 && $i -lt ${#files[@]} ]]; then
        read -r -p "  enter for next, q to stop: " reply
        [[ "$reply" == "q" ]] && break
    fi
done
