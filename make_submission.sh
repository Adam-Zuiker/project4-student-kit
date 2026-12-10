#!/usr/bin/env bash
# Packages a completed starter/<lang> directory -- or any project directory of
# yours -- into submission.tar.gz, with that directory's own Makefile sitting
# at the archive root: the shape the handout's (docs/PROJECT4_IK.md)
# "Submission, building, and running" section requires. Run it from the kit
# root:
#   ./make_submission.sh <c|cpp|python|rust>     package starter/<lang>
#   ./make_submission.sh path/to/your/project    package that directory
# (If the script is not executable after unzipping, use `bash make_submission.sh ...`.)
set -euo pipefail

kit_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
languages=(c cpp python rust)

usage() {
    local joined
    joined="$(IFS='|'; echo "${languages[*]}")"
    echo "usage: $(basename "${BASH_SOURCE[0]}") <$joined|path/to/your/project>" >&2
    exit 2
}

lang="${1:-}"
[[ -n "$lang" ]] || usage
match=0
for candidate in "${languages[@]}"; do
    [[ "$candidate" == "$lang" ]] && match=1
done
if (( match )); then
    src_dir="$kit_root/starter/$lang"
elif [[ -d "$lang" ]]; then
    src_dir="$(cd "$lang" && pwd)"
else
    usage
fi
if [[ ! -f "$src_dir/Makefile" ]]; then
    echo "error: $src_dir has no Makefile -- is the starter kit intact?" >&2
    exit 1
fi

output="$kit_root/submission.tar.gz"

# List top-level entries by name (rather than tarring "."), so the archive has
# no "." member and every path starts with one of your own files. A compiled
# program at the top level (such as the C or C++ starter's `main`) is left
# out: `make build` recreates it, and submissions carry source, not binaries.
entries=()
while IFS= read -r entry; do
    if [[ -f "$src_dir/$entry" && "$(head -c 4 "$src_dir/$entry" | od -An -c | tr -d ' ')" == '177ELF' ]]; then
        echo "leaving out $entry (a compiled program; make build recreates it)" >&2
        continue
    fi
    entries+=("$entry")
done < <(
    shopt -s dotglob nullglob
    for path in "$src_dir"/*; do
        printf '%s\n' "$(basename "$path")"
    done | sort
)

# Build output is left out: the top-level build/, bin/ and target/ directories
# only (a source directory such as src/bin/ is kept), and tests/.build/,
# __pycache__ and compiled Python anywhere.
# (Edited for macOS bsdtar, which has no --anchored/--no-anchored: every
# pattern now matches at any depth. Harmless for this Python project, which
# has no build/, bin/ or target/ directories anywhere.)
# (Edited for macOS: COPYFILE_DISABLE=1 stops bsdtar from adding an
# AppleDouble "._<name>" entry for every file with extended attributes, e.g.
# com.apple.quarantine on downloaded files. The grader's compileall fails on
# src/._*.py with "source code string cannot contain null bytes". It is
# ignored on Linux.)
export COPYFILE_DISABLE=1
tar --exclude-vcs \
    --exclude='build' --exclude='bin' --exclude='target' \
    --exclude='.build' --exclude='__pycache__' --exclude='*.pyc' --exclude='*.pyo' \
    --exclude='.DS_Store' --exclude='._*' \
    -C "$src_dir" -czf "$output" "${entries[@]}"

# macOS tar hides AppleDouble entries when listing, so check the raw entries.
if command -v python3 >/dev/null; then
    if ! python3 - "$output" <<'PY'
import sys, tarfile
bad = [n for n in tarfile.open(sys.argv[1]).getnames() if n.rsplit("/", 1)[-1].startswith("._")]
if bad:
    sys.exit("error: archive contains macOS AppleDouble files: " + ", ".join(bad[:5]))
PY
    then
        rm -f "$output"
        exit 1
    fi
fi

# Sanity-check the shape we just produced before handing it to you: the
# handout requires the Makefile at the archive root.
# (List into a variable first: `tar -t | grep -q` under pipefail fails
# spuriously on a large archive, because grep -q exits early and tar dies of
# SIGPIPE -- e.g. the Rust starter with its vendored crate.)
listing="$(tar -tzf "$output" | sed 's#^\./##')"
if ! grep -qx 'Makefile' <<<"$listing"; then
    echo "error: produced archive has no top-level Makefile -- this is a bug in $(basename "${BASH_SOURCE[0]}")" >&2
    rm -f "$output"
    exit 1
fi

echo "wrote $output ($(du -h "$output" | cut -f1)) from $src_dir"
