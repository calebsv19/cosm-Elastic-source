#!/bin/sh
set -eu

repo_root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
manifest="$repo_root/config/source_ownership.tsv"
actual_file=$(mktemp "${TMPDIR:-/tmp}/cms-source-actual.XXXXXX")
manifest_file=$(mktemp "${TMPDIR:-/tmp}/cms-source-manifest.XXXXXX")
duplicates_file=$(mktemp "${TMPDIR:-/tmp}/cms-source-duplicates.XXXXXX")
trap 'rm -f "$actual_file" "$manifest_file" "$duplicates_file"' EXIT HUP INT TERM

if [ "$(sed -n '1p' "$manifest")" != "path	owner	role" ]; then
    printf '%s\n' "FAIL: source ownership manifest header is invalid"
    exit 1
fi

(
    cd "$repo_root"
    find src tests tools -type f -name '*.c' | LC_ALL=C sort
) >"$actual_file"

awk -F '	' 'NR > 1 && NF > 0 && $1 != "" { print $1 }' "$manifest" | LC_ALL=C sort >"$manifest_file"
awk -F '	' 'NR > 1 && NF > 0 && $1 != "" { count[$1] += 1 } END { for (path in count) if (count[path] > 1) print path }' \
    "$manifest" >"$duplicates_file"

if [ -s "$duplicates_file" ]; then
    printf '%s\n' "FAIL: duplicate source ownership entries"
    sed -n '1,80p' "$duplicates_file"
    exit 1
fi

if ! diff -u "$manifest_file" "$actual_file"; then
    printf '%s\n' "FAIL: source ownership manifest does not match current C sources"
    exit 1
fi

printf '%s\n' "PASS: source ownership manifest covers every C source exactly once"
