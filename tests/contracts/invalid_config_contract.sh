#!/bin/sh
set -eu

repo_root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
expected=$(sed -n '1p' "$repo_root/tests/fixtures/invalid_build_profile.expected")
output_file=$(mktemp "${TMPDIR:-/tmp}/cms-invalid-config.XXXXXX")
trap 'rm -f "$output_file"' EXIT HUP INT TERM

if "${MAKE:-make}" --no-print-directory -C "$repo_root" \
    BUILD_PROFILE=invalid build >"$output_file" 2>&1; then
    printf '%s\n' "FAIL: invalid build profile unexpectedly succeeded"
    exit 1
fi

if ! grep -F -q -- "$expected" "$output_file"; then
    printf '%s\n' "FAIL: invalid build profile did not emit the expected error"
    sed -n '1,80p' "$output_file"
    exit 1
fi

printf '%s\n' "PASS: invalid build profile fails with the expected diagnostic"

