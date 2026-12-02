#!/bin/sh
set -eu
tool=$1
app=$2
fixture=$3
scratch=$(mktemp -d "${TMPDIR:-/tmp}/cms-material-request.XXXXXX")
trap 'rm -rf "$scratch"' EXIT HUP INT TERM
"$tool" "$fixture" > "$scratch/material.cms"
grep -q '^CMS_PROJECT 1.24$' "$scratch/material.cms"
grep -q '^scalable_cloth.version=3$' "$scratch/material.cms"
grep -q '^material,1,' "$scratch/material.cms"
"$app" --headless --runtime-root "$scratch/runtime" --input-root "$scratch/input" --output-root "$scratch/output" --project-root "$scratch/projects" --open-project "$scratch/material.cms" > "$scratch/run.txt"
grep -q 'status=ok' "$scratch/run.txt"
printf '\nmaterial,1,-1,0.001,0.05,0.997,0.15\n' >> "$scratch/bad.request"
cat "$fixture" >> "$scratch/bad.request"
if "$tool" "$scratch/bad.request" > "$scratch/rejected.cms" 2> "$scratch/error"; then exit 1; fi
test ! -s "$scratch/rejected.cms"
printf 'PASS: material request compiles, roundtrips, opens headlessly, and rejects invalid input before output\n'
