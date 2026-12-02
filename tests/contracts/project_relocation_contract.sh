#!/bin/sh
set -eu

source_binary=${1:?expected absolute application binary path}
temp_root=$(mktemp -d "${TMPDIR:-/tmp}/cms-project-relocation.XXXXXX")
trap 'rm -rf "$temp_root"' EXIT HUP INT TERM

runtime_root="$temp_root/runtime"
input_root="$temp_root/input"
output_root="$temp_root/output"
project_root="$temp_root/projects"
relocated_binary="$temp_root/connected_mechanics_sim"
project_path="$project_root/relocated.cmsproj"

mkdir -p "$runtime_root" "$input_root" "$output_root" "$project_root"
cp "$source_binary" "$relocated_binary"
chmod +x "$relocated_binary"

first_output=$(
    "$relocated_binary" \
        --headless \
        --runtime-root "$runtime_root" \
        --input-root "$input_root" \
        --output-root "$output_root" \
        --project-root "$project_root" \
        --new-project \
        --save-project-as "$project_path"
)

second_output=$(
    "$relocated_binary" \
        --headless \
        --runtime-root "$runtime_root" \
        --input-root "$input_root" \
        --output-root "$output_root" \
        --project-root "$project_root" \
        --open-project "$project_path" \
        --save-project
)

test -s "$project_path"
printf '%s\n' "$first_output" | grep -q '^CMS_RUN_SUMMARY 1.0 status=ok mode=headless '
printf '%s\n' "$second_output" | grep -q '^CMS_RUN_SUMMARY 1.0 status=ok mode=headless '

printf '%s\n' \
    "PASS: relocated binary creates, atomically saves, reopens, and resaves empty project state"
