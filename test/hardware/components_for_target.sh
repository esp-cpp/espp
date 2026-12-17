#!/usr/bin/env bash
# Print the components with hardware tests (components/<name>/hardware_test/)
# that build for a target: those whose idf_component.yml has no `targets:` list,
# or one that names the target. Sorted, one per line.
#
#   test/hardware/components_for_target.sh esp32s3
set -euo pipefail
target="${1:?usage: $0 <target>}"
root="$(cd "$(dirname "$0")/../.." && pwd)"
for dir in "$root"/components/*/hardware_test; do
  component="$(basename "$(dirname "$dir")")"
  manifest="$root/components/$component/idf_component.yml"
  if [ -f "$manifest" ] && grep -q '^targets:' "$manifest"; then
    # the "- <target>" lines under targets:, up to the next top-level key
    if ! sed -n '/^targets:/,/^[^ -]/p' "$manifest" | grep -Eq "^ *- *${target} *$"; then
      continue
    fi
  fi
  echo "$component"
done | sort
