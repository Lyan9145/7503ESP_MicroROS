#!/usr/bin/env bash
# Build and run the EKF / heading-hold unit tests on the host (no ESP-IDF needed).
set -eo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
src="$project_dir/components/estimator"
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
cc -std=c11 -O2 -Wall -Wextra -Werror -D_DEFAULT_SOURCE -I"$src" \
    "$src/ekf.c" "$src/heading_ctrl.c" "$src/test/test_host.c" -lm -o "$out/test_host"
"$out/test_host"
