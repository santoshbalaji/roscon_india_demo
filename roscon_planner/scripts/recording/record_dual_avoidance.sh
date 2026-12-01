#!/usr/bin/env bash
# Two complex scenes; identical paths across FCL CPU / SDF GPU / spheres GPU.
set -euo pipefail
record_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec /usr/bin/python3 "$record_dir/record_complex_dual.py"
