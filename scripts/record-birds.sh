#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    printf '%s\n' 'Usage: scripts/record-birds.sh [--countdown 10] [--instance bird-nest-demo] [--output DIR]' \
        'Builds dependencies, opens/reuses Gearbox and Rerun, then runs the nest and moving-bird sequence.' \
        'The countdown starts once the live camera is ready. Ctrl+C brakes the tractor.' \
        'Extra options: --rerun-port 9876, --connect URL, --timeout 300, --end-hold 5.'
    exit 0
fi
args=''
if (( $# )); then printf -v args '%q ' "$@"; fi
exec oslo make bird-recording --args="$args"
