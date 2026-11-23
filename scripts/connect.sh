#!/usr/bin/env bash
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
if (( EUID == 0 )); then
    [[ "${1:-}" == --user && -n "${2:-}" && "$2" != root ]] || {
        echo 'Specify --user with the configured non-root deployment user.' >&2
        exit 2
    }
    exec runuser -u "$2" -- python3 "$here/connect_identity.py" "$@"
fi
exec python3 "$here/connect_identity.py" "$@"
