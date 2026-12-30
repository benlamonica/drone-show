#!/usr/bin/env bash
# Pass the base receiver's RTCM through to rovers as a local NTRIP caster.
# Settings come from /etc/drone-show/caster.env, through the systemd unit.
set -euo pipefail

: "${CASTER_USER:?set it in /etc/drone-show/caster.env}"
: "${CASTER_PASSWORD:?set it in /etc/drone-show/caster.env}"
PORT="${CASTER_PORT:-2101}"
MOUNT="${CASTER_MOUNT:-BASE1}"

# str2str takes the login inside a URL and has no way to escape it.
for v in "$CASTER_USER" "$CASTER_PASSWORD" "$MOUNT"; do
    if [[ ! $v =~ ^[A-Za-z0-9._-]+$ ]]; then
        echo "ERROR: the caster login and mount point may only use letters, digits, '.', '_' and '-'" >&2
        exit 1
    fi
done

# No '#rtcm3' on either stream: that makes str2str relay the bytes unchanged.
# With a format it re-encodes, and then -msg must come BEFORE -out or it is
# ignored and only RTCM 1004 and 1019 go out.
echo "Caster on port $PORT, mount point $MOUNT"
exec str2str \
    -in "serial://${GNSS_DEVICE:-gnssbase}:38400:8:n:1" \
    -out "ntripc://${CASTER_USER}:${CASTER_PASSWORD}@:${PORT}/${MOUNT}" \
    -d "${STATUS_INTERVAL_MS:-60000}" -t 0
