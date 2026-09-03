#!/usr/bin/env bash
set -euo pipefail

XINGYING_BIN="${XINGYING_BIN:-/usr/local/XINGYING/bin/XINGYING}"
NOKOV_LOCAL_ADDRESS="${NOKOV_LOCAL_ADDRESS:-10.1.1.198}"
NOKOV_INTERFACE="${NOKOV_INTERFACE:-enp8s0}"
XINGYING_USE_SUDO="${XINGYING_USE_SUDO:-1}"

if [[ ! -x "${XINGYING_BIN}" ]]; then
  echo "error: XINGYING executable not found or not executable: ${XINGYING_BIN}" >&2
  exit 2
fi
if pgrep -f "^${XINGYING_BIN}([[:space:]]|$)" >/dev/null 2>&1; then
  echo "error: XINGYING is already running; do not start a second SDK server" >&2
  exit 2
fi
if pgrep -f "[c]apture_nokov_hand24.py" >/dev/null 2>&1; then
  echo "error: a NOKOV SDK capture client is still running" >&2
  echo "stop it with Ctrl+C before restarting XINGYING" >&2
  exit 2
fi
if command -v ip >/dev/null 2>&1 && \
    ! ip -o -4 addr show dev "${NOKOV_INTERFACE}" 2>/dev/null | \
      grep -Fq " ${NOKOV_LOCAL_ADDRESS}/"; then
  echo "error: ${NOKOV_INTERFACE} does not have NOKOV address ${NOKOV_LOCAL_ADDRESS}" >&2
  echo "set NOKOV_INTERFACE/NOKOV_LOCAL_ADDRESS if this installation uses another NIC" >&2
  exit 2
fi
if command -v systemctl >/dev/null 2>&1 && \
    systemctl is-active --quiet ufw 2>/dev/null; then
  echo "warning: UFW is active and may block NOKOV camera UDP traffic" >&2
  echo "recommended rule for the dedicated camera NIC:" >&2
  echo "  sudo ufw allow in on ${NOKOV_INTERFACE} from 10.1.1.0/24" >&2
fi
if [[ -z "${XDG_RUNTIME_DIR:-}" ]]; then
  candidate="/run/user/$(id -u)"
  if [[ -d "${candidate}" && -w "${candidate}" ]]; then
    export XDG_RUNTIME_DIR="${candidate}"
  else
    echo "warning: XDG_RUNTIME_DIR is unavailable; Qt may fall back to /tmp" >&2
  fi
fi
if [[ "${XINGYING_USE_SUDO}" != "0" && "${XINGYING_USE_SUDO}" != "1" ]]; then
  echo "error: XINGYING_USE_SUDO must be 0 or 1" >&2
  exit 2
fi

echo "Starting XINGYING: ${XINGYING_BIN}"
echo "XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-<unset>}"
echo "Working directory: $(dirname -- "${XINGYING_BIN}")"
cd -- "$(dirname -- "${XINGYING_BIN}")"
if [[ "${XINGYING_USE_SUDO}" == "1" && "$(id -u)" -ne 0 ]]; then
  echo "Privilege mode: sudo (matches /usr/share/applications/XINGYING.desktop)"
  exec sudo "${XINGYING_BIN}" "$@"
fi
echo "Privilege mode: current user"
exec "${XINGYING_BIN}" "$@"
