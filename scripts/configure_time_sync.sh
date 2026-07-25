#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "Usage: $0 <NTP_SERVER_IP_OR_HOSTNAME>" >&2
  echo "Example: $0 192.168.10.1" >&2
  exit 2
fi

time_server="$1"
if [[ ! "$time_server" =~ ^[A-Za-z0-9._:-]+$ ]]; then
  echo "Invalid NTP server: $time_server" >&2
  exit 2
fi

if [[ "${EUID}" -ne 0 ]]; then
  exec sudo "$0" "$@"
fi

export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y chrony

chrony_config="/etc/chrony/chrony.conf"
if [[ ! -f "$chrony_config" && -f /etc/chrony.conf ]]; then
  chrony_config="/etc/chrony.conf"
fi
if [[ ! -f "$chrony_config" ]]; then
  echo "Cannot find chrony.conf after installing chrony" >&2
  exit 1
fi

backup="${chrony_config}.v2x-backup"
if [[ ! -e "$backup" ]]; then
  cp -a "$chrony_config" "$backup"
fi

temporary="$(mktemp)"
trap 'rm -f "$temporary"' EXIT
awk '
  $0 == "# BEGIN V2X OBU TIME SOURCE" { skip = 1; next }
  $0 == "# END V2X OBU TIME SOURCE" { skip = 0; next }
  !skip { print }
' "$chrony_config" > "$temporary"

{
  echo
  echo "# BEGIN V2X OBU TIME SOURCE"
  echo "server ${time_server} iburst prefer"
  echo "# END V2X OBU TIME SOURCE"
} >> "$temporary"

install -m 0644 "$temporary" "$chrony_config"
systemctl enable --now chrony
systemctl restart chrony

chronyc online
chronyc burst 4/4 || true
sleep 2

echo "The next command may step the system clock."
chronyc makestep || true
chronyc waitsync 12 0.01 0 5

chronyc tracking
chronyc sources -v
