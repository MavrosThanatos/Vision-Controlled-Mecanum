#!/usr/bin/env bash
#
# setup_ap.sh — create (or update) the Pi's access point from .env.
#
# The SSID and PSK come from the same .env that generates the Pico's compiled-in
# credentials, so the two ends of the link cannot drift.
#
#     ./setup_ap.sh            # create or update the profile, do not activate
#     ./setup_ap.sh --up       # ...and bring it up now
#     ./setup_ap.sh --persist  # ...and make it the boot default
#
# Re-running is safe: an existing profile is modified in place rather than
# duplicated, so this doubles as "I changed the password in .env".
#
# .env is not deployed by deploy.ps1 -- copy it to the Pi yourself, or export
# WIFI_SSID_0 and WIFI_PSK_0 before running this.

set -euo pipefail

CON_NAME="picocar-ap"
IFACE="wlan0"
ADDR="192.168.42.1/24"
CHANNEL=6

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# .env beside this script, or one level up if the whole repo was copied.
for candidate in "$here/.env" "$here/../.env"; do
  if [ -f "$candidate" ]; then
    set -a
    # shellcheck disable=SC1090
    . "$candidate"
    set +a
    echo "read credentials from $candidate"
    break
  fi
done

SSID="${WIFI_SSID_0:-}"
PSK="${WIFI_PSK_0:-}"

if [ -z "$SSID" ] || [ -z "$PSK" ]; then
  echo "ERROR: WIFI_SSID_0 and WIFI_PSK_0 must be set." >&2
  echo "Copy .env.example to .env (repo root), fill it in, and put it next to" >&2
  echo "this script or one directory up." >&2
  exit 2
fi

# Below 8 characters the profile activates and then silently fails to start
# hostapd: the AP exists in nmcli and is invisible to every client.
if [ "${#PSK}" -lt 8 ]; then
  echo "ERROR: WIFI_PSK_0 is ${#PSK} characters; WPA needs at least 8." >&2
  exit 2
fi

echo "==> access point '$SSID' on $IFACE at ${ADDR%%/*}"

if nmcli -t -f NAME connection show | grep -qx "$CON_NAME"; then
  echo "==> updating existing profile $CON_NAME"
  sudo nmcli connection modify "$CON_NAME" \
    802-11-wireless.ssid "$SSID" \
    wifi-sec.key-mgmt wpa-psk \
    wifi-sec.proto rsn \
    wifi-sec.pmf disable \
    wifi-sec.psk "$PSK" \
    ipv4.method shared \
    ipv4.addresses "$ADDR"
else
  echo "==> creating profile $CON_NAME"
  # autoconnect stays off until --persist: a hotspot that comes up at boot
  # before it has been tested locks you out of a headless Pi.
  sudo nmcli connection add type wifi ifname "$IFACE" con-name "$CON_NAME" \
    ssid "$SSID" \
    autoconnect no \
    802-11-wireless.mode ap \
    802-11-wireless.band bg \
    802-11-wireless.channel "$CHANNEL" \
    ipv4.method shared \
    ipv4.addresses "$ADDR" \
    wifi-sec.key-mgmt wpa-psk \
    wifi-sec.proto rsn \
    wifi-sec.pmf disable \
    wifi-sec.psk "$PSK"
fi

for arg in "$@"; do
  case "$arg" in
    --up)
      echo "==> activating. YOUR SSH SESSION WILL DIE HERE -- that is expected."
      echo "    Join '$SSID' from your laptop and reconnect to ${ADDR%%/*}."
      sudo nmcli connection up "$CON_NAME"
      ;;
    --persist)
      echo "==> making it the boot default"
      sudo nmcli connection modify "$CON_NAME" \
        autoconnect yes connection.autoconnect-priority 100
      ;;
    *)
      echo "unknown option: $arg" >&2
      exit 2
      ;;
  esac
done

echo
echo "Verify (all three must agree):"
echo "  nmcli -t -f NAME,DEVICE,STATE connection show --active   # $CON_NAME on $IFACE"
echo "  ip addr show $IFACE | grep 'inet '                        # ${ADDR}"
echo "  iw dev $IFACE info | grep type                            # type AP"
