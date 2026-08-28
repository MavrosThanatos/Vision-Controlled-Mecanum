#!/usr/bin/env bash
# ap_capture.sh -- record the AP's view of its clients while nothing else is
# associated.
#
# The Pi is headless, so you reach it over SSH, which runs across the very AP
# under test. Your laptop being associated is the condition that hides the bug,
# so start this detached, drop off the AP, let it run, and read the log
# afterwards. It outlives your SSH session.
#
# If you have Ethernet, use that instead and watch it live.
#
# Usage, from an SSH session over the AP:
#
#   sudo setsid nohup bash ap_capture.sh 180 20 </dev/null >/dev/null 2>&1 &
#   # ...then disconnect your laptop from picocar-net within the grace period
#   # ...wait for it to finish, reconnect, then:
#   cat /tmp/ap_capture.log
#
#   $1  seconds to capture   (default 180)
#   $2  grace period before capture starts, to let you disconnect (default 20)

set -u

DURATION="${1:-180}"
GRACE="${2:-20}"
IFACE="${IFACE:-wlan0}"
LOG=/tmp/ap_capture.log
INTERVAL=2

exec >"$LOG" 2>&1

echo "=== ap_capture on $IFACE ==="
echo "started:  $(date -Is)"
echo "grace:    ${GRACE}s (disconnect other clients now)"
echo "duration: ${DURATION}s, sampling every ${INTERVAL}s"
echo

echo "--- interface config ---"
iw dev "$IFACE" info
echo
echo "--- AP connection profile ---"
nmcli -f 802-11-wireless,802-11-wireless-security connection show picocar-ap 2>/dev/null
echo

# Mark where the capture proper begins, so pre-disconnect noise is separable.
sleep "$GRACE"
echo "=== capture starts $(date -Is) — other clients should be gone now ==="
echo

DMESG_START=$(dmesg | wc -l)
END=$(( $(date +%s) + DURATION ))

while [ "$(date +%s)" -lt "$END" ]; do
    ts=$(date +%H:%M:%S)

    # The key question: does the AP believe the Pico is associated at the moments
    # the Pico says the link has failed? If the AP still lists it while the
    # Pico reports LINK_FAIL, the two disagree and it is not simple RF.
    dump=$(iw dev "$IFACE" station dump 2>&1)
    if [ -z "$dump" ]; then
        echo "[$ts] NO STATIONS ASSOCIATED"
    else
        # One line per station: MAC, signal, inactivity, and the auth flags.
        echo "$dump" | awk -v ts="$ts" '
            /^Station/          { mac=$2 }
            /inactive time:/    { inact=$3 }
            /signal:/ && !/avg/ { sig=$2 }
            /tx failed:/        { txf=$3 }
            /authorized:/       { authz=$2 }
            /authenticated:/    { authn=$2 }
            /associated:/       { assoc=$2 }
            /WMM\/WME:/ {
                printf "[%s] %s sig=%s inact=%sms txfail=%s auth=%s/%s assoc=%s\n",
                       ts, mac, sig, inact, txf, authn, authz, assoc
            }'
    fi

    sleep "$INTERVAL"
done

echo
echo "=== capture ended $(date -Is) ==="
echo

echo "--- new kernel messages during the capture (brcmfmac lives here) ---"
dmesg | tail -n +"$DMESG_START"
echo

echo "--- NetworkManager: scans, associations, deauths ---"
journalctl -u NetworkManager --since "$((DURATION + GRACE + 30)) seconds ago" --no-pager \
    | grep -iE 'scan|assoc|deauth|disconnect|supplicant' | tail -60
echo

echo "--- wpa_supplicant, if it is running on this interface at all ---"
journalctl -u wpa_supplicant --since "$((DURATION + GRACE + 30)) seconds ago" --no-pager \
    | tail -40

echo
echo "done — log is $LOG"
