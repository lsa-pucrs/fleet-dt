#!/bin/bash
# fdt_netem.sh: the two brokers of the paper on an emulated link, without root.
#
#   tools/netem/fdt_netem.sh [--delay MS] [--jitter MS] [--loss PCT]
#                            [--rate MBIT] -- COMMAND [ARG...]
#
# Builds two network namespaces inside a user namespace, joins them with a
# veth pair and puts a netem queue on each end, so every packet between the
# boat side and the ground side meets the delay, the loss and the rate limit
# once per direction. The ground broker runs on the ground side, the boat
# broker on the boat side with the bridge rules of config/mosquitto/boat.conf.
# COMMAND runs on the boat side with
#
#   FDT_BOAT_HOST   FDT_BOAT_PORT     the boat broker
#   FDT_GROUND_HOST FDT_GROUND_PORT   the ground broker, across the link
#   FDT_GROUND_NS                     prefix that runs a command on the
#                                     ground side: $FDT_GROUND_NS cmd args
#
# and its exit status is the script's. FDT_NETEM_BROKER_CONF, when set, holds
# extra configuration lines for both brokers (for instance
# "max_inflight_messages 0"). Everything is torn down on exit.
# Needs: unshare, nsenter, ip, tc with sch_netem, mosquitto. Unprivileged
# user namespaces must be enabled.
set -u

DELAY=0 JITTER=0 LOSS=0 RATE=0
while [ $# -gt 0 ]; do
    case "$1" in
        --delay)  DELAY=$2;  shift 2 ;;
        --jitter) JITTER=$2; shift 2 ;;
        --loss)   LOSS=$2;   shift 2 ;;
        --rate)   RATE=$2;   shift 2 ;;
        --)       shift; break ;;
        *) echo "usage: $0 [--delay MS] [--jitter MS] [--loss PCT] [--rate MBIT] -- COMMAND..." >&2
           exit 2 ;;
    esac
done
[ $# -gt 0 ] || { echo "$0: no command after --" >&2; exit 2; }

if [ "${FDT_NETEM_INSIDE:-}" != 1 ]; then
    for t in unshare nsenter ip tc mosquitto; do
        command -v "$t" >/dev/null 2>&1 || PATH=$PATH:/usr/sbin:/sbin
        command -v "$t" >/dev/null 2>&1 || { echo "$0: $t not found" >&2; exit 3; }
    done
    export PATH
    exec env FDT_NETEM_INSIDE=1 FDT_NETEM_ARGS="$DELAY $JITTER $LOSS $RATE" \
        FDT_NETEM_ROOT="$(cd "$(dirname "$0")/../.." && pwd)" \
        unshare -Urn --kill-child "$0" -- "$@"
fi

# ---- inside the user namespace: this network namespace is the boat side ----
read -r DELAY JITTER LOSS RATE <<<"$FDT_NETEM_ARGS"
BOAT_IP=10.77.0.1 GROUND_IP=10.77.0.2 PORT=1883
WORK=$(mktemp -d "${TMPDIR:-/tmp}/fdt-netem.XXXXXX")
PIDS=""
cleanup() {
    for p in $PIDS; do kill "$p" 2>/dev/null; done
    wait 2>/dev/null
    rm -rf "$WORK"
}
trap cleanup EXIT

unshare -n sleep 1000000 &
GPID=$!; PIDS="$PIDS $GPID"
for _ in 1 2 3 4 5 6 7 8 9 10; do
    [ "$(readlink /proc/$GPID/ns/net)" != "$(readlink /proc/$$/ns/net)" ] && break
    sleep 0.05
done
GNS="nsenter -t $GPID -n --preserve-credentials"

ip link set lo up
ip link add fdt-boat type veth peer name fdt-ground || exit 4
ip link set fdt-ground netns "$GPID" || exit 4
ip addr add $BOAT_IP/24 dev fdt-boat && ip link set fdt-boat up
$GNS ip link set lo up
$GNS ip addr add $GROUND_IP/24 dev fdt-ground && $GNS ip link set fdt-ground up

# Packets each end of the link may hold; 1000 is the default of netem.
QUEUE=${FDT_NETEM_QUEUE:-1000}
NETEM=""
[ "$DELAY" != 0 ] && NETEM="$NETEM delay ${DELAY}ms"
[ "$DELAY" != 0 ] && [ "$JITTER" != 0 ] && NETEM="$NETEM ${JITTER}ms"
NETEM_BASE=$NETEM
[ "$LOSS" != 0 ] && NETEM="$NETEM loss random ${LOSS}%"
[ "$RATE" != 0 ] && NETEM="$NETEM rate ${RATE}mbit"
[ "$RATE" != 0 ] && NETEM_BASE="$NETEM_BASE rate ${RATE}mbit"
# Link outages: with FDT_NETEM_OUTAGE_MS=D and FDT_NETEM_OUTAGE_EVERY_MS=P
# the link delivers nothing, in both directions, for D ms out of every P ms.
# The first outage starts FDT_NETEM_OUTAGE_START_MS (default P) after the
# command starts, so the bridges come up on a working link.
OUT_MS=${FDT_NETEM_OUTAGE_MS:-0}
OUT_EVERY=${FDT_NETEM_OUTAGE_EVERY_MS:-0}
OUT_START=${FDT_NETEM_OUTAGE_START_MS:-$OUT_EVERY}
if [ "$OUT_MS" != 0 ] && { [ "$OUT_EVERY" = 0 ] || [ "$OUT_MS" -ge "$OUT_EVERY" ]; }; then
    echo "$0: FDT_NETEM_OUTAGE_EVERY_MS must be larger than FDT_NETEM_OUTAGE_MS" >&2
    exit 2
fi
if [ -n "$NETEM" ] || [ "$OUT_MS" != 0 ]; then
    # shellcheck disable=SC2086
    tc qdisc add dev fdt-boat root netem limit $QUEUE $NETEM || exit 5
    # shellcheck disable=SC2086
    $GNS tc qdisc add dev fdt-ground root netem limit $QUEUE $NETEM || exit 5
fi
link_set() {  # $1: extra netem words, empty for the working link
    # shellcheck disable=SC2086
    tc qdisc change dev fdt-boat root netem limit $QUEUE $NETEM_BASE $1
    # shellcheck disable=SC2086
    $GNS tc qdisc change dev fdt-ground root netem limit $QUEUE $NETEM_BASE $1
}
ms_sleep() { sleep "$(printf '%d.%03d' $(($1 / 1000)) $(($1 % 1000)))"; }

cat > "$WORK/ground.conf" <<CONF
listener $PORT $GROUND_IP
allow_anonymous true
user root
${FDT_NETEM_BROKER_CONF:-}
CONF
# One boat broker by default, with the topics of config/mosquitto/boat.conf.
# With FDT_NETEM_BOATS=N there are N boat brokers, as in the paper, where
# every boat runs its own: broker k listens on port PORT+k and bridges only
# the topics of vessel k. All the bridges cross the same emulated link.
BOATS=${FDT_NETEM_BOATS:-1}
k=0
while [ "$k" -lt "$BOATS" ]; do
    if [ "$BOATS" = 1 ]; then conf="$WORK/boat.conf"; else conf="$WORK/boat$k.conf"; fi
    {
        echo "listener $((PORT + k)) 127.0.0.1"
        echo "allow_anonymous true"
        echo "user root"
        [ -n "${FDT_NETEM_BROKER_CONF:-}" ] && echo "$FDT_NETEM_BROKER_CONF"
        echo "connection ground$k"
        echo "address $GROUND_IP:$PORT"
        if [ "$BOATS" = 1 ]; then
            grep -E '^topic ' "$FDT_NETEM_ROOT/config/mosquitto/boat.conf"
        else
            echo "remote_clientid fdt-boat-$k"
            echo "topic fleet/$k/lsdt/# out 1 \"\" \"\""
            echo "topic fleet/$k/goal in 1 \"\" \"\""
            echo "topic fleet/$k/act in 1 \"\" \"\""
        fi
        echo "bridge_protocol_version mqttv50"
        echo "restart_timeout 1"
    } > "$conf"
    k=$((k + 1))
done

$GNS mosquitto -c "$WORK/ground.conf" >"$WORK/ground.log" 2>&1 &
PIDS="$PIDS $!"
if [ "$BOATS" = 1 ]; then
    mosquitto -c "$WORK/boat.conf" >"$WORK/boat.log" 2>&1 &
    PIDS="$PIDS $!"
else
    k=0
    while [ "$k" -lt "$BOATS" ]; do
        mosquitto -c "$WORK/boat$k.conf" >"$WORK/boat$k.log" 2>&1 &
        PIDS="$PIDS $!"
        k=$((k + 1))
    done
fi

# Wait for both listeners and for the bridge to come up across the link.
up=0
for _ in $(seq 1 200); do
    if [ "$(cat "$WORK"/boat*.log 2>/dev/null | grep -c "Connecting bridge")" -ge "$BOATS" ] &&
       [ "$(grep -Ec "New (bridge|client) connected" "$WORK/ground.log" 2>/dev/null)" -ge "$BOATS" ]; then
        up=1; break
    fi
    sleep 0.1
done
if [ $up != 1 ]; then
    echo "$0: the bridge did not come up" >&2
    cat "$WORK"/boat*.log | sed 's/^/  boat: /' >&2
    sed 's/^/  ground: /' "$WORK/ground.log" >&2
    exit 6
fi

if [ "$OUT_MS" != 0 ]; then
    (
        ms_sleep "$OUT_START"
        while :; do
            link_set "loss 100%"
            ms_sleep "$OUT_MS"
            if [ "$LOSS" != 0 ]; then link_set "loss random ${LOSS}%"; else link_set ""; fi
            ms_sleep $((OUT_EVERY - OUT_MS))
        done
    ) &
    PIDS="$PIDS $!"
fi

# Camera feeds: FDT_NETEM_VIDEO_STREAMS=N streams of FDT_NETEM_VIDEO_KBIT
# kbit/s each, from the boat side to the ground side, over the same link.
# The count the sink received lands in FDT_NETEM_VIDEO_OUT when set.
VID_N=${FDT_NETEM_VIDEO_STREAMS:-0}
VID_K=${FDT_NETEM_VIDEO_KBIT:-12500}
if [ "$VID_N" != 0 ]; then
    VL="$(dirname "$0")/fdt_videoload"
    [ -x "$VL" ] || { echo "$0: build fdt_videoload first: make linkrun" >&2; exit 3; }
    $GNS "$VL" sink 30000 > "${FDT_NETEM_VIDEO_OUT:-/dev/null}" &
    PIDS="$PIDS $!"
    "$VL" send "$GROUND_IP" 30000 "$VID_K" "$VID_N" &
    PIDS="$PIDS $!"
fi

export FDT_BOAT_HOST=127.0.0.1 FDT_BOAT_PORT=$PORT
export FDT_GROUND_HOST=$GROUND_IP FDT_GROUND_PORT=$PORT
export FDT_GROUND_NS="$GNS"
"$@"
exit $?
