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

NETEM=""
[ "$DELAY" != 0 ] && NETEM="$NETEM delay ${DELAY}ms"
[ "$DELAY" != 0 ] && [ "$JITTER" != 0 ] && NETEM="$NETEM ${JITTER}ms"
[ "$LOSS" != 0 ] && NETEM="$NETEM loss random ${LOSS}%"
[ "$RATE" != 0 ] && NETEM="$NETEM rate ${RATE}mbit"
if [ -n "$NETEM" ]; then
    # shellcheck disable=SC2086
    tc qdisc add dev fdt-boat root netem limit 100000 $NETEM || exit 5
    # shellcheck disable=SC2086
    $GNS tc qdisc add dev fdt-ground root netem limit 100000 $NETEM || exit 5
fi

cat > "$WORK/ground.conf" <<CONF
listener $PORT $GROUND_IP
allow_anonymous true
user root
${FDT_NETEM_BROKER_CONF:-}
CONF
{
    echo "listener $PORT 127.0.0.1"
    echo "allow_anonymous true"
    echo "user root"
    [ -n "${FDT_NETEM_BROKER_CONF:-}" ] && echo "$FDT_NETEM_BROKER_CONF"
    echo "connection ground"
    echo "address $GROUND_IP:$PORT"
    grep -E '^topic ' "$FDT_NETEM_ROOT/config/mosquitto/boat.conf"
    echo "bridge_protocol_version mqttv50"
    echo "restart_timeout 1"
} > "$WORK/boat.conf"

$GNS mosquitto -c "$WORK/ground.conf" >"$WORK/ground.log" 2>&1 &
PIDS="$PIDS $!"
mosquitto -c "$WORK/boat.conf" >"$WORK/boat.log" 2>&1 &
PIDS="$PIDS $!"

# Wait for both listeners and for the bridge to come up across the link.
up=0
for _ in $(seq 1 200); do
    if grep -q "Connecting bridge" "$WORK/boat.log" 2>/dev/null &&
       grep -Eq "New (bridge|client) connected" "$WORK/ground.log" 2>/dev/null; then
        up=1; break
    fi
    sleep 0.1
done
if [ $up != 1 ]; then
    echo "$0: the bridge did not come up" >&2
    sed 's/^/  boat: /' "$WORK/boat.log" >&2
    sed 's/^/  ground: /' "$WORK/ground.log" >&2
    exit 6
fi

export FDT_BOAT_HOST=127.0.0.1 FDT_BOAT_PORT=$PORT
export FDT_GROUND_HOST=$GROUND_IP FDT_GROUND_PORT=$PORT
export FDT_GROUND_NS="$GNS"
"$@"
exit $?
