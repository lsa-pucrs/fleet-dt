#!/bin/bash
# Checks the emulated link itself: the delay it adds, and that a regulated
# message crosses the bridge while a raw one stays on the boat.
set -u
here=$(cd "$(dirname "$0")" && pwd)

"$here/fdt_netem.sh" --delay 100 -- bash -c '
    rtt=$(ping -c 4 -q $FDT_GROUND_HOST | sed -n "s|.*= [0-9.]*/\([0-9.]*\)/.*|\1|p")
    echo "round trip with 100 ms each way: $rtt ms"
    awk -v r="$rtt" "BEGIN{exit !(r > 195 && r < 230)}" || { echo "FAIL: round trip"; exit 1; }

    out=$(mktemp)
    $FDT_GROUND_NS mosquitto_sub -h $FDT_GROUND_HOST -p $FDT_GROUND_PORT -t "fleet/#" -v -W 3 > $out 2>/dev/null &
    sleep 1
    mosquitto_pub -h $FDT_BOAT_HOST -p $FDT_BOAT_PORT -t fleet/7/raw/imu  -m raw
    mosquitto_pub -h $FDT_BOAT_HOST -p $FDT_BOAT_PORT -t fleet/7/lsdt/imu -m regulated
    wait
    cat $out
    grep -q "fleet/7/lsdt/imu regulated" $out || { echo "FAIL: regulated message did not cross"; exit 1; }
    grep -q raw $out && { echo "FAIL: a raw message crossed"; exit 1; }
    rm -f $out
    echo "netem selftest: ok"
'
