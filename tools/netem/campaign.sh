#!/bin/bash
# campaign.sh: the campaign of the emulated-network experiment.
#
#   tools/netem/campaign.sh OUT.csv
#
# Crosses the lists below, runs every cell REPS times under fdt_netem.sh and
# appends one row per run to OUT.csv. A run already in OUT.csv is skipped,
# so an interrupted campaign continues where it stopped. Each list can be
# replaced from the environment, for instance
#
#   DELAYS="0 250" VESSELS="4 16" REPS=3 tools/netem/campaign.sh out.csv
#
# With DRY=1 it prints the number of runs and the time they take, and stops.
set -u
here=$(cd "$(dirname "$0")" && pwd)
out=${1:?usage: campaign.sh OUT.csv}

: "${OUTAGES:=0:0 250:2000 600:60000 1200:60000 5000:60000 30000:120000}"
                                      # D:P, the link is down D ms of every P ms;
                                      # the first outage starts at P/2
: "${VIDEO:=0 1 3}"                   # camera feeds of VIDEO_KBIT kbit/s each
: "${VIDEO_KBIT:=12500}"
: "${DELAYS:=0}"                     # ms each way; jitter is 10 % of it
: "${LOSSES:=0}"               # percent, independent per packet
: "${RATES:=26}"               # Mbit/s
: "${REGULATOR:=1 0}"                 # 1: regulated stage; 0: raw rates
: "${DROPS:=none order age}"          # receiver drop rule
: "${NEWEST:=0 1}"                    # newest reading per frame
: "${VESSELS:=1 8 25 64}"
: "${INFLIGHT:=20}"                   # max_inflight_messages of both brokers
: "${NODELAY:=0}"                     # set_tcp_nodelay of both brokers
: "${MAX_AGE:=250}"                   # ms, for the drop by age
: "${SECONDS_RUN:=120}"                # seconds the boats publish
: "${PER_BOAT:=1}"                    # 1: one broker and one bridge per boat
: "${REPS:=1}"
: "${DRY:=0}"
: "${SHARD:=0/1}"                     # I/N: this process takes run I of every N

count() { set -- $1; echo $#; }
runs=$(( $(count "$VIDEO") * $(count "$OUTAGES") * $(count "$DELAYS") * $(count "$LOSSES") * $(count "$RATES") * $(count "$REGULATOR") *
         $(count "$DROPS") * $(count "$NEWEST") * $(count "$VESSELS") * $(count "$INFLIGHT") *
         $(count "$NODELAY") * REPS ))
each=$(( SECONDS_RUN + 12 ))  # brokers up, the boats' 3 s of waiting, teardown
echo "$runs runs, about $each s each: $(( runs * each / 3600 )) h $(( runs * each % 3600 / 60 )) min" >&2
[ "$DRY" = 1 ] && exit 0

[ -x "$here/fdt_linkrun" ] || { echo "build it first: make linkrun" >&2; exit 3; }
KEYS="frames partial_frames incomplete doubles stale aged superseded accepted rejected silent_vessel_frames late_vessel_frames age_n age_p50_ms age_p95_ms age_p99_ms age_max_ms"
BKEYS="messages bytes refused late_ms acts rtt_n rtt_p50_ms rtt_p95_ms rtt_p99_ms rtt_max_ms"
if [ ! -s "$out" ]; then
    echo "video_streams,video_kbit,outage_ms,outage_every_ms,delay_ms,loss_pct,rate_mbit,regulator,drop,newest,vessels,inflight,nodelay,max_age_ms,seconds,rep,$(echo $KEYS | tr ' ' ','),$(echo $BKEYS | tr ' ' ','),status" > "$out"
fi

field() { # field KEY LINE -> value, empty when absent
    echo "$2" | tr ' ' '\n' | sed -n "s/^$1=//p" | head -1
}

shard_i=${SHARD%/*}; shard_n=${SHARD#*/}; idx=0
for vs in $VIDEO; do
for o in $OUTAGES; do om=${o%:*}; op=${o#*:}
for d in $DELAYS; do for l in $LOSSES; do for r in $RATES; do for g in $REGULATOR; do
for dr in $DROPS; do for nw in $NEWEST; do for v in $VESSELS; do for w in $INFLIGHT; do
for nd in $NODELAY; do for rep in $(seq 1 "$REPS"); do
    idx=$((idx + 1)); [ $((idx % shard_n)) -eq "$shard_i" ] || continue
    key="$vs,$VIDEO_KBIT,$om,$op,$d,$l,$r,$g,$dr,$nw,$v,$w,$nd,$MAX_AGE,$SECONDS_RUN,$rep,"
    grep -q "^$key" "$out" && continue

    conf="max_inflight_messages $w"
    [ "$nd" = 1 ] && conf="$conf
set_tcp_nodelay true"
    bflags=""; [ "$g" = 0 ] && bflags="--raw"
    if [ "$PER_BOAT" = 1 ]; then bflags="$bflags --broker-per-vessel"; export FDT_NETEM_BOATS=$v; else unset FDT_NETEM_BOATS; fi
    gflags="--drop $dr --max-age $MAX_AGE"; [ "$nw" = 1 ] && gflags="$gflags --newest"
    jitter=$(( d / 10 ))
    tmp=$(mktemp)
    FDT_NETEM_VIDEO_STREAMS=$vs FDT_NETEM_VIDEO_KBIT=$VIDEO_KBIT \
    FDT_NETEM_OUTAGE_MS=$om FDT_NETEM_OUTAGE_EVERY_MS=$op FDT_NETEM_OUTAGE_START_MS=$((op / 2)) \
    FDT_NETEM_BROKER_CONF="$conf" "$here/fdt_netem.sh" --delay "$d" --jitter "$jitter" \
        --loss "$l" --rate "$r" -- bash -c "
        \$FDT_GROUND_NS $here/fdt_linkrun ground --host \$FDT_GROUND_HOST --vessels $v \
            --seconds $(( SECONDS_RUN + 4 )) $gflags &
        sleep 0.5
        $here/fdt_linkrun boat --host \$FDT_BOAT_HOST --vessels $v --seconds $SECONDS_RUN $bflags
        wait" > "$tmp" 2>"$tmp.err"
    rc=$?
    gl=$(grep '^end=ground' "$tmp"); bl=$(grep '^end=boat' "$tmp")
    row="$key"
    for k in $KEYS;  do row="$row$(field "$k" "$gl"),"; done
    for k in $BKEYS; do row="$row$(field "$k" "$bl"),"; done
    status=ok
    [ $rc -ne 0 ] && status="exit$rc"
    [ -z "$gl" ] && status="${status}_no_ground"
    [ -z "$bl" ] && status="${status}_no_boat"
    echo "$row$status" >> "$out"
    rm -f "$tmp" "$tmp.err"
done; done; done; done; done; done; done; done; done; done; done; done
echo "campaign done: $out" >&2
