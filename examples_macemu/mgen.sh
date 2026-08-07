#!/usr/bin/env bash

# Bidirectional MGEN workload and result collection for an attached macemu
# example. Stack lifecycle and paced UE attachment remain in run.sh.
set -euo pipefail

example_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd "$example_dir/.." && pwd)
compose=(docker compose -f "$example_dir/compose.yaml")
scenario=${1:?usage: mgen.sh <scenario>}
scenario_dir="$example_dir/scenarios/$scenario"
channel_config="$scenario_dir/channel.yaml"
traffic_container=macemu-example-traffic

meta()
{
  sed -n "s/^#@ *$1: *//p" "$channel_config" | head -n1
}

num_ues=$(meta ues)
duration_s=$(meta duration_s)
warmup_s=$(meta warmup_s)
warmup_s=${warmup_s:-15}
dl_mbps=$(meta dl_mbps)
ul_mbps=$(meta ul_mbps)
for value in "$num_ues" "$duration_s" "$warmup_s" "$dl_mbps" "$ul_mbps"; do
  if ! [[ "$value" =~ ^[0-9]+$ ]]; then
    echo "MGEN metadata must be non-negative integers in $channel_config" >&2
    exit 2
  fi
done
if [ "$num_ues" -lt 1 ] || [ "$duration_s" -lt 1 ] \
    || [ "$dl_mbps" -lt 1 ] || [ "$ul_mbps" -lt 1 ]; then
  echo "UE count, duration, and offered DL/UL rates must be positive" >&2
  exit 2
fi

packet_bytes=1000
dl_pps=$((dl_mbps * 1000000 / 8 / packet_bytes / num_ues))
ul_pps=$((ul_mbps * 1000000 / 8 / packet_bytes / num_ues))
[ "$dl_pps" -gt 0 ] || dl_pps=1
[ "$ul_pps" -gt 0 ] || ul_pps=1
offered_dl=$(awk -v pps="$dl_pps" -v size="$packet_bytes" -v n="$num_ues" \
  'BEGIN { printf "%.3f", pps * size * 8 * n / 1000000 }')
offered_ul=$(awk -v pps="$ul_pps" -v size="$packet_bytes" -v n="$num_ues" \
  'BEGIN { printf "%.3f", pps * size * 8 * n / 1000000 }')

result_root=${MACEMU_RESULTS_DIR:-$example_dir/results}
run_id=$(date -u +%Y%m%dT%H%M%SZ)
result_dir="$result_root/${scenario}-${run_id}"
mkdir -p "$result_dir"
cp "$scenario_dir/channel.yaml" "$result_dir/channel.yaml"
cp "$scenario_dir/gnb.yaml" "$result_dir/gnb.yaml"

printf 'ue,ip\n' > "$result_dir/ue_ips.csv"
for ((ue = 0; ue < num_ues; ue++)); do
  interface="oaitun_ue$((ue + 1))"
  ip=$("${compose[@]}" exec -T oai-gnb \
    ip -4 -o addr show dev "$interface" | awk '{split($4, a, "/"); print a[1]}')
  if [ -z "$ip" ]; then
    echo "No IPv4 address found on $interface" >&2
    exit 1
  fi
  table=$((100 + ue))
  "${compose[@]}" exec -T oai-gnb ip rule add from "$ip/32" table "$table"
  "${compose[@]}" exec -T oai-gnb ip route replace default dev "$interface" table "$table"
  printf '%d,%s\n' "$ue" "$ip" >> "$result_dir/ue_ips.csv"
done

# One traffic container is sufficient: all UE processes and this container
# share the gNB network namespace. Individual MGEN senders bind to their UE IP.
"${compose[@]}" run -d --no-deps \
  --name "$traffic_container" ue-traffic >/dev/null
docker cp "$result_dir/ue_ips.csv" "$traffic_container:/tmp/ue_ips.csv"

"${compose[@]}" exec -T oai-ext-dn bash -c '
  pkill mgen 2>/dev/null || true
  rm -rf /tmp/macemu-mgen
  mkdir -p /tmp/macemu-mgen
'
docker exec "$traffic_container" bash -c '
  pkill mgen 2>/dev/null || true
  rm -rf /tmp/macemu-mgen
  mkdir -p /tmp/macemu-mgen
'

# Start one receiver log per UE. Keeping the logs separate avoids changing the
# established size/time-window throughput parser or depending on flow parsing.
"${compose[@]}" exec -T oai-ext-dn bash -c "
  for i in \$(seq 0 $((num_ues - 1))); do
    echo \"LISTEN UDP \$((5000 + i))\" > /tmp/macemu-mgen/ue_\${i}_ul_recv.mgn
    mgen ipv4 input /tmp/macemu-mgen/ue_\${i}_ul_recv.mgn \\
      output /tmp/macemu-mgen/ue_\${i}_ul_recv.log >/dev/null 2>&1 &
  done
"
docker exec "$traffic_container" bash -c "
  for i in \$(seq 0 $((num_ues - 1))); do
    echo \"LISTEN UDP \$((6000 + i))\" > /tmp/macemu-mgen/ue_\${i}_dl_recv.mgn
    mgen ipv4 input /tmp/macemu-mgen/ue_\${i}_dl_recv.mgn \\
      output /tmp/macemu-mgen/ue_\${i}_dl_recv.log >/dev/null 2>&1 &
  done
"

# Create all downlink flows in one MGEN input file.
{
  while IFS=, read -r ue ip; do
    [ "$ue" = ue ] && continue
    printf '0.0 ON %d UDP DST %s/%d PERIODIC [%d %d]\n' \
      "$((1000 + ue))" "$ip" "$((6000 + ue))" "$dl_pps" "$packet_bytes"
  done < "$result_dir/ue_ips.csv"
} > "$result_dir/dl_send.mgn"
"${compose[@]}" cp "$result_dir/dl_send.mgn" \
  oai-ext-dn:/tmp/macemu-mgen/dl_send.mgn

start_epoch=$("${compose[@]}" exec -T oai-ext-dn date -u +%s | tr -d '\r')
"${compose[@]}" exec -d oai-ext-dn \
  mgen ipv4 input /tmp/macemu-mgen/dl_send.mgn output /dev/null

# Start one source-bound uplink sender per UE. The unique policy-routing table
# installed above sends each source address through its matching tunnel.
docker exec "$traffic_container" bash -c "
  tail -n +2 /tmp/ue_ips.csv | while IFS=, read -r i ip; do
    echo \"0.0 ON \$((i + 1)) UDP DST 10.72.0.135/\$((5000 + i)) PERIODIC [$ul_pps $packet_bytes]\" \\
      > /tmp/macemu-mgen/ue_\${i}_ul_send.mgn
    MGEN_BIND_IP=\"\$ip\" LD_PRELOAD=/opt/libmgen_bind.so \\
      mgen ipv4 input /tmp/macemu-mgen/ue_\${i}_ul_send.mgn output /dev/null \\
      >/dev/null 2>&1 &
  done
"

echo "[mgen] offered aggregate: DL ${offered_dl} Mbps, UL ${offered_ul} Mbps"
echo "[mgen] per UE: DL ${dl_pps} packet/s, UL ${ul_pps} packet/s (${packet_bytes}-byte packets)"
echo "[mgen] ${warmup_s}s warmup + ${duration_s}s measurement"
sleep $((warmup_s + duration_s + 2))

"${compose[@]}" exec -T oai-ext-dn pkill mgen || true
docker exec "$traffic_container" pkill mgen || true
sleep 1

gnb_container=$("${compose[@]}" ps -q oai-gnb)
gnb_running=false
if [ -n "$gnb_container" ]; then
  gnb_running=$(docker inspect --format '{{.State.Running}}' "$gnb_container")
fi

window_start=$((start_epoch + warmup_s))
window_end=$((window_start + duration_s))

# This is the established MGEN parser: sum size> bytes only for RECV records
# whose HH:MM:SS timestamp falls in the explicit measurement window.
parse_logs='function mbps(file,   line,t,tod,day,abs,pos,bytes) {
  bytes = 0
  while ((getline line < file) > 0) {
    if (line !~ /RECV/) continue
    split(line, fields, " ")
    split(fields[1], t, ":")
    tod = t[1] * 3600 + t[2] * 60 + t[3]
    day = int(w0 / 86400) * 86400
    abs = day + tod
    if (abs < w0 - 43200) abs += 86400
    if (abs >= w0 && abs < w1 && match(line, /size>[0-9]+/))
      bytes += substr(line, RSTART + 5, RLENGTH - 5)
  }
  close(file)
  return bytes * 8 / duration / 1000000
}
BEGIN {
  for (i = 0; i < n; i++)
    printf "%d,%.6f\n", i, mbps(sprintf("/tmp/macemu-mgen/ue_%d_%s_recv.log", i, direction))
}'

"${compose[@]}" exec -T oai-ext-dn awk \
  -v w0="$window_start" -v w1="$window_end" -v duration="$duration_s" \
  -v n="$num_ues" -v direction=ul "$parse_logs" \
  | tr -d '\r' > "$result_dir/ul.csv"
docker exec "$traffic_container" awk \
  -v w0="$window_start" -v w1="$window_end" -v duration="$duration_s" \
  -v n="$num_ues" -v direction=dl "$parse_logs" \
  | tr -d '\r' > "$result_dir/dl.csv"

printf 'ue,ip,offered_dl_mbps,offered_ul_mbps,measured_dl_mbps,measured_ul_mbps\n' \
  > "$result_dir/per_ue.csv"
offered_dl_per_ue=$(awk -v pps="$dl_pps" -v size="$packet_bytes" \
  'BEGIN { printf "%.6f", pps * size * 8 / 1000000 }')
offered_ul_per_ue=$(awk -v pps="$ul_pps" -v size="$packet_bytes" \
  'BEGIN { printf "%.6f", pps * size * 8 / 1000000 }')
paste -d, \
  <(tail -n +2 "$result_dir/ue_ips.csv") \
  <(cut -d, -f2 "$result_dir/dl.csv") \
  <(cut -d, -f2 "$result_dir/ul.csv") \
  | while IFS=, read -r ue ip dl ul; do
      printf '%s,%s,%s,%s,%s,%s\n' \
        "$ue" "$ip" "$offered_dl_per_ue" "$offered_ul_per_ue" "$dl" "$ul"
    done >> "$result_dir/per_ue.csv"

measured_dl=$(awk -F, 'NR > 1 { total += $5 } END { printf "%.3f", total }' "$result_dir/per_ue.csv")
measured_ul=$(awk -F, 'NR > 1 { total += $6 } END { printf "%.3f", total }' "$result_dir/per_ue.csv")
printf 'scenario,ues,warmup_s,duration_s,offered_dl_mbps,offered_ul_mbps,measured_dl_mbps,measured_ul_mbps\n' \
  > "$result_dir/summary.csv"
printf '%s,%s,%s,%s,%s,%s,%s,%s\n' \
  "$scenario" "$num_ues" "$warmup_s" "$duration_s" \
  "$offered_dl" "$offered_ul" "$measured_dl" "$measured_ul" \
  >> "$result_dir/summary.csv"

"${compose[@]}" logs --no-color oai-gnb > "$result_dir/gnb.log" 2>&1
"${compose[@]}" logs --no-color oai-upf > "$result_dir/upf.log" 2>&1
upf_healthy=true
if grep -Eq 'Could not send ITTI message|PFCP .* FAILED' "$result_dir/upf.log"; then
  upf_healthy=false
fi
if git -C "$repo_root" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  git -C "$repo_root" rev-parse HEAD > "$result_dir/git_commit.txt"
  git -C "$repo_root" status --short > "$result_dir/git_status.txt"
else
  printf 'unavailable (source tree has no Git metadata)\n' \
    > "$result_dir/git_commit.txt"
  printf 'unavailable (source tree has no Git metadata)\n' \
    > "$result_dir/git_status.txt"
fi

rm "$result_dir/dl.csv" "$result_dir/ul.csv" "$result_dir/dl_send.mgn"
echo "[mgen] measured aggregate: DL ${measured_dl} Mbps, UL ${measured_ul} Mbps"
echo "[mgen] results: $result_dir"
invalid_reason=
if [ "$gnb_running" != true ]; then
  invalid_reason='gNB exited during the measurement (see gnb.log)'
elif [ "$upf_healthy" != true ]; then
  invalid_reason='UPF reported a session/PFCP failure (see upf.log)'
elif { awk -v value="$measured_dl" 'BEGIN { exit !(value <= 0.01) }' \
      || awk -v value="$measured_ul" 'BEGIN { exit !(value <= 0.01) }'; }; then
  invalid_reason='a throughput direction delivered no traffic'
fi
if [ -n "$invalid_reason" ]; then
  printf 'invalid: %s\n' "$invalid_reason" > "$result_dir/status.txt"
  echo "[mgen] results are invalid: $invalid_reason" >&2
  exit 1
fi
printf 'valid\n' > "$result_dir/status.txt"
