#!/usr/bin/env bash

# Observe a coverage-loss scenario and validate fresh UE attachment after
# each deliberate MACEMU RRC-IDLE process exit.
set -euo pipefail

example_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd "$example_dir/.." && pwd)
compose=(docker compose -f "$example_dir/compose.yaml")
scenario=${1:?usage: recovery.sh <scenario>}
scenario_dir="$example_dir/scenarios/$scenario"
channel_config="$scenario_dir/channel.yaml"

meta()
{
  sed -n "s/^#@ *$1: *//p" "$channel_config" | head -n1
}

num_ues=$(meta ues)
duration_s=$(meta duration_s)
scenario_mode=$(meta mode)
period_s=$(sed -n 's/^pathloss_period_s: *//p' "$channel_config" | head -n1)
if [ "$scenario_mode" != recovery ] || ! [[ "$num_ues" =~ ^[0-9]+$ ]] \
    || ! [[ "$duration_s" =~ ^[0-9]+$ ]] || ! [[ "$period_s" =~ ^[0-9]+$ ]] \
    || [ "$num_ues" -lt 1 ] || [ "$duration_s" -lt 1 ] || [ "$period_s" -lt 1 ]; then
  echo "Recovery scenarios require mode=recovery and positive integer ues, duration_s, and pathloss_period_s values" >&2
  exit 2
fi
expected_reattachments=$((duration_s / period_s * num_ues / 2))
[ "$expected_reattachments" -gt 0 ] || expected_reattachments=1

result_root=${MACEMU_RESULTS_DIR:-$example_dir/results}
run_id=$(date -u +%Y%m%dT%H%M%SZ)
result_dir="$result_root/${scenario}-${run_id}"
mkdir -p "$result_dir"
cp "$scenario_dir/channel.yaml" "$result_dir/channel.yaml"
cp "$scenario_dir/gnb.yaml" "$result_dir/gnb.yaml"

declare -a baseline_attaches=()
declare -a baseline_idle_exits=()
declare -a restart_attempts=()
declare -a ue_containers=()
for ((ue = 0; ue < num_ues; ue++)); do
  container="macemu-example-ue-$ue"
  ue_containers+=("$container")
  count=$(docker logs "$container" 2>&1 \
    | grep -c 'TUN Interface .* successfully configured' || true)
  baseline_attaches+=("$count")
  count=$(docker logs "$container" 2>&1 \
    | grep -c 'NAS entered IDLE.*exiting for a fresh attach' || true)
  baseline_idle_exits+=("$count")
  restart_attempts+=(0)
done

read_attached()
{
  local last_ue=$num_ues
  "${compose[@]}" exec -T oai-gnb bash -c '
    for ue in $(seq 1 "$1"); do
      if ip link show "oaitun_ue$ue" >/dev/null 2>&1; then
        printf 1
      else
        printf 0
      fi
    done
  ' _ "$last_ue" | tr -d '\r\n'
}

next_restart_ue=0
sample_recovery_state()
{
  attached=$(read_attached)
  local offset ue
  for ((offset = 0; offset < num_ues; offset++)); do
    ue=$(((next_restart_ue + offset) % num_ues))
    if [ "$(docker inspect --format '{{.State.Running}}' "${ue_containers[$ue]}" 2>/dev/null || true)" != true ]; then
      docker start "${ue_containers[$ue]}" >/dev/null
      restart_attempts[$ue]=$((restart_attempts[$ue] + 1))
      next_restart_ue=$(((ue + 1) % num_ues))
      printf '[recovery] UE %d restarted (%d attempts)\n' "$ue" "${restart_attempts[$ue]}"
      # Pace fresh attachment attempts across UEs instead of allowing a
      # simultaneous restart burst after a coverage-loss event.
      sleep 1
      break
    fi
  done
}

echo "[recovery] observing $num_ues UEs for ${duration_s}s"
deadline=$((SECONDS + duration_s))
while [ "$SECONDS" -lt "$deadline" ]; do
  sample_recovery_state
  sleep 1
done

echo "[recovery] waiting up to 60s for the final attachment state"
settle_deadline=$((SECONDS + 60))
while :; do
  sample_recovery_state
  if [[ "$attached" != *0* ]]; then
    break
  fi
  if [ "$SECONDS" -ge "$settle_deadline" ]; then
    break
  fi
  sleep 1
done

"${compose[@]}" logs --no-color oai-gnb > "$result_dir/gnb.log" 2>&1
"${compose[@]}" logs --no-color oai-upf > "$result_dir/upf.log" 2>&1
for ((ue = 0; ue < num_ues; ue++)); do
  docker logs "macemu-example-ue-$ue" > "$result_dir/ue-$ue.log" 2>&1
done

printf 'ue,restarts,reattachments,rrc_idle_exits,other_restarts,attached_at_end\n' > "$result_dir/per_ue.csv"
total_restarts=0
total_reattachments=0
total_idle_exits=0
total_other_restarts=0
valid=true
invalid_reason=
gnb_container=$("${compose[@]}" ps -q oai-gnb)
if [ -z "$gnb_container" ] \
    || [ "$(docker inspect --format '{{.State.Running}}' "$gnb_container" 2>/dev/null || true)" != true ]; then
  valid=false
  invalid_reason="gNB exited during the recovery run"
fi
if grep -Eq 'Could not send ITTI message|PFCP .* FAILED' "$result_dir/upf.log"; then
  valid=false
  [ -n "$invalid_reason" ] || invalid_reason="UPF reported a session/PFCP failure"
fi
if grep -q 'RNTI map full' "$result_dir/gnb.log"; then
  valid=false
  [ -n "$invalid_reason" ] || invalid_reason="MAC emulator RNTI routing table was exhausted"
fi
for ((ue = 0; ue < num_ues; ue++)); do
  container="macemu-example-ue-$ue"
  restarts=${restart_attempts[$ue]}
  final_attaches=$(grep -c 'TUN Interface .* successfully configured' \
    "$result_dir/ue-$ue.log" || true)
  reattachments=$((final_attaches - baseline_attaches[$ue]))
  final_idle_exits=$(grep -c 'NAS entered IDLE.*exiting for a fresh attach' "$result_dir/ue-$ue.log" || true)
  idle_exits=$((final_idle_exits - baseline_idle_exits[$ue]))
  other_restarts=$((restarts - idle_exits))
  [ "$other_restarts" -ge 0 ] || other_restarts=0
  attached_at_end=${attached:$ue:1}
  printf '%d,%d,%d,%d,%d,%s\n' "$ue" "$restarts" "$reattachments" \
    "$idle_exits" "$other_restarts" "$attached_at_end" >> "$result_dir/per_ue.csv"
  total_restarts=$((total_restarts + restarts))
  total_reattachments=$((total_reattachments + reattachments))
  total_idle_exits=$((total_idle_exits + idle_exits))
  total_other_restarts=$((total_other_restarts + other_restarts))

  if [ "$restarts" -lt 1 ] || [ "$reattachments" -lt 1 ] \
      || [ "$attached_at_end" != 1 ]; then
    valid=false
    [ -n "$invalid_reason" ] \
      || invalid_reason="one or more UEs did not restart and reattach"
  fi
done

if [ "$total_reattachments" -lt "$expected_reattachments" ]; then
  valid=false
  [ -n "$invalid_reason" ] \
    || invalid_reason="observed fewer than $expected_reattachments successful reattachments"
fi

freeze_count=$(grep -c '\[MACEMU\] freeze:' "$result_dir/gnb.log" || true)
printf 'scenario,ues,duration_s,expected_reattachments,restarts,reattachments,rrc_idle_exits,other_restarts,slot_freezes\n' \
  > "$result_dir/summary.csv"
printf '%s,%d,%d,%d,%d,%d,%d,%d,%d\n' "$scenario" "$num_ues" "$duration_s" \
  "$expected_reattachments" "$total_restarts" "$total_reattachments" \
  "$total_idle_exits" "$total_other_restarts" "$freeze_count" \
  >> "$result_dir/summary.csv"

if git -C "$repo_root" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  git -C "$repo_root" rev-parse HEAD > "$result_dir/git_commit.txt"
  git -C "$repo_root" status --short > "$result_dir/git_status.txt"
else
  printf '%s\n' "unavailable (source tree exported without .git)" > "$result_dir/git_commit.txt"
  printf '%s\n' "unavailable (source tree exported without .git)" > "$result_dir/git_status.txt"
fi

echo "[recovery] restarts=$total_restarts reattachments=$total_reattachments "\
"RRC-IDLE exits=$total_idle_exits other-restarts=$total_other_restarts slot-freezes=$freeze_count"
echo "[recovery] results: $result_dir"
if [ "$valid" != true ]; then
  printf 'invalid: %s\n' "$invalid_reason" > "$result_dir/status.txt"
  echo "[recovery] results are invalid: $invalid_reason" >&2
  exit 1
fi
printf 'valid\n' > "$result_dir/status.txt"
