#!/usr/bin/env bash

set -euo pipefail

example_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd "$example_dir/.." && pwd)
compose=(docker compose -f "$example_dir/compose.yaml")
project_label=com.docker.compose.project=macemu-example

usage()
{
  cat <<'EOF'
Usage:
  examples_macemu/run.sh run <scenario>
  examples_macemu/run.sh up <scenario>
  examples_macemu/run.sh down
  examples_macemu/run.sh logs
  examples_macemu/run.sh status

Example:
  examples_macemu/run.sh run static-2ue
EOF
}

remove_one_off_containers()
{
  local container
  while read -r container; do
    [ -n "$container" ] && docker rm -f "$container" >/dev/null
  done < <(docker ps -aq \
    --filter "label=$project_label" \
    --filter label=com.docker.compose.oneoff=True)
}

expand_cpu_list()
{
  local spec=$1
  local part first last cpu
  local old_ifs=$IFS
  IFS=,
  for part in $spec; do
    case "$part" in
      *-*)
        first=${part%-*}
        last=${part#*-}
        for ((cpu = first; cpu <= last; cpu++)); do
          printf '%d\n' "$cpu"
        done
        ;;
      *)
        printf '%d\n' "$part"
        ;;
    esac
  done
  IFS=$old_ifs
}

join_cpu_list()
{
  local old_ifs=$IFS
  IFS=,
  printf '%s' "$*"
  IFS=$old_ifs
}

configure_cpu_layout()
{
  local online_spec
  local cpu
  local cpu_count
  local ue_cpu_count
  local gnb_cpu_count
  local system_cpu_count
  local requested_slot_cpu=${MACEMU_SLOT_CPU:-}
  local slot_cpu_valid=false
  local -a online_cpus=()
  local -a system_cpus=()
  local -a gnb_cpus=()

  online_spec=$(docker run --rm --entrypoint /bin/sh ran-base:latest \
    -c 'cat /sys/devices/system/cpu/online')
  while IFS= read -r cpu; do
    [ -n "$cpu" ] && online_cpus+=("$cpu")
  done < <(expand_cpu_list "$online_spec")

  cpu_count=${#online_cpus[@]}
  if [ "$cpu_count" -lt 4 ]; then
    echo "MAC emulator examples require at least four Docker CPUs; found $online_spec" >&2
    exit 1
  fi

  # Keep the upper half for UEs, up to four preceding CPUs for the gNB, and
  # the lower remainder for Docker, the host, and the core network. With the
  # Spark's 20 CPUs this reproduces the established 0-5 / 6-9 / 10-19 split.
  ue_cpu_count=$((cpu_count / 2))
  gnb_cpu_count=$((cpu_count - 1 - ue_cpu_count))
  [ "$gnb_cpu_count" -le 4 ] || gnb_cpu_count=4
  if [ "$gnb_cpu_count" -lt 2 ]; then
    ue_cpu_count=$((ue_cpu_count - (2 - gnb_cpu_count)))
    gnb_cpu_count=2
  fi
  system_cpu_count=$((cpu_count - gnb_cpu_count - ue_cpu_count))

  system_cpus=("${online_cpus[@]:0:system_cpu_count}")
  gnb_cpus=("${online_cpus[@]:system_cpu_count:gnb_cpu_count}")
  ue_cpus=("${online_cpus[@]:system_cpu_count + gnb_cpu_count:ue_cpu_count}")

  export MACEMU_GNB_CPUSET
  MACEMU_GNB_CPUSET=$(join_cpu_list "${gnb_cpus[@]}")
  if [ -n "$requested_slot_cpu" ]; then
    for cpu in "${gnb_cpus[@]}"; do
      [ "$cpu" = "$requested_slot_cpu" ] && slot_cpu_valid=true
    done
    if [ "$slot_cpu_valid" != true ]; then
      echo "MACEMU_SLOT_CPU=$requested_slot_cpu is outside the detected gNB CPU set $MACEMU_GNB_CPUSET" >&2
      exit 1
    fi
  else
    export MACEMU_SLOT_CPU=${gnb_cpus[$((gnb_cpu_count - 1))]}
  fi
  export MACEMU_BLER_CPU=${MACEMU_BLER_CPU:-${gnb_cpus[0]}}

  echo "[macemu] CPU layout: system/core=$(join_cpu_list "${system_cpus[@]}") "\
"gNB=$MACEMU_GNB_CPUSET (slot=$MACEMU_SLOT_CPU, BLER=$MACEMU_BLER_CPU) "\
"UE pool=$(join_cpu_list "${ue_cpus[@]}")"
}

down()
{
  remove_one_off_containers
  "${compose[@]}" down --remove-orphans
}

command=${1:-}
case "$command" in
  down)
    down
    exit 0
    ;;
  logs)
    "${compose[@]}" logs -f oai-gnb oai-nr-ue
    exit 0
    ;;
  status)
    "${compose[@]}" ps -a
    exit 0
    ;;
  up|run)
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

scenario=${2:-}
scenario_dir="$example_dir/scenarios/$scenario"
channel_config="$scenario_dir/channel.yaml"
if [ -z "$scenario" ] || [ ! -f "$channel_config" ] || [ ! -f "$scenario_dir/gnb.yaml" ]; then
  echo "Unknown or incomplete scenario: $scenario" >&2
  echo "Available scenarios:" >&2
  find "$example_dir/scenarios" -mindepth 1 -maxdepth 1 -type d -exec basename {} \; | sort >&2
  exit 2
fi

num_ues=$(sed -n 's/^#@ *ues: *//p' "$channel_config" | head -n1)
if ! [[ "$num_ues" =~ ^[0-9]+$ ]] || [ "$num_ues" -lt 1 ] || [ "$num_ues" -gt 90 ]; then
  echo "Invalid '#@ ues' value in $channel_config: $num_ues" >&2
  exit 2
fi
scenario_mode=$(sed -n 's/^#@ *mode: *//p' "$channel_config" | head -n1)
case "$scenario_mode" in
  throughput|recovery) ;;
  *)
    echo "Invalid '#@ mode' value in $channel_config: $scenario_mode" >&2
    exit 2
    ;;
esac

for binary in nr-softmodem nr-uesoftmodem; do
  if [ ! -x "$repo_root/cmake_targets/ran_build/build/$binary" ]; then
    echo "Missing $binary; build the OAI gNB and nrUE first." >&2
    exit 1
  fi
done
if ! docker image inspect ran-base:latest >/dev/null 2>&1; then
  echo "Missing ran-base:latest. Build it with:" >&2
  echo "  docker build --target ran-base --tag ran-base:latest --file docker/Dockerfile.base.ubuntu ." >&2
  exit 1
fi
configure_cpu_layout
if [ -n "$(docker ps -aq --filter "label=$project_label")" ]; then
  echo "A MAC-emulator example is already present; run '$0 down' first." >&2
  exit 1
fi

export MACEMU_SCENARIO="./scenarios/$scenario"
started=false
cleanup_failed_start()
{
  if [ "$started" = true ]; then
    echo "Startup failed; removing the partial example stack." >&2
    down >/dev/null 2>&1 || true
  fi
}
trap cleanup_failed_start EXIT

wait_for_control_plane()
{
  local deadline=$((SECONDS + 60))
  local ngap_ready=false
  local pfcp_ready=false

  echo "[macemu] waiting for NGAP and PFCP readiness"
  while :; do
    if [ "$ngap_ready" = false ] \
        && "${compose[@]}" logs --no-color oai-gnb 2>&1 \
          | grep 'Received NGSetupResponse' >/dev/null; then
      ngap_ready=true
      echo "[macemu] NGAP ready"
    fi
    if [ "$pfcp_ready" = false ] \
        && "${compose[@]}" logs --no-color oai-smf 2>&1 \
          | grep 'Successfully added UPF node' >/dev/null; then
      pfcp_ready=true
      echo "[macemu] PFCP ready"
    fi
    if [ "$ngap_ready" = true ] && [ "$pfcp_ready" = true ]; then
      return 0
    fi
    if [ "$SECONDS" -ge "$deadline" ]; then
      echo "[macemu] control-plane readiness timed out" >&2
      return 1
    fi
    sleep 1
  done
}

echo "[macemu] starting core network and gNB for '$scenario'"
"${compose[@]}" up -d --build oai-gnb
started=true
wait_for_control_plane

echo "[macemu] starting $num_ues UEs at one-second intervals"
for ((ue = 0; ue < num_ues; ue++)); do
  printf -v imsi '208990100001%03d' "$((100 + ue))"
  ue_cpu=${ue_cpus[$((ue % ${#ue_cpus[@]}))]}
  MACEMU_UE_CPUSET="$ue_cpu" "${compose[@]}" run -d --no-deps \
    --name "macemu-example-ue-$ue" \
    -e "NODE_NUMBER=$ue" \
    -e "IMSI=$imsi" \
    oai-nr-ue >/dev/null
  printf '[macemu] UE %d/%d started (IMSI %s, CPU %s)\n' \
    "$((ue + 1))" "$num_ues" "$imsi" "$ue_cpu"
  sleep 1
done

echo "[macemu] waiting for $num_ues UE tunnel interfaces"
deadline=$((SECONDS + 180))
while :; do
  gnb_container=$("${compose[@]}" ps -q oai-gnb)
  if [ -z "$gnb_container" ] \
      || [ "$(docker inspect --format '{{.State.Running}}' "$gnb_container" 2>/dev/null || true)" != true ]; then
    printf '\n[macemu] gNB exited while waiting for UE attachment\n' >&2
    "${compose[@]}" logs --no-color --tail 100 oai-gnb >&2 || true
    exit 1
  fi
  for ((ue = 0; ue < num_ues; ue++)); do
    ue_container="macemu-example-ue-$ue"
    if [ "$(docker inspect --format '{{.State.Running}}' "$ue_container" 2>/dev/null || true)" != true ]; then
      if [ "$scenario_mode" = recovery ]; then
        printf '\n[macemu] restarting UE %d while waiting for initial attachment\n' "$ue"
        docker start "$ue_container" >/dev/null
        sleep 1
      else
        printf '\n[macemu] UE %d exited while waiting for attachment\n' "$ue" >&2
        docker logs --tail 100 "$ue_container" >&2 || true
        exit 1
      fi
    fi
  done
  attached=0
  for ((ue = 1; ue <= num_ues; ue++)); do
    if "${compose[@]}" exec -T oai-gnb ip link show "oaitun_ue$ue" >/dev/null 2>&1; then
      attached=$((attached + 1))
    fi
  done
  printf '\r[macemu] attached: %d/%d' "$attached" "$num_ues"
  if [ "$attached" -eq "$num_ues" ]; then
    printf '\n'
    break
  fi
  if [ "$SECONDS" -ge "$deadline" ]; then
    printf '\n[macemu] attachment timed out\n' >&2
    exit 1
  fi
  sleep 2
done

if [ "$command" = up ]; then
  trap - EXIT
  echo "[macemu] example is running"
  echo "[macemu] logs: $0 logs"
  echo "[macemu] stop: $0 down"
  exit 0
fi

if [ "$scenario_mode" = recovery ]; then
  "$example_dir/recovery.sh" "$scenario"
else
  "$example_dir/mgen.sh" "$scenario"
fi
echo "[macemu] experiment complete; stopping the stack"
down
started=false
trap - EXIT
