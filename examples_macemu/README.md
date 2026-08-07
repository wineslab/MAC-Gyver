# MAC emulator examples

Each scenario owns the two files that determine its radio experiment:

- `gnb.yaml` defines the cell, antenna ports, TDD pattern, and scheduler.
- `channel.yaml` defines the channel, mobility, offered load, duration, and UE count.

Infrastructure that is identical across experiments lives under `common/`.
In particular, every scenario shares one `oai_db.sql` containing all 90 UE
subscribers and one UE configuration. The first `N` subscriber identities are
used for an `N`-UE scenario.

## Layout

```text
examples_macemu/
├── compose.yaml
├── Dockerfile.ran
├── Dockerfile.traffic
├── common/
│   ├── core-network/
│   │   ├── config.yaml
│   │   ├── mysql-healthcheck.sh
│   │   └── oai_db.sql
│   └── ue.yaml
└── scenarios/
    └── <scenario>/
        ├── channel.yaml
        └── gnb.yaml
```

The Compose file contains one gNB and reusable UE/traffic templates. The small
launcher starts as many UE instances as requested by `#@ ues` in the channel
configuration, pacing attachment without duplicating 90 services in YAML.

## Container prerequisite

Build the gNB and UE executables from the repository root if they are not
already present:

```bash
cd cmake_targets
./build_oai --ninja --gNB --nrUE
cd ..
```

The small RAN image extends OAI's dependency image from this checkout. Build it
from the repository root using OAI's standard Dockerfile:

```bash
docker build \
  --target ran-base \
  --tag ran-base:latest \
  --file docker/Dockerfile.base.ubuntu \
  .

docker compose -f examples_macemu/compose.yaml build
```

The repository is mounted at `/oai-ran` inside the RAN containers and their
working directory is set there. This lets the emulator load its bundled BLER
curves through repository-relative paths.

## Running a scenario

From the repository root:

```bash
examples_macemu/run.sh run static-2ue
```

The launcher selects the adjacent `channel.yaml` and `gnb.yaml`, starts the
core network and gNB, starts the number of UEs declared by `#@ ues` at
one-second intervals, and waits for every UE tunnel interface. For a
`throughput` scenario, the `run` action invokes `mgen.sh`, which offers
bidirectional UDP traffic at the aggregate `#@ dl_mbps` and `#@ ul_mbps`
rates. Each aggregate rate is divided evenly across the declared UEs. A
`recovery` scenario instead watches deliberate RRC-IDLE process exits and
verifies that Docker restarts and reattaches every UE.

After the warmup and measurement windows, results are written under
`examples_macemu/results/<scenario>-<UTC timestamp>/`:

- `summary.csv` contains aggregate offered and measured throughput.
- `per_ue.csv` contains each UE's IP and DL/UL throughput.
- `status.txt` marks the result valid or explains why it is invalid.
- `channel.yaml` and `gnb.yaml` record the exact experiment configuration.
- `gnb.log`, `upf.log`, `git_commit.txt`, and `git_status.txt` record the
  runtime logs and source state. A gNB exit or UPF session/PFCP failure marks
  the experiment invalid while retaining these artifacts for diagnosis.

Recovery scenarios use the same result directory layout, with restart and
reattachment counts in `summary.csv` and `per_ue.csv`, plus one log per UE.
The recovery harness restarts stopped UE containers in round-robin order at
one-second intervals. Throughput scenarios leave restart disabled so a UE
crash cannot be hidden.

The stack is torn down after `run`, including when validation fails. To bring up the same radio
scenario without running traffic or automatically stopping it, use:

```bash
examples_macemu/run.sh up static-2ue
```

Inspect or stop the running example with:

```bash
examples_macemu/run.sh status
examples_macemu/run.sh logs
examples_macemu/run.sh down
```

The equivalent low-level scenario selector is `MACEMU_SCENARIO`, relative to
this directory. For example, the launcher ultimately invokes Compose with
`MACEMU_SCENARIO=./scenarios/static-2ue`.

The optional `macemu_oracle` UL MCS policy provides a true-channel upper bound
for link-adaptation studies. It selects the highest MCS whose predicted
first-transmission BLER meets the configured UL BLER upper target. The oracle
uses each UE's last transmitted grant geometry and current emulated channel:

```yaml
ul_mcs_select_policy: "macemu_oracle"
```

The launcher discovers the CPUs available to Docker and divides them into
disjoint system/core-network, gNB, and UE pools. UEs are assigned round-robin
within the UE pool, while the slot clock and BLER worker remain in the gNB
pool. On a 20-CPU host this produces the same layout used by the Spark setup:
CPUs `0-5` for the system/core, `6-9` for the gNB, and `10-19` for UEs. Smaller
hosts use the same proportional layout and require at least four Docker CPUs.
`MACEMU_SLOT_CPU` can override the slot CPU within the detected gNB pool.

When Compose is invoked directly without the launcher, the gNB slot clock
falls back to the highest-numbered CPU available to its container.

Container destinations such as `/oai-ran` and `/opt/macemu` are intentionally
fixed internal mount points. No example contains a host-specific checkout,
username, node address, or hard-coded CPU assignment.

## Scenarios

| Directory | UEs | Purpose |
|---|---:|---|
| `static-2ue` | 2 | Small CDL-C 2x2 smoke test |
| `fullbuffer-90ue` | 90 | Ideal-channel capacity and timing stress |
| `mixed-mobility-32ue` | 32 | Four interleaved mobility classes |
| `levy-90ue` | 90 | Full-scale intermittent mobility |
| `tdl-c300-siso-16ue` | 16 | TDL-C300 on a 1x1 cell |
| `tdl-c300-siso-16ue-oracle` | 16 | Same TDL-C300 cell with true-channel UL MCS selection |
| `tdl-etu-siso-12ue` | 12 | ETU on a 1x1 cell |
| `walkaway-4ue` | 4 | Four 120-second coverage-loss and fresh-attachment cycles |
