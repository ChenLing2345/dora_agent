# Navigation application entry points

This directory contains the production Dora YAML and Python orchestration for mapping, localization, and autonomous navigation. Start with the project-level `README.md` and `docs/OPERATIONS.md`.

Primary commands:

```bash
python3 apps/adora_nano_navigation/adora_nav.py map --clean
python3 apps/adora_nano_navigation/adora_nav.py nav --localize --relative 0.30 -0.15 --global-relative
python3 apps/adora_nano_navigation/adora_nav.py stop
```

Persistent named-waypoint navigation keeps the same localization instance
running while goals are submitted at runtime:

```bash
dora start --attach -n adora-persistent-navigation \
  apps/adora_nano_navigation/adora_nano_persistent_navigation.yml
```

The persistent flow starts idle and does not move until it receives a valid
dynamic goal command.

## Read-only navigation status

With the persistent flow running in the `gosim` environment, inspect its most
recent supervisor status without sending a goal or any motion command:

```bash
dora-nav status
dora-nav status --json
```

The first form prints one operational summary line. The JSON form exposes the
versioned snapshot for Octos and other skills. The snapshot defaults to
`/tmp/adora_navigation_status.json` and is accepted only while it is at most
2000 ms old.

Status queries fail closed with one of these prefixes:

- `UNAVAILABLE`: the persistent flow has not produced a status snapshot;
- `INVALID`: the snapshot or its schema is malformed;
- `STALE`: the snapshot is no longer being updated.

`dora-nav status` is read-only: it never opens the goal FIFO and never sends a
goal, velocity, stop, replan, or process-control request.

## Cancel the active navigation request

With the persistent flow still running, cancel navigation without stopping
localization or shutting down Dora:

```bash
dora-nav cancel
```

The command uses the dedicated `/tmp/adora_cancel_command_fifo` endpoint. A
valid request immediately clears the current dynamic goal, commands zero
velocity, and reports `state=CANCELLED reason=user_cancelled` through
`dora-nav status`. Repeating `dora-nav cancel`, including while idle, is safe
and idempotent.

After cancellation, submit a waypoint normally, for example:

```bash
dora-nav point1
```

Every submission has a new `goal_id`, so it releases the cancellation latch
even when the new waypoint has the same coordinates as the cancelled one.
If the persistent flow or its cancel bridge is unavailable, `dora-nav cancel`
fails quickly instead of blocking.

Generated YAML and Dora session/output files are runtime artifacts and are not part of the source distribution.

## Octos ADORA NANO navigation Skill

Source: `octos/skills/adora-nano-navigation`. Install it on the Dora device:

```bash
source /usr/local/miniconda3/etc/profile.d/conda.sh
conda activate gosim
cd /home/HwHiAiUser/ADORA-NANO-Navigation
cargo install --path tools/dora_nav --root "$CONDA_PREFIX" --force
octos/skills/adora-nano-navigation/install.sh
```

Octos navigates one point with `scripts/adora-navigation point1 --wait --json`.
It invokes the point task only after the result is `REACHED`; after that task
returns `SUCCEEDED`, it continues to the next requested point. Requirements for
other task-Skill members are in
`octos/skills/adora-nano-navigation/references/task-skill-contract-zh.md`.
