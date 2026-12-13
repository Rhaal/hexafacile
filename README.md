# Stabilized exoskeleton

CPU-first research simulation for a pelvic-chassis hexapod. The initial
model has a free base, 14 powered joints and a configurable rigid payload.
The model is for mechanical investigation with simulated dummy loads.

## Setup

Use Python 3.11–3.14 and run these commands from the repository root.
On Windows PowerShell, activate with `.venv/Scripts/Activate.ps1`.

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[test]'
python -m pytest -q
```

The dependency versions are pinned in `pyproject.toml`. Linux distributions
that split out venv need the matching Python venv package for standard setup.

## Run

```sh
python -m exoskeleton.compare_stances
python -m exoskeleton.check_stance --forward-m 0.01
python -m exoskeleton.trace_stance
python -m exoskeleton.check_replant
python -m exoskeleton.search_replants
python -m exoskeleton.check_yaw_trial
python -m exoskeleton.m1_replay --out m1-results
python -m exoskeleton.m1_controlled --out m1-controlled-results
python -m exoskeleton.simulate
python -m exoskeleton.simulate --payload-kg 75
python -m mujoco.viewer --mjcf=exoskeleton/hexapod.xml
```

The viewer opens the default 30 kg MJCF and requires a graphical display.
The headless simulation applies fixed zero joint-position targets and prints
final normal loads, static support margin and actuator utilization.
The stance comparison uses ideal point contacts in independent geometric layouts.
The stance check tests whether fixed foot centers can match their initial
positions after a forward chassis displacement at fixed height and attitude.
It also reports local coupled pelvis motion allowed by the stance Jacobian.
The stance trace scans 100 mm of forward pelvis motion with five fixed
foot centers and checks level recovery at the original heading.
The replant check samples RP swing arcs and screens touchdown points
shared by tilted and level pelvis poses.
The moving-pelvis search tests posterior-first RP orders ending in a
level pose at the original or a changed heading.
It also runs an in-memory kinematic comparison with yaw at the RP mounts.
The yaw trial check refines the candidate and screens sample-by-sample
contact equilibrium, existing actuator limits and required mount yaw torque.
The M1 replay writes raw per-step traces and a JSON gate summary to a new
output directory. See the [M1 experiment report](docs/m1-powered-yaw.md).
The controlled benchmark runs standing, six individual lifts, and then
conditioned forward replays and sensitivity cases. See the [control report](docs/m1-load-aware-control.md).

See [architecture review](docs/architecture.md) and [implementation status](docs/status.md).

## License

The project is released under [Apache License 2.0](LICENSE).
