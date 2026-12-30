# Control design tools

These turn measurements of the real parts into controller tables for the firmware and simulator. You need Python with numpy and scipy, plus Node.js. Trajectory planning also needs CasADi (`pip install casadi`), and `regenerate.py` needs Arduino CLI.

| Script | Purpose |
|---|---|
| `measure.py` | Turn free-swing logs and masses into a measured plant model |
| `fit_lag.py` | Estimate drive lag from a `BUMP` log |
| `mini_plant.py` | Estimate a plant from a parts list |
| `regenerate.py` | Re-plan swing-up, design the gains, check them in simulation, compile, then install |
| `sequence_generate.py`, `seq_casadi.py` | Plan the swing-up and pose transitions |
| `build_sequence.py` | Design all gains and write the firmware and simulator tables |
| `sync_simulation.py` | Embed the updated model in the simulator page |

## Measuring the links

For each complete link, measure its mass, its axis-to-axis distance, and its centre of mass from the top axis. Then let it swing freely from about 0.2 rad for 30 s, record it with the firmware's `LOG` command, and run:

```
python measure.py link swing_L1.csv --mass 0.0181 --com 0.117
```

Measure friction at each joint separately. Fill in a copy of `measurements_TEMPLATE.json`, then build the plant:

```
python measure.py build measurements.json > plant_measured.json
```

## Re-planning

For swing-up and balance only:

```
python regenerate.py plant_measured.json
```

To include the pose sequence:

```
python sequence_generate.py plant_measured.json --stage swing --T 5.0 --guess seq_swing.npz
python sequence_generate.py plant_measured.json --stage t1 --alt --T 1.8 --guess seq_t1.npz
python sequence_generate.py plant_measured.json --stage t2 --alt --T 1.6 --guess seq_t2.npz
python build_sequence.py plant_measured.json
python sync_simulation.py
```
