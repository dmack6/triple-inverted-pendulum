# Simulator

Open `OPEN_SIMULATION.html` in Edge or Chrome. It works offline.

It models the pendulum dynamics, motor torque and lag, sensor delay, joint friction and the controller. It does not model mount strength, part fit or real stopping distance.

- **Randomize hardware on every reset** gives each run a slightly different build, varying mass, friction, wire stiffness, timing and noise. Enter a seed to replay a run.
- **Test 20 random builds** runs a batch and lists the failures by reason.

## Acceptance tests

```
node run_acceptance.js
```

This runs 22 cases of 30 seconds each. Five are expected to fail; they show the limits for friction, lag and sensor delay. See the [main README](../README.md#simulation-results).

`OPEN_SIMULATION.html` contains copies of `model.js`, `sequence_model.js` and `physics.js`. After changing any of them, run `python ../control/sync_simulation.py`.
