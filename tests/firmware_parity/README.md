# Firmware / simulator parity test

This test checks that the ESP32 controller (`firmware/triple_pendulum/controller_core.h`) makes the same decisions as the browser simulator's controller (`simulation/physics.js`) when both are fed the same sensor readings. It covers swing-up, balance, both sequence transitions, the holds, and aborts.

## Running it

From this folder (needs Node.js and g++):

```
node record_sim.js            # nominal run; or: node record_sim.js 3  (randomized build, seed 3)
g++ -std=c++17 -O2 -I ../../firmware/triple_pendulum replay_firmware.cpp -o replay
./replay rec.txt
```

## What it reports

- **Mode timeline:** the firmware's mode at each change next to the simulator's, which should match step for step.
- **Command difference:** the largest difference in commanded acceleration between the two.

## Results at this revision

- **Nominal run:** the timeline matched at every step (swing-up → balance at 3.37 s → first drop at 6.37 s → DUU hold → second drop → DUD hold). The largest command difference was 0.017 m/s², which is float-versus-double rounding.
- **Randomized seeds 1–7:** no mode mismatches, including runs that aborted.
- **Largest single-step difference:** 7 m/s², at a speed-limit clip during braking in seed 2. This is a rounding boundary, not a logic difference.

## What it does not test

This is a host build of the controller only. The ESP32-S3 sketch was also compiled with the board core. See the firmware README for settings.
