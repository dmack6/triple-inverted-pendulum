# Triple inverted pendulum

A desk-top rig that uses one motor to swing three hinged links up from hanging and balance them upright on a moving cart. This repo holds the ESP32-S3 firmware, the control design code, a browser simulator, tests and the 3D-printed parts.

**Status: in progress.** One link balances on the real hardware so far. Balancing all three works in simulation but has not been shown on the rig yet.

![Printed parts](hardware/full_size/parts_preview.png)

## Try the simulator

Download the repo and open [`simulation/OPEN_SIMULATION.html`](simulation/OPEN_SIMULATION.html) in Edge or Chrome. It runs offline with no install.

## How it works

- **Sensing:** three AS5600 magnetic encoders, one per joint, read through a TCA9548A I2C multiplexer.
- **Actuation:** a JMC iHSV42 integrated servo drives the cart by belt along a 600 mm rail.
- **Swing-up:** a planned trajectory tracked with time-varying LQR.
- **Balance:** state feedback with a Kalman estimator, running every 4 ms on the ESP32-S3.
- **Shared logic:** the simulator's controller mirrors the firmware's, so the two can be compared step by step.

## Repository layout

| Folder | Contents |
|---|---|
| [`firmware/`](firmware) | ESP32-S3 Arduino sketch and generated controller tables |
| [`control/`](control) | Python tools: measure parts, plan trajectories, design gains |
| [`simulation/`](simulation) | Browser simulator and its acceptance tests |
| [`tests/`](tests) | Firmware-versus-simulator parity check |
| [`hardware/mini/`](hardware/mini) | Printed parts for the current desk-clamped rig (180 / 145 / 110 mm links) |
| [`hardware/full_size/`](hardware/full_size) | Earlier, larger design (250 / 200 / 150 mm links) with parametric OpenSCAD source |

## Simulation results

Run `node simulation/run_acceptance.js` (needs Node.js). A case passes if all three links stay balanced for the last 10 seconds of a 30-second run, within 5° peak and 3° RMS.

**17 of 22 cases pass**, including the nominal rig, mass errors from -10% to +20%, and drive lag up to 6 ms. The five failures show where the margins run out:

- joint friction at 200% and 300% of the design value
- drive lag of 7 and 8 ms
- sensor delay of 4 ms

Low joint friction matters most, so measure it before relying on these results.

## Safety

This is a prototype, not a certified safety system. The firmware ships with motion disabled. Read [`firmware/README.md`](firmware/README.md) before powering the motor.
