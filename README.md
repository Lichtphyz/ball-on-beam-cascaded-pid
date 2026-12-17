# Ball on Beam: Cascaded PID with a Moving Counterweight

A ball-balancing seesaw in which the beam is tilted **not** by a motor at the pivot, but by a servo-driven counterweight sliding underneath it. Controlling the ball therefore means controlling one second-order system (counterweight → beam angle) with another (beam angle → ball position): a fourth-order, cascaded control problem. We implemented the two loops on two separate microcontrollers that talk over a serial link.

<p align="center">
  <img src="docs/img/final_side.jpg" width="49%" alt="Final system, side view">
  <img src="docs/img/counterweight_rack_pinion.jpg" width="49%" alt="Servo-driven rack-and-pinion counterweight under the beam">
</p>

**Team:** Meshi Shachaf (mechanical design and fabrication, including the counterweight rack-and-pinion system, and project documentation) and Daniel Licht (control software, sensing, and tuning). The modeling and testing work was shared.

**Outcome in brief:** The system met its goals. It positioned the ball at commanded setpoints and rejected disturbances using the full cascaded architecture. However, it was not reliable. It sat very close to the edge of stability, and its performance was limited mainly by how far and how fast the counterweight could move. This README focuses on how we got there and what we learned, more than on the final numbers.

**Doing it the hard way, on purpose:** The ball rolls on top of a fully exposed, flat two-rail beam. We knew from the start that an enclosed beam, a concave beam, or a proper track for the ball would have been easier to sense and more stable to control. We chose the exposed design anyway, to push the limits of what we could control and to challenge ourselves.

---

## How it works

<p align="center"><img src="docs/img/concept_sketch.jpg" width="70%" alt="Original concept sketch"></p>

| Component | Role |
|---|---|
| 3× VL53L1X time-of-flight sensors | Two at the beam ends for ball position, one beneath the beam for beam angle |
| SG90 micro servo + 3D-printed rack and pinion | Moves a ~53 g counterweight about ±3.5 cm along the underside of the beam |
| Arduino Mega 2560 | **Outer loop:** ball position → requested beam angle |
| Arduino UNO R4 WiFi | **Inner loop:** beam angle → servo/counterweight position |
| 2× ERM vibration motors | Mounted on the beam to break static friction ("stiction") of the ball |

<p align="center">
  <img src="docs/img/component_diagram.png" width="48%" alt="Component block diagram">
  <img src="docs/img/software_flow.png" width="48%" alt="Software flow across the two boards">
</p>

Wiring: [schematic](docs/img/schematic.png), [vibration motors](docs/img/vibration_motor_schematic.png).

## Development process

The full progression is preserved in [`firmware/`](firmware/) (one folder per stage) and in this repository's commit history.

### 1. Second-order first: servo tilts the beam directly
The first build linked the servo directly to the beam (stages 01–06). This system controlled quickly and fairly smoothly, even with a steel ball bearing. It let us validate the sensing and the PID implementation before taking on the harder problem.

<p align="center">
  <img src="docs/img/stage1_direct_servo_narrow_beam.jpg" width="32%" alt="First iteration, narrow beam, servo linked directly to the beam">
  <img src="docs/img/stage2_wide_beam_two_sensors.jpg" width="32%" alt="Widened beam with ToF sensors at both ends">
  <img src="docs/img/stage2_proof_of_concept.jpg" width="32%" alt="Proof-of-concept build">
</p>

Along the way we:
- **Widened the beam rails** so the ball rolled more stably.
- **Added a third ToF sensor** under the beam to measure angle, which the cascaded design would need.
- **Doubled the loop rate** (~7 Hz → ~14 Hz) and strengthened derivative action for the proof-of-concept review.

### 2. The time sink: time-of-flight sensing
Most debugging time went into the sensors and the I²C bus:
- **Three identical sensors on one bus.** We used XSHUT pins to hold each sensor in reset at boot and assign it a unique address.
- **Crosstalk and timing.** The end sensors face each other across the beam. We staggered their measurement windows and tuned timing budgets against loop period, trading precision for cycle time.
- **Noisy returns off a small sphere.** A flat target gave about ±2 mm. The ball gave ±6–10 mm and occasional spurious readings. We used two sensors, one per end, and handed off to whichever had the cleaner view of the ball. We also reduced the sensors' region of interest and limited each sensor's usable range in software. This was necessary after a raised support (added for servo clearance) began producing false returns.

### 3. Fourth-order: controlling the ball through the counterweight
Replacing the direct linkage with a sliding counterweight made the problem much harder. The actuator now only *influences* the beam's angular acceleration, and the ball responds to the beam's angle. We split control into a cascade:

- **Inner loop (UNO R4):** PID on measured beam angle, commanding the counterweight servo.
- **Outer loop (Mega):** PI(D) on ball position, sending a requested beam angle over `Serial1`.

This could have been done on a single board. We chose two deliberately, to treat the problem as one control system commanding another, a common structure in real systems. The serial link was new to us and largely worked well. It did cost cycle time that we never fully recovered: the full loop including sensor reads ran at about 90 ms.

Other physical problems we solved:
- **Stiction:** the ball would stop on a nearly level beam. Vibration motors on the beam fixed this. (We had first tried servo dither, which you can see in stage 05.)
- **Wire torques:** stiff wiring to the moving beam acted like a spring. We moved to fewer, more flexible wires.
- **Servo clearance:** one support arch was redesigned around the servo gearbox.

### 4. Tuning on the edge
Tuning the two nested loops was by far the most time-consuming part. We tuned the inner loop slightly underdamped (~10% overshoot) for speed, then tuned the outer loop on top of it. Typical behavior was a period of non-linear "bouncing" off the beam ends, followed by an underdamped, decaying oscillation into the setpoint. Small gain changes could tip the system into sustained oscillation, which strongly suggests it was operating near the limit of stability. Stage 09 is a later experiment that feeds ball position forward into the inner loop.

## Modeling vs. reality

We built a Simulink model ([`simulation/`](simulation/)) from first-principles physics. It used a small-angle approximation, treated the counterweight assembly as a point mass, modeled the ball as a hollow shell, and included linear drag. The model only became realistic once we added **saturation on counterweight travel and speed**. Without those limits the simulated controller "solved" the problem by moving the counterweight impossibly far and fast, an early hint of the real system's main bottleneck.

<p align="center"><img src="docs/img/simulink_model.png" width="85%" alt="Simulink model of the cascaded plant"></p>

<p align="center">
  <img src="docs/img/sim_step_response.png" width="48%" alt="Simulated step response">
  <img src="docs/img/measured_step_response.png" width="48%" alt="Measured step response">
</p>
<p align="center"><em>Left: simulated step response (m vs. s). Right: measured response to a −0.1 → +0.1 m setpoint change. Note the non-linear bouncing before t ≈ 34 s, then decaying oscillation.</em></p>

| | Simulated | Measured |
|---|---|---|
| Ball settling time (linear region) | ~36 s | ~36 s |
| Ball overshoot | 0.05 m | ~0.06 m |
| Beam-angle rise / settling time | — | 0.3 s / 1 s |
| Ball steady-state error | — | ≈ one ball radius (~20 mm) |

The settling behavior matched surprisingly well. Amplitude and oscillation period did not, which we attribute to the ~12 Hz control rate, actuator lag, and the larger step used on the real system.

**Final gains:** inner loop K<sub>p</sub> = 5.5, K<sub>i</sub> = 0.6, K<sub>d</sub> = 1.925; outer loop K<sub>p</sub> = 1.8, K<sub>i</sub> = 0.05, K<sub>d</sub> = 0.

## What we would change

1. **Faster counterweight, with more travel.** This was the biggest limit on performance. A lighter mass that can move farther and faster would give the inner loop much more authority, and the simulation pointed at this from the start.
2. **A concave beam.** This is the easier option we deliberately passed up at the start. A curved track makes the ball run away more slowly, which makes the open-loop plant less unstable. It would also keep the ball on the track and presenting a more consistent target to the sensors.
3. **Tighter loop timing.** Reduce serial overhead between the boards and push the overall control rate above ~12 Hz.

## Repository layout

```
firmware/
  01_servo_test/            SG90 bring-up
  02_tof_sensor_test/       two VL53L1X sensors on one I2C bus
  03_direct_servo_pid/      2nd-order: servo tilts beam, PID on ball position
  04_wide_beam/             retune after widening the beam
  05_beam_angle_sensor/     adds beam-angle ToF sensor, loop timing, dither test
  06_sine_setpoint/         sinusoidal setpoint tracking
  07_first_cascade/         first working two-board cascade
  08_final_demo/            demo configuration (Mega outer loop + UNO R4 inner loop)
  09_feedforward_experiment/ post-demo experiment: ball-position feed-forward
simulation/                 Simulink models (MATLAB)
data/                       raw serial logs from runs + MATLAB cleanup/plotting script
hardware/                   counterweight bucket print file
docs/img/                   photos and figures
```

Firmware depends on the Pololu [`VL53L1X`](https://github.com/pololu/vl53l1x-arduino) library and the standard `Servo` library. The code is preserved as written during the project.

**A note on history:** this repository was assembled after the fact from archived project snapshots. Commits follow the order of development as reconstructed from the code itself; their dates are approximate.

**A note on tools:** The project itself (design, firmware, modeling, and tuning) was done without coding agents or AI assistants, apart from occasional browser-based Google searches while debugging C++. An AI coding assistant was used only afterward, to assemble this repository and draft this README from the original project files.

## License

[MIT](LICENSE)
