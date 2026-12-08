# KeAnSi Quadruped Robot

![KeAnSi quadruped robot rotating](assets/robot-spin.gif)

A quadruped robot made as a project for the [MMA4004 course](https://www.ntnu.edu/studies/courses/MMA4004) at NTNU. The task was to navigate an obstacle course with adjustable ramps and a corridor with multiple turns.

The project uses ESP32 controllers, a PC dashboard for control and testing, servo calibration tools, and MuJoCo for simulation.

## Setup

- Python 3.12+ with Tkinter
- Run commands from the repository root

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt -r servo_calibration/requirements.txt
```

## Run

| Task | Command |
|---|---|
| Dashboard | `python dashboard/run.py` |
| Servo calibration | `python servo_calibration/gui.py` |
| Ramp in simulation | `python robot.py walk --ramp` |
| Full course in simulation | `python robot.py walk --ramp --find-corridor` |
| Simulation options | `python robot.py walk --help` |
| Model checks | `python robot.py check b10` |

- Dashboard: http://127.0.0.1:8765
- Gait settings: `reference/gait.toml` (dashboard and simulation)
- Generated reports and recordings: `results/` (ignored by Git)

## Calibration and firmware

1. Upload `servo_calibration/esp32_calibration/esp32_calibration.ino`.
2. Calibrate using the GUI. Measurements save to `servo_calibration/measurements.json`.
3. Export the header: `python servo_calibration/export_controller.py --output firmware/controller_esp32/measured_servos.h`.
4. Upload `firmware/controller_esp32/controller_esp32.ino` with its accompanying headers.

- Arduino libraries: Adafruit PWM Servo Driver and SparkFun BMI270
- Camera firmware: `firmware/timer_camera/`
- Wi-Fi: sketch `wifi_config.h` files configure connection to the PC's 2.4 GHz hotspot
- Yaw angles: -45 to +45 degrees
- Pitch angles: -90 to +45 degrees; +45 means foot down
- Stop: disables PWM; servo power remains on

## CAD and rebuild

- Current assembly and parts: `cad/B10_1/`
- Rebuild simulation: `python robot.py build`
- After STEP changes:
  1. `python -m pip install -r requirements-cad.txt`
  2. `python cad/export_b10_sim.py`
  3. `python robot.py build`

## Gait

The following functions and parameters show a representation of the gait used:

$$
\theta_{\text{yaw},i} =
\underbrace{\textcolor{#FFD8B1}{R(\tau)}}_{\substack{\text{ramp-}\\ \text{up}}}\,
\underbrace{A}_{\substack{\text{swing}\\ \text{size}}}\,
\underbrace{s_i}_{\substack{\text{leg}\\ \text{scale}}}\,
\left(\underbrace{
\overbrace{\sigma f}^{\substack{\text{forward} \\ \text{scale}}} +
\overbrace{c}^{\substack{\text{heading} \\ \text{correction}}} +
\overbrace{\rho_i k}^{\substack{\text{strafe} \\ \text{term}}}
}_{\text{steering}}\right)\,
\underbrace{\textcolor{#B5EAD7}{Y(}\textcolor{#BDE0FE}{u_i}\textcolor{#B5EAD7}{)}}_{\substack{\text{step}\\ \text{shape}}}
$$

$$
\theta_{\text{pitch},i} =
\underbrace{P}_{\text{stance}} -
\underbrace{\textcolor{#FFD8B1}{R(\tau)}}_{\substack{\text{ramp-}\\ \text{up}}}\,
\underbrace{L}_{\substack{\text{lift}\\ \text{height}}}\,
\underbrace{\textcolor{#E0BBE4}{S(}\textcolor{#FFF5BA}{h_i}\textcolor{#E0BBE4}{)}}_{\substack{\text{lift}\\ \text{profile}}}
$$

$$
\textcolor{#FFD8B1}{R(\tau)} = \min\!\left(1, \frac{\tau}{T}\right), \qquad
\textcolor{#E0BBE4}{S(x)} = x^2(3 - 2x), \qquad
\textcolor{#BDE0FE}{u_i} = \left(\frac{t}{T} + \varphi_i\right) \bmod 1
$$

$$
\textcolor{#B5EAD7}{Y(}\textcolor{#BDE0FE}{u}\textcolor{#B5EAD7}{)} =
\begin{cases}
\dfrac{2\textcolor{#BDE0FE}{u}}{d} - 1, & \textcolor{#BDE0FE}{u} < d \\[8pt]
1 - 2\,\textcolor{#E0BBE4}{S}\left(\dfrac{\textcolor{#BDE0FE}{u} - d}{1 - d}\right), & \textcolor{#BDE0FE}{u} \ge d
\end{cases}
$$

$$
\textcolor{#FFF5BA}{h_i} = \max\!\left(0,\ \min\!\left(1,\ \frac{\textcolor{#FFC8DD}{v_i}}{e},\ \frac{1 - \textcolor{#FFC8DD}{v_i}}{e}\right)\right), \qquad
\textcolor{#FFC8DD}{v_i} = \frac{\textcolor{#BDE0FE}{u_i} - d}{1 - d}
$$

---

<details>
<summary><strong>Parameter Descriptions</strong></summary>

Table explaining each symbol used. Starting with time-related parameters, followed by gait shape, steering, then the helper functions.

| Symbol | Name | Description |
|---|---|---|
| $t$ | Gait time | The running clock of the gait cycle. |
| $\tau$ | Elapsed time | The time since the gait started, used to ramp the motion up smoothly. |
| $T$ | Gait period | The duration of one full gait cycle. |
| $d$ | Stance duty fraction | The share of each cycle during which a leg is on the ground, from 0 to 1. |
| $e$ | Lift edge fraction | The fraction of the swing phase used to ease the leg up and down at the start and end. |
| $\varphi_i$ | Phase offset | The timing shift for leg $i$, which sets how the legs are coordinated (trot, crawl, or crest). |
| $A$ | Yaw amplitude | The maximum hip swing angle for the leg's sideways motion. |
| $L$ | Pitch lift | The maximum knee lift height during the swing. |
| $P$ | Stance pitch | The baseline knee angle while the leg is on the ground. |
| $\sigma_i$ | Side sign | Equals +1 for left legs and -1 for right legs. |
| $\rho_i$ | Front/rear sign | Equals +1 for front legs and -1 for rear legs. |
| $f$ | Forward scale | The amount of forward stepping. |
| $c$ | Heading correction | A constant offset used to correct the robot's turning direction. |
| $k$ | Strafe term | The amount of sideways (lateral) stepping. |
| $s_i$ | Leg scale | Scales the stride for each leg. Front legs use 1, and rear legs use a separate scale. |
| $\textcolor{#FFD8B1}{R(\tau)}$ | Ramp-up function | Rises linearly from 0 to 1 over the first gait period, then stays at 1. |
| $\textcolor{#E0BBE4}{S(x)}$ | Smoothstep function | Creates a smooth S-shaped curve that starts and ends with no abrupt change in speed. |
| $\textcolor{#BDE0FE}{u_i}$ | Phase position | The leg's position within the current cycle, wrapped to the range 0 to 1. |
| $\textcolor{#B5EAD7}{Y(}\textcolor{#BDE0FE}{u}\textcolor{#B5EAD7}{)}$ | Step shape | Maps the phase position to a back-and-forth stepping curve, with a stance segment and a swing segment. |
| $\textcolor{#FFF5BA}{h_i}$ | Lift profile value | A value from 0 to 1 that controls how high the leg lifts, based on the lift edges. |
| $\textcolor{#FFC8DD}{v_i}$ | Swing progress | The leg's progress through its swing phase, from 0 at the start to 1 at the end. |

</details>
