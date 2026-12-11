# feedback-loop-sim: a PID-controlled thermal system

A sampled-data simulation of heating, meant for teaching. It has a first-order plant, an actuator whose output is
bounded, anti-windup through conditional integration, sensor noise from a seed, and experiments that can be exported.
Tests check the simulation against continuous-time solutions derived independently, and they check how it recovers once
saturation ends. It is a study of a model, not a controller validated on hardware and not a tool that tunes automatically.

## Reproducing the results

Python 3.12 is required. Run from the repository root:

```bash
python -m venv .venv
# Windows:
.venv\Scripts\python -m pip install -r requirements-dev.txt
.venv\Scripts\python -m pytest -q
.venv\Scripts\python demo.py

# Linux/macOS:
.venv/bin/python -m pip install -r requirements-dev.txt
.venv/bin/python -m pytest -q
.venv/bin/python demo.py
```

The demo needs no display. It writes seven figures, as PNG and SVG, into `images/`, puts the full numerical report in
`results/metrics.json`, and writes eleven trace CSVs into `results/`. The CSVs are generated and are not committed.
If you want the checked-in snapshots left as they are, run `python demo.py --output-dir build/demo`.
Pass `--show` to display the figures, or pick a single one with `--experiment baseline_pid`.
The local font cache of Matplotlib lives under `build/` rather than in the home directory.
Although dependencies are pinned, transitive packages and the fonts on a platform can still change whether figure files
are identical from one environment to another. Physical traces depend on neither NumPy nor Matplotlib.
On Python 3.12, CI runs the tests and the exporter without a display, and then uploads the figures, CSVs and metrics as
an artifact.

## The plant, its units and sampling

```text
dT/dt = -(T - T_ambient)/tau + gain*u
T[n+1] = T[n] + dt * (-(T[n] - T_ambient)/tau + gain*u[n])
```

| Quantity | Default | Unit |
|---|---:|---|
| Ambient temperature (initial) | 20 | °C |
| Time constant of the plant, `tau` | 12 | s |
| Gain of the heater, `gain` | 4 | °C/s per unit power |
| Sampling interval of the controller, `dt` | 0.1 | s |
| Heater command that is applied, `u` | 0–1 | Dimensionless fraction of full power |
| Slew limit, optional | 0.1 | Power units per second; 0.01 per 0.1s sample |
| Nominal gains `Kp`, `Ki` and `Kd` | 0.18, 0.015 and 0.03 | 1/°C, 1/(°C·s) and s/°C |

At full power the equilibrium is `20 + 4*12 = 68°C`. The heater has no way to cool actively, and it cannot hold a
temperature below the ambient one. To hold 50°C the required power is `(50-20)/(4*12) = 0.625`.
A demand of 100°C is therefore unreachable, and that is intentional.

Once per sample, the physical state is advanced with forward Euler. For the open-loop update to be monotone,
`dt <= tau` is needed, while stability of the controller can demand a timestep that is much smaller.
At time `t` the controller reads the sensor, applies power throughout `[t,t+dt)`, and records the physical state that
results at `t+dt`. In the CSV, `applied_power` on row `n` is the command that was used over `(time[n-1],time[n]]`, and
the first row has no interval before it. Steps of the setpoint are recorded exactly at the boundary.

Gaussian noise is added only at the moment the sensor is read, and it never alters the temperature of the plant.
Every plant owns a seeded RNG of its own. Experiments without noise give reference responses; when filters are compared,
the standard deviation is 0.5°C and the seed is 7, and both runs get identical noise innovations.
While it warms up, the moving average over 10 samples uses however many samples it actually has, and once it is full it
adds roughly 0.45s of group delay. Filtering may cut noise and chatter of the actuator, but it can also reduce the
stability margin, so it does not help in every case.

## The controller and saturation

```text
e[n] = setpoint[n] - measurement[n]
D[n] = -(measurement[n] - measurement[n-1]) / dt
requested = Kp*e + Ki*integral + Kd*D
applied = magnitude_and_slew_limit(requested)
```

Taking the derivative on the measurement avoids an artificial kick when the setpoint alone changes, and the first
derivative sample is zero. The bounded command that was applied is what `PID.compute()` returns, so callers do not have
to clamp again. To inspect the request, use `raw_output`. Rate limiting sits inside the controller, which lets
anti-windup work with the command that the plant really receives.

Conditional integration looks at the difference between requested and applied values **right now**.
It accepts `error*dt` when the command can be applied, or when the increment of the integral moves the request closer to
the value that was applied. While magnitude or slew saturation lasts, accumulation that pushes outward is frozen, and an
error pointing inward can unwind at either bound. If the proposed increment were tested instead, a pure-I controller
could never get started whenever its first increment crosses a limit. As is typical for this sampled conditional method,
one increment past a limit may remain, and the method is neither back-calculation nor an exact projection.
The integral is measured in °C·s and has no arbitrary clamp at ±10. `anti_windup=False` exists so that the comparison can
be made; it is not the default. A reset clears the history and puts the actuator at its lower limit to begin with.

## Results that were measured

`demo.py` generates the checked-in [numerical report](results/metrics.json) and the plots.
The nominal results come from a step from 20 to 50°C without noise, lasting 180s, with the gains listed above.
Those gains are a conservative example chosen for this plant and are not claimed to be an optimal tuning.

| Controller | Overshoot | Time to settle | Mean error, final 10s |
|---|---:|---:|---:|
| P (`Kp=0.18`) | 0°C | Never within band | +3.112°C |
| PI | 0°C | 28.8 s | +0.000003°C |
| PID | 0°C | 28.1 s | +0.000003°C |
| PID with a 0.1/s slew limit | 0°C | 34.6 s | +0.000004°C |

The settling time is the first sample after which **every later sample** remains within 2% of the initial displacement
from the true temperature to the target, where the band is at least 0.1°C. In this case the band is ±0.6°C.
Overshoot is taken in the direction of the step, so for a step that falls it means undershooting below the target.
The steady-state error is the target minus the mean true temperature over the final 10s.
Errors printed as small values describe this finite numerical experiment without noise; they say nothing about the
accuracy of sensors or real hardware. Settling is only judged within the observation horizon, and it is `null` if it is
never reached.

![P, PI and PID comparison](images/compare_pid_modes.png)
![Baseline PID](images/baseline_pid.png)

In the experiment with an unreachable demand, 100°C is held for 60s and then 40°C is requested.
With conditional integration, settling takes **29.2s after release**, and the overshoot of the falling step is 1.729°C.
With anti-windup turned off it takes **123.0s**, and after 60s of recovery the temperature is still above 67°C.
Both runs use the same bounded actuator, so the effect of integral accumulation is isolated.
Here anti-windup makes recovery better, though it does not remove every transient.

![Saturation release and integral accumulation](images/anti_windup_recovery.png)

In the noisy comparison with a seed, the RMS error of the feedback against the true state, measured over 150 to 180s,
drops from **0.527°C to 0.216°C**. Over that window the total variation of the heater drops from
**120.02 to 9.84 power units**, where total variation is the sum of absolute changes between samples.
Both measurements belong to this particular scenario, and filtering also alters the closed-loop trajectory and adds delay.

![Filtering of the sensor and variation of the control](images/filtered_control.png)
![Setpoint steps](images/step_response.png)
![Actuator slew limiting](images/ramp_limited_heater.png)

## Verification against analysis, and a limitation of tuning

When power is constant, the exact continuous solution is `T(t)=20+48*u*(1-exp(-t/12))`.
If Euler's timestep is halved, the numerical error is halved as well.
For P control that is not saturated, the pole is `-(1/tau + gain*Kp)` and the steady-state error is
`(setpoint-ambient)/(1+gain*tau*Kp)`. Rather than comparing with another implementation of the same recurrence, the tests
compare both the transient and the equilibrium with those formulas. For PI, they independently solve
`y''+(1/tau+gain*Kp)*y'+gain*Ki*y = gain*Ki*R`, with `y(0)=0` and `y'(0)=gain*Kp*R`, and they check that convergence in
the timestep is first order while confirming that the actuator is not saturated. Further checks cover release from
saturation for demands that can and cannot be reached, starting with pure I, thermal bounds, the final heater power,
keeping the sensor separate from the state, time alignment of filtering, and the metrics that are measured.

This continuous first-order plant has no delay, and it has **no finite ultimate P gain**: for every nonnegative `Kp`,
its pole under P control remains negative. It therefore cannot produce the marginal continuous oscillation that the
ultimate-gain experiment of Ziegler and Nichols requires. This follows directly from the pole given above, and the
[University of Michigan lightbulb control tutorial](https://ctms.engin.umich.edu/CTMS/index.php?aux=Activities_Lightbulb)
relies on the same argument about the first-order pole. For the ultimate-gain method and why it needs a critical
oscillation, see Åström and Murray's [Feedback Systems, PID Control](https://www.cds.caltech.edu/~murray/books/AM08/pdf/fbs-pid_01Jan19.pdf).

By contrast, sampled P control with Euler has the pole `1-dt*(1/tau+gain*Kp)`, so with `dt=0.1s`
linear stability without saturation requires `Kp < 4.97917`. The plot for Kp=5 shows an instability caused by discrete
sampling; clipping keeps the nonlinear trace bounded, but it does not establish linear stability.
This oscillation is not a valid continuous `Ku/Tu`. The filename `ziegler_nichols_demo.py` has been kept and now
explains this limitation, while the invented tuning and plot from before were removed.

![Diagnostic of the sampling instability](images/sampling_limit.png)

## Interactive examples and limits of the model

Once the environment is activated, `main.py`, `step_response.py`, `compare_pid_modes.py`, `filtered_control.py`,
`ramp_limited_heater.py` and `ziegler_nichols_demo.py` show the experiment that corresponds to each of them.
They all share the same simulation engine. `realtime_animation.py` replays a 60s simulation from a seed at 10Hz, and
neither redraws nor repeated frames ever advance the model. It visualizes the simulation and is not a scheduler for
real-time hardware. No script for interactive tuning is included.

Left out of the model are dead time, heat flow in space, changes in ambient temperature, nonlinear behaviour of the
heater, disturbances to the process, and hardware constraints other than the limits on power and slew.
The noise is Gaussian measurement noise without correlation. No claim about robustness of the gains is made beyond the
ranges of plant and timestep that were tested. For this simple plant PI already performs well, and PID is kept so that
derivative feedback and how sensitive it is to noise can be studied.
