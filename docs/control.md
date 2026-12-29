# Speed identification and control

Input: DShot throttle (48 to 2047). Output: speed in rpm. Sampling period: 10 ms. The complete MATLAB work, with its plots, is in [plant_identification.pdf](plant_identification.pdf) (in Spanish).

## 1. Speed measurement

The sensor produces 30 pulses per revolution. The period between pulses is measured with MCPWM capture at 80 MHz. The final firmware averages the last full revolution, with a maximum window of 50 ms, and applies a median of 3 samples. Averaging over the revolution cancels the slot position errors and the disc eccentricity. Pulses that arrive before half of the previous period are also discarded.

## 2. Static curve

![Static curve](img/static_curve.png)

- Linear zone with chuck (throttle 80–460): rpm ≈ 6.46·throttle − 70.8.
- With the chuck there is an irregularity near 3000 rpm, and the speed levels off around 3700 rpm.
- Without the chuck neither appears up to 4670 rpm (throttle 700).

## 3. Dynamic model

Small steps were applied around several operating points, and a first-order model with delay was fitted to each one. The nominal model is the median of the 15 steps with a fit above 50 % in the 100–400 throttle zone:

```
G(s)  = 6.766 · e^(−0.009 s) / (0.300 s + 1)
Gd(z) = z^-1 · (0.03245 z + 0.1897) / (z − 0.9672)      Ts = 0.01 s
```

The plant is not linear over the whole range. Near 500 rpm the gain rises to about 10 rpm/unit and the time constant to 1 s; in the high zone the gain drops to 3.4–4.2 rpm/unit.

## 4. Controller

![Control loop](img/control_loop.png)

```
u = table(ref) + 0.09 · dref/dt + Kp · e + I
Kp = 0.3337     Ki = 1.2119     50 ≤ u ≤ 720
```

- **PI:** calculated with `pidTuner` on Gd(z). Phase margin of 81.9°, gain margin of 24 dB.
- **Static feedforward:** interpolated rpm → throttle table, obtained from the static curve.
- **Acceleration feedforward:** compensates for the inertia during ramps.
- **Anti-windup:** the integrator is frozen while the output is saturated in the direction of the error.
- **Start:** the motor has no internal sensors, so it receives a kick of throttle 160 until it exceeds 250 rpm, with 3 attempts.

![Evolution of the control](img/control_evolution.png)

The same 10-step recipe with the three versions of the control. The error axis is clipped at ±250 rpm; the ramp down at 2000 rpm/s, near second 62, exceeds it in the first two versions, and the final braking does so in all three. The final firmware limits the ramp to 1000 rpm/s.

## 5. Stability and band to avoid

![Stability](img/band_stability.png)

At 3000 rpm an oscillation with a period of 2 to 3 s appears and grows during the run, up to 88 rpm above the setpoint. At 2600 and 3200 rpm the standard deviation is 0.6 rpm.

## 6. Safety in the firmware

| Condition | Response |
|---|---|
| Measured speed above 5000 rpm | throttle ramped down in 2 s and error on the display |
| Motor stopped for 0.5 s while running | new start kick |
| 3 failed starts | error on the display |
| Lid open (if the switch is installed) | throttle ramped down and error |

## Reproducing the analysis

```matlab
run('matlab/setup_paths.m')        % adds the data to the path
cd data/identification
identification                     % requires System Identification and Control System Toolbox
cd ../runs
plot_control                       % one run and comparison of all of them
plot_recipe                        % 10-step recipe in data/control
```

The live scripts (`.mlx`) are commented in Spanish. The figures on this page are regenerated with `python tools/generate_figures.py`.
