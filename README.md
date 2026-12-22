# Industrial tank level control

**MATLAB · Simulink · Nonlinear modelling · P, PI and PID control**

A 200 L tank must reach 64 cm, recover when a second outlet opens and hold its level despite sensor ripple. The pump can deliver only 3 L/s. What happens when the controller asks for more?

**PI anti-windup reduced step overshoot from 40.02% to 0.66%** in the reference simulation. With the same proportional and integral gains, the peak fell from 75.21 cm to 64.19 cm.

![Four controller responses during filling and after an extra outlet opens](results/comparison.png)

[Simulation replay](results/TankReplay.mp4) · [Five-page lab guide](docs/TankGuide.pdf) · [Full results in CSV](results/performance.csv)

> **Verification status** — The chart, table and replay use independent numerical calculations based on the model equations. MATLAB and Simulink verification is pending. The model uses illustrative parameters and has no hardware validation.

## Results

| Controller | Overshoot | Settling time | Dip after extra draw | Recovery | Integrated absolute error |
|---|---:|---:|---:|---:|---:|
| P | 0.00% | Outside band | 2.91 cm | Outside band | 1,205.9 cm·s |
| **PI with anti-windup** | **0.66%** | **37.9 s** | **1.74 cm** | **48.3 s** | **593.1 cm·s** |
| PID with anti-windup | 2.51% | 64.3 s | 1.59 cm | 49.6 s | 615.2 cm·s |
| PI without anti-windup | 40.02% | 146.0 s | 1.40 cm | 42.6 s | 1,040.6 cm·s |

**Why the saved model uses PI.** PI gave the lowest total tracking error. PID reduced the load dip by another 0.15 cm, but the sum of absolute pump command changes during the final 60 s rose from 14.24 to 32.61 L/s. The controllers share gains to isolate each term's effect. Independent tuning could change the ranking.

Overshoot is relative to the 28 cm step. Settling requires the true level to stay within ±0.56 cm until the load changes. Recovery uses ±0.5 cm from the load change until ripple begins. “Outside band” corresponds to `NaN` in the CSV. The PI case without anti-windup still has some startup error at 160 s, so its smaller dip needs that context.

## Run in MATLAB

Download or clone the repository. Set MATLAB's **Current Folder** to the directory containing [tank_demo.m](tank_demo.m). The full run requires MATLAB and Simulink. No Control System Toolbox, Simscape or external data files are required.

```matlab
R = tank_demo(true,true);
```

1. Check for `All six Simulink checks passed` and confirm that `R.verified` is true.
2. Open **Level scope** and press **Run** in the generated `TankLevelControl.slx`. Use **Flow scope** to compare inlet and outlet flows and **Alarm scope** to inspect the level flags.
3. Compare the fresh `performance.csv`, `PI_trace.csv` and `comparison.png` in the project root with the [reference results](results/). Further runs refresh those root files and save numbered models to preserve earlier model edits.

For MATLAB alone, run `R = tank_demo(false,true);`. Set the second argument to `false` to skip animation. MATLAB-only runs skip the Simulink checks.

## Feedback loop

```mermaid
flowchart TD
    R[Setpoint] --> E((Error))
    E --> C[Controller]
    C -->|Raw request| S[Limit to 0–3 L/s]
    S -->|Limited command| P[Pump]
    P -->|Inlet flow| T[Tank with gravity drain]
    L[Extra outlet] -->|Withdrawal| T
    T -->|True level| M[Level transmitter]
    N[Sensor ripple] --> M
    M -->|Subtract measured level| E
    M -->|Measured level for PID| C
    S -.->|Limited minus raw request| C
```

The outer loop corrects level error. The dashed path corrects the integral term whenever the pump command reaches a limit. Sensor ripple changes the reading directly. Extra withdrawal changes the water balance directly.

## Tank and pump equations

The tank has a constant cross-sectional area of 0.20 m². A 1 cm rise stores 0.002 m³, or 2 L. With height $h$ in cm, time in seconds and flows in L/s, [tank_sim.m](tank_sim.m) implements the following balance.

$$
2 \frac{dh}{dt} = q - 0.20\sqrt{h} - d
$$

Here $q$ is actual inlet flow, $0.20\sqrt{h}$ is gravity drainage and $d$ is the extra withdrawal. The pump follows the limited command $u$ with a first-order lag.

$$
1.5 \frac{dq}{dt} = u - q
$$

At 64 cm, gravity drains $0.20\sqrt{64}=1.6$ L/s. Opening the second outlet raises the required inlet to **2.4 L/s**, leaving 0.6 L/s of pump capacity for recovery.

| Parameter | Value |
|---|---:|
| Capacity / modelled height | 200 L / 0–100 cm |
| Initial level / target | 36 cm / 64 cm |
| Initial inlet flow | 1.2 L/s |
| Pump command range | 0–3 L/s |
| Pump time constant | 1.5 s |
| Derivative filter time constant | 1 s |
| Low / high alarm thresholds | 20 cm / 80 cm |
| Sample interval / duration | 0.1 s / 360 s |

## Controller design

The measured level $y$ includes sensor ripple. The error is $e=r-y$, where $r$ is the setpoint. The controller adds a 1.2 L/s bias to balance the initial drain. It calculates a raw flow request $v$ and limits it to the pump range.

$$
v=1.2+K_p e+I-K_d\frac{y-f}{T_f}, \qquad u=\min(3,\max(0,v))
$$

**P** responds to the current error. **PI** accumulates error in $I$ to correct a persistent offset. **PID** also uses the filtered rate of the measured level, so a setpoint step alone produces no derivative kick. The filter state $f$ starts at 36 cm.

$$
\frac{df}{dt}=\frac{y-f}{T_f}, \qquad
\frac{dI}{dt}=K_i e+K_{aw}(u-v)
$$

| Case | $K_p$ | $K_i$ | $K_d$ | $K_{aw}$ |
|---|---:|---:|---:|---:|
| P | 0.40 | 0 | 0 | 0 |
| PI | 0.40 | 0.012 | 0 | 0.04 |
| PID | 0.40 | 0.012 | 0.5 | 0.04 |
| PI without anti-windup | 0.40 | 0.012 | 0 | 0 |

**What anti-windup does at 10 s.** The error jumps to 28 cm. The controller requests 12.4 L/s, but the pump accepts 3 L/s. Back-calculation adds $0.04(3-12.4)=-0.376$ L/s² to the integral rate. This offsets the positive error contribution of 0.336 L/s², preventing the integral from building up while the pump is saturated.

## Test sequence

| Time | Event | What to inspect |
|---|---|---|
| 0 s | Begin at equilibrium at 36 cm | Inlet and drain both equal 1.2 L/s. |
| 10 s | Raise the target to 64 cm | Compare overshoot and settling with anti-windup on and off. |
| 160 s | Add 0.8 L/s of withdrawal | Measure the maximum dip and recovery time. |
| 300–360 s | Add 0.5 Hz and 1.3 Hz ripple with amplitudes of 0.2 and 0.1 cm | Compare PI and PID command movement. |

### Verification and limits

[build_tank.m](build_tank.m) generates an editable Simulink model. The main script compares ten signals over 3,601 samples for each of the four controller cases and two additional PI alarm tests at 15 cm and 85 cm. Each comparison requires a maximum absolute difference below $10^{-6}$. Both implementations use forward Euler integration.

The alarms indicate measured level only. They do not stop the pump. Emptying and overflow dynamics are outside the model.

### Try a different load

Change `p.load` from `0.8` to `1.0` in `tank_demo.m`. At 64 cm the pump must now deliver 2.6 L/s. Compare the dip and recovery time with the reference run, then restore the original value. Page 5 of the guide covers a separate anti-windup gain experiment.

To inspect the limited PI command and actual pump flow after a run, use

```matlab
figure
plot(R.time,R.data(:,[4 5],2))
grid on
xlabel('Time (s)')
ylabel('Flow (L/s)')
legend('Command','Actual inlet')
```

## Further reading

- [MathWorks on back-calculation and saturation](https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html)
- [MathWorks on creating models with code](https://www.mathworks.com/help/simulink/programmatic-modeling.html)
- [Control Engineering on level control objectives](https://www.controleng.com/tricks-of-the-trade-level-control/)
