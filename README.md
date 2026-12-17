# Self-Balancing Two-Wheeled Robot

A two-wheeled robot that balances itself on an **ATmega328P (Arduino Uno)**. Firmware is bare-metal C written against AVR registers, with no Arduino core. A browser dashboard tunes the controller live and plots motor current and tilt.

[Demo video (muted)](docs/demo.mp4)

![Robot: wiring on top, 3D-printed case with OLED status display](docs/images/robot-pair.png)

## Highlights

- **Balances for a full 15 s run** from the rest pose with no commands sent during the run.
- **PD controller at about 200 Hz.** Timer2 CTC mode (`OCR2A = 77`, prescaler 1024) gives a 200.3 Hz tick. The ISR only sets a flag, so the slow I2C IMU read happens in the main loop.
- **Web Serial dashboard.** It is one HTML file with nothing to install. Start, stop, calibrate, send gains and watch live current and tilt.
- **Energy-aware.** The MCU sleeps in idle mode and powers down peripherals while stopped. Motor-side power drops **93%**, from 2.93 W balancing to 0.20 W stopped.
- **Layered safety.** There is a fall cut-off, a start-tilt check, a run-time limit that works without the PC, yaw-runaway detection and a 250 ms watchdog.

## Embedded techniques demonstrated

| Technique | Where |
|---|---|
| Digital I/O | Four motor direction lines driven through port registers |
| Timers | Timer2 is the 200 Hz control tick. Timer0 is the millis/micros time base and PWM |
| Interrupts | Timer2 compare, UART RX, Timer0 overflow |
| ADC | 10-bit shunt-voltage reading, filtered with an EMA (alpha = 0.1) |
| PWM / motor control | Timer0 fast PWM (977 Hz) into an L298N, with per-wheel dead band and gain |
| Serial | Interrupt-driven USART0 at 9600 baud with ring buffers and a line parser |
| I2C + display | 400 kHz I2C master shared by the BNO085 IMU and an SSD1306 OLED |

## System

```
 BNO085 IMU ──┐ I2C 400 kHz
 SSD1306 OLED ┴──────────────▶ ATmega328P ──PWM/DIR──▶ L298N ──▶ 2x 12 V Pololu 25D gearmotors
                                  ▲  │ ADC (A0)
              shunt resistor ─────┘  └─ UART over USB ◀──▶ PC dashboard (Web Serial)
```

## How it works

The robot is an inverted pendulum: the wheels must drive *under* the body to catch it as it falls. A BNO085 IMU measures the tilt, and the ATmega328P turns that into wheel torque 200 times a second.

**One control tick (every 5 ms):**

1. **Timer2 fires.** A CTC compare interrupt sets a flag only; no work is done inside the ISR. The main loop sleeps in idle mode until the flag is set.
2. **Read the IMU.** Pitch angle $\theta$, pitch rate $\omega$ (gyro Y) and yaw rate $\dot\psi$ (gyro Z) arrive over I²C.
3. **Safety checks.** If the tilt from upright exceeds the cut-off angle, or the run-time limit has passed, the motors are switched off.
4. **Compute the balance command** $u$ (below).
5. **Add the yaw correction** and split the command between the two wheels.
6. **Write PWM and direction** to the L298N, then update the filtered motor current.

## Control

```mermaid
flowchart LR
    IMU["BNO085 IMU<br/>pitch θ · pitch rate ω · yaw rate ψ̇"]
    ERR["Tilt error<br/>e = θ − (θ₀ + θt)"]
    PD["PD law<br/>u = Kp·e + Kd·ω<br/>limit ±255"]
    YAW["Yaw correction<br/>uyaw = −Kyaw·ψ̇<br/>limit ±60"]
    MIX["Wheel mix<br/>uA = u + uyaw<br/>uB = u − uyaw"]
    MAP["Motor map<br/>PWMw = gw·uw ± dw"]
    DRV["L298N driver<br/>2 gearmotors"]
    SAFE{"Safety<br/>fall · timeout"}

    IMU -->|θ| ERR --> PD --> MIX
    IMU -->|ω| PD
    IMU -->|ψ̇| YAW --> MIX
    MIX --> MAP --> DRV
    IMU -.-> SAFE -.->|motors off| DRV
    DRV -. "robot tilts" .-> IMU
```

The loop closes through the physical robot: the wheels move, the body tilts, and the IMU measures the new angle on the next tick.

### Tilt error

The upright angle $\theta_0$ is saved in EEPROM by the `CAL` command. The controller balances at a small forward offset $\theta_t$ (`TO=`, default $3^\circ$), so the tilt error is

$$
e = \theta - (\theta_0 + \theta_t)
$$

The difference is wrapped into $[-180^\circ, 180^\circ]$ so the error stays small across the $\pm180^\circ$ boundary.

### PD balance law

$$
u = \mathrm{clamp}\!\left(K_p\,e + K_d\,\omega,\; -255,\; 255\right)
$$

- $K_p\,e$ is the **proportional** term. It pushes the wheels toward the lean, in proportion to how far the body has tipped.
- $K_d\,\omega$ is the **derivative** term. The gyro rate $\omega = \dot\theta$ is used directly, so there is no noisy numerical differentiation of the angle. It damps the motion and stops the robot overshooting upright.
- The clamp keeps $u$ inside the 8-bit PWM range.

Final tuned gains: $K_p = 14$, $K_d = 1.0$.

### Yaw correction

Without correction the two motors never match exactly and the robot drifts into a spin. A proportional term on the yaw rate cancels it:

$$
u_{yaw} = \mathrm{clamp}\!\left(-K_{yaw}\,\dot\psi,\; -60,\; 60\right), \qquad K_{yaw} = 0.5
$$

$$
u_A = u + u_{yaw}, \qquad u_B = u - u_{yaw}
$$

If $u_{yaw}$ sits at its $\pm60$ limit and the robot is still turning faster than $15^\circ/\mathrm{s}$ for 100 ticks (0.5 s), the firmware switches yaw correction off and reports that the sign (`YAWSIGN=`) is probably wrong.

### Motor mapping

Gearmotors do not move until the PWM passes a minimum value, so each wheel $w \in \{A, B\}$ gets a dead-band offset after scaling:

$$
\mathrm{PWM}_w =
\begin{cases}
\;\;\,g_w\,u_w + d_w & g_w\,u_w > 1 \\
0 & |g_w\,u_w| \le 1 \\
\;\,g_w\,u_w - d_w & g_w\,u_w < -1
\end{cases}
$$

with gain $g_A = g_B = 0.60$ and dead band $d_A = 54$, $d_B = 60$ (out of 255). The dead bands come from the measured start-up PWM of each motor, so both wheels begin to move at the same tilt error. The result is clamped to $\pm255$; the sign sets the L298N direction pins and the magnitude sets the enable-pin duty cycle.

### Current sensing

A $3.33\,\Omega$ shunt on ADC channel A0 gives the motor current. With a 5 V reference and a 10-bit ADC:

$$
I\,[\mathrm{mA}] = \frac{5000}{1023 \times 3.33}\;N_{ADC}
$$

and an exponential moving average smooths it:

$$
\bar I_k = \bar I_{k-1} + 0.1\,\left(I_k - \bar I_{k-1}\right)
$$

### Safety

| Protection | Behaviour |
|---|---|
| Fall cut-off | Motors off if the tilt from upright exceeds `CUT=` (default $60^\circ$) |
| Run-time limit | Optional `RUN=` seconds, enforced on the robot even if the serial link drops |
| Watchdog | 250 ms hardware watchdog resets a hung MCU |
| Yaw runaway | Yaw correction disabled automatically (see above) |

## Serial protocol

One ASCII line per command. Gains are sent in hundredths, so `KP=1400` sets Kp = 14.

| Command | Effect |
|---|---|
| `START` / `STOP` / `CAL` | Start or stop balancing. `CAL` saves the current angle as upright |
| `KP=` `KD=` `TO=` | Controller gains and target offset |
| `GA=` `GB=` | Per-motor gain |
| `YP=` `YAWSIGN=` | Yaw correction gain and sign |
| `DIR=` `CUT=` `RUN=` | Drive direction, fall cut-off angle, run-time limit |
| `?` | Report current settings |

The robot replies at 10 Hz with `T,<err×10>,<mA>,1` telemetry lines, plus `G`, `X`, `Y`, `S` and `E` lines for settings, state and events.

## Dashboard

![Dashboard](docs/images/dashboard.png)

Open [`dashboard/index.html`](dashboard/index.html) in **Chrome or Edge**, press Connect and choose the Uno's port (9600 baud). Each gain shows whether the robot confirms the value you sent.

## Hardware

ATmega328P (Uno), BNO085 IMU (I2C 0x4B), L298N driver, two 12 V Pololu 25D HP gearmotors (20.4:1), a 3.33 Ω shunt (three 10 Ω in parallel) for current sensing, and an SSD1306 128×64 OLED (0x3C).

| Uno pin | Function |
|---|---|
| D5, D7, D8 | Motor A enable (PWM), forward, reverse |
| D6, D12, D13 | Motor B enable (PWM), forward, reverse |
| A0 | Shunt voltage |
| A4, A5 | I2C SDA, SCL |


## Engineering lessons

| Problem | Cause | Fix |
|---|---|---|
| Uno reset when the motors started | Shared supply dipped | Power the Uno from USB. Common ground. Watchdog stops the motors on a hang |
| Chip shorted | No common ground between USB and supply | One common ground node |
| No usable current reading | Faulty ACS Hall sensor, then a shunt shorted on the motor body | Shunt resistor, insulated, read with ground and A0 at opposite ends |
| Slow control loop (about 78 Hz) | I2C IMU read every 5 ms | IMU report every 10 ms, about 180 ticks per second |
| Loop stalled by serial output | 64-byte buffer at 9600 baud | Ten short telemetry lines per second |
| Hard to tune | Zero angle drift, unequal motors | EEPROM upright angle, per-wheel dead band and gain, yaw correction, forward offset |

## Limitations and future work

- There are no encoders, so the robot balances in place but cannot drive, and it drifts along the floor. A cascaded speed loop or LQR is the next step.
- The Uno runs from USB and the motors from a bench supply, so there is no battery.
- Replace the shunt with a working Hall-effect sensor, which gives lower loss and better accuracy.
- Replace the L298N with a MOSFET driver. The L298N drops about 2 V.

## Repository layout

```
firmware/     C source: main.c plus Clock, I2c, Imu, Oled and Uart drivers
dashboard/    index.html, the Web Serial dashboard
docs/         project report (PDF) and images
```

## Build and run

1. Create an Atmel Studio 7 (or avr-gcc) project for the ATmega328P at 16 MHz and add everything in `firmware/`.
2. Build and upload to the Uno.
3. Open `dashboard/index.html` in Chrome or Edge and connect at 9600 baud.

![Top view: BNO085 IMU on the stripboard, Uno below, wheels fitted](docs/images/robot-top-view.jpg)

## Credits

The BNO085 driver is based on the [SparkFun BNO080 Arduino Library](https://github.com/sparkfun/SparkFun_BNO080_Arduino_Library) (MIT licence).

Author: Abdulbasit Yekeen
