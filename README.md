# Self-Balancing Two-Wheeled Robot

A two-wheeled robot that balances itself on an **ATmega328P (Arduino Uno)**. Firmware is bare-metal C written against AVR registers, with no Arduino core. A browser dashboard tunes the controller live and plots motor current and tilt.

[![Robot balancing and recovering from pushes](docs/images/demo-preview.gif)](docs/demo.mp4)

[Watch the full 50 s demo (muted)](docs/demo.mp4)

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

## Control

The robot is an inverted pendulum. The BNO085 IMU measures the tilt, and every 5 ms (200 Hz, from a Timer2 interrupt) the ATmega328P turns it into wheel torque that drives the wheels under the body to catch it.

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "22px", "lineColor": "#f59e0b", "primaryColor": "#e0f2fe", "primaryBorderColor": "#0ea5e9", "primaryTextColor": "#0c4a6e", "edgeLabelBackground": "#fff7ed"}, "flowchart": {"wrappingWidth": 700, "htmlLabels": true, "nodeSpacing": 60, "rankSpacing": 70, "padding": 20}}}%%
flowchart TB
    IMU["<b>BNO085 IMU</b><br/>pitch θ &nbsp;·&nbsp; pitch rate ω &nbsp;·&nbsp; yaw rate ψ̇"]

    ERR["<b>1. Tilt error</b><br/>e = θ − (θ₀ + θt)<br/><i>θ₀ = saved upright (CAL)</i><br/><i>θt = 3° forward offset</i>"]
    YAW["<b>3. Yaw correction</b><br/>u_yaw = −Kyaw · ψ̇<br/>limit ±60<br/><i>Kyaw = 0.5</i>"]
    PD["<b>2. PD balance law</b><br/>u = Kp · e + Kd · ω<br/>limit ±255<br/><i>Kp = 14 &nbsp;·&nbsp; Kd = 1.0</i>"]

    MIX["<b>4. Wheel mix</b><br/>u_A = u + u_yaw<br/>u_B = u − u_yaw"]
    MAP["<b>5. Motor map</b><br/>PWM_w = g_w · u_w ± d_w<br/>(zero when |g_w · u_w| ≤ 1)<br/><i>g = 0.60 &nbsp;·&nbsp; d_A = 54, d_B = 60</i>"]
    DRV["<b>L298N driver</b><br/>direction pins = sign of PWM<br/>enable-pin duty = |PWM|"]
    BODY(("Robot<br/>tilts"))
    SAFE{"<b>Safety</b><br/>tilt &gt; 60°<br/>or run timeout"}
    OFF["Motors off"]

    IMU --> ERR --> PD
    IMU -- "ω" --> PD
    IMU -- "ψ̇" --> YAW
    PD --> MIX
    YAW --> MIX
    MIX --> MAP --> DRV --> BODY
    BODY -. "next tick" .-> IMU
    IMU --> SAFE -- "trip" --> OFF

    classDef sense fill:#dcfce7,stroke:#22c55e,stroke-width:3px,color:#14532d
    classDef calc fill:#e0f2fe,stroke:#0ea5e9,stroke-width:3px,color:#0c4a6e
    classDef act fill:#fef3c7,stroke:#f59e0b,stroke-width:3px,color:#78350f
    classDef warn fill:#fee2e2,stroke:#ef4444,stroke-width:3px,color:#7f1d1d
    class IMU sense
    class ERR,PD,YAW,MIX,MAP calc
    class DRV,BODY act
    class SAFE,OFF warn
    linkStyle default stroke:#f59e0b,stroke-width:3px
```

| Protection | Behaviour |
|---|---|
| Fall cut-off | Motors off if the tilt from upright exceeds `CUT=` (default 60°) |
| Run-time limit | Optional `RUN=` seconds, enforced on the robot even if the serial link drops |
| Watchdog | 250 ms hardware watchdog resets a hung MCU |
| Yaw runaway | Yaw correction disables itself if it sits at its limit while the robot still turns faster than 15°/s for 0.5 s |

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
