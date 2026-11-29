# Jarvis Car: Gesture-Controlled Robot

**COE411: Embedded and Cyber-Physical Systems, Fall 2026, American University of Sharjah**

> [!NOTE]
> Placeholders are marked **TO FILL**. Search this file for `TO FILL` to find all of them.

## Group information

### Section number: 2
### Group number: 6

### Team members

| Full name | AUS ID | Part of the project |
|---|---|---|
| Daniel Zakhari | b00104107 | Robot car, motor driver, steering servo, ultrasonic sensor, obstacle stop |
| Hamad Siddiqi | b00101467 | Wireless link (nRF24L01 / XBee) and the connection-loss stop |
| Asfa Ahmad | g00101137 | Glove controller, MPU6050, gesture thresholds |

## Project Description

Jarvis Car is a small robot car that you drive by tilting your hand. There is no joystick and no buttons. You wear a glove, tilt your hand forward, back, left or right, and the car follows. Hold your hand level and it stops.

**What it is.** The system has two parts, and each is built around an STM32 NUCLEO-L476RG board running FreeRTOS:

- **The glove (controller).** An MPU6050 motion sensor sits on the back of the hand. The glove board reads it 50 times per second, works out how far the hand is tilted, and turns that into one of five commands: FORWARD, BACKWARD, LEFT, RIGHT or STOP.
- **The car (robot).** The second board receives each command over a wireless link. It drives the rear wheels through an L298N motor driver and steers the front wheels with a servo, the way a normal car steers. It does not spin on the spot like a tank.

**How it works.** The glove sends its command as soon as it changes. It also repeats the command every 50 ms as a heartbeat. The car obeys the latest command, but it keeps itself safe on its own:

- **Connection loss.** If no valid command arrives for 300 ms (for example, the glove is switched off or goes out of range), the car stops and straightens its wheels.
- **Obstacles.** An HC-SR04 ultrasonic sensor on the front checks the distance every 60 ms. If something is closer than 40 cm, the car refuses to move forward, whether straight or turning. Reversing is still allowed, so you can back away. The block lifts once the path is clear beyond 50 cm.
- **Software freeze.** An independent watchdog resets the car's board if any of its tasks hangs. After the reset the motor is off and the wheels are straight.

**The wireless link.** The final demo and video use XBee radios. The firmware supports two links, chosen at build time with `LINK_USE_XBEE` in both `app_config.h` files:

- **XBee Series 1 radios** in transparent mode over USART1 at 9600 baud. Each command travels in a 5-byte frame with a start byte and a CRC-8 check. This is the link used in the final demo (`LINK_USE_XBEE = 1`).
- **nRF24L01 radios** over SPI2, with hardware CRC and automatic acknowledgements. This was the original design, and the code for it is still in place (`LINK_USE_XBEE = 0`).

**Who it is for.** The project shows how a real-time embedded system can turn natural body movement into safe control of a machine. Possible users are:

- people who find joysticks or small buttons hard to use;
- operators who need to control a vehicle while keeping their eyes on it;
- students learning embedded systems, as a hands-on example of FreeRTOS, sensors, wireless links and fail-safe design.

## System Diagram

> [!IMPORTANT]
> **TO FILL:** Add the CirkitDesigner (or Wokwi) wiring diagrams for the glove and the car. Save them in `docs/images/` and uncomment the two lines below.
>
> Some older diagrams and hardware guides still show SPI2 on PC2/PC3 and the MPU6050 on PB6/PB7. The wiring tables below are the current pins, so check the diagrams against them.

<!-- ![Glove wiring diagram](docs/images/glove-diagram.png) -->
<!-- ![Car wiring diagram](docs/images/car-diagram.png) -->

**Block diagram**

![Block diagram: the glove and the car, linked only by the radio](docs/images/block-diagram.png)

### Wiring

**Glove**

| Part | Signal | STM32 pin |
|---|---|---|
| MPU6050 | SCL / SDA | PB8 / PB9 (I2C1, 100 kHz; Arduino D15/D14; the breakout's own pull-ups) |
| XBee | DIN / DOUT | PA9 (USART1 TX) / PA10 (USART1 RX) |
| nRF24L01 (alternative link) | SCK / MISO / MOSI, CSN / CE / IRQ | PB13 / PB14 / PB15 (SPI2), PB12 / PA8 / PB10 |
| Link LED | — | PC8 |
| Debug UART | TX / RX | PA2 / PA3 (USART2, 115200 8N1, ST-LINK virtual COM port) |

**Car**

| Part | Signal | STM32 pin |
|---|---|---|
| L298N (channel A) | ENA / IN1 / IN2 | PA6 (TIM3 CH1) / PC0 / PC1 |
| Steering servo (MG996R) | signal | PB6 (TIM4 CH1), 5 V power through the breadboard |
| HC-SR04 | TRIG / ECHO | PA1 / PA0 (TIM2 CH1, through a 10 kΩ / 10 kΩ divider) |
| XBee (receive only) | DOUT | PA10 (USART1 RX) |
| nRF24L01 (alternative link) | SCK / MISO / MOSI, CSN / CE / IRQ | PB13 / PB14 / PB15 (SPI2), PB12 / PA8 / PB10 |
| Link LED / obstacle LED | — | PC8 / PC6 |
| Scope timing probe | — | PA7 |
| Debug UART | TX / RX | PA2 / PA3 (USART2, 115200 8N1) |

**Power**

- **Nucleo boards and other components.** Each Nucleo board runs from a 5 V power bank plugged into the board. The board then powers every other component on its side through a breadboard. The car's DC motor is the exception.
- **Motor.** The rear DC motor has its own supply of 4 × AA batteries, connected through a rocker switch and the L298N.
- **Voltages.** The MPU6050 runs on 3.3 V and the HC-SR04 on 5 V. The nRF24L01 (alternative link) also runs on 3.3 V.
- **Ground.** All grounds are connected together.

### Timer settings

All timers run from the 80 MHz system clock: f = 80 MHz / ((PSC + 1) · (ARR + 1)).

| Timer | Use | PSC | ARR | Result |
|---|---|---|---|---|
| TIM3 CH1 | Motor speed (L298N ENA) | 79 | 999 | 1 kHz PWM, duty = CCR / 1000 |
| TIM4 CH1 | Steering servo | 79 | 19999 | 50 Hz, 1 µs per count. Centre 1860 µs (measured while calibrating the steering), left 1560 µs, right 2160 µs |
| TIM2 CH1 | HC-SR04 echo capture | 79 | 0xFFFFFFFF | 1 MHz, 32-bit, captures both edges. Distance (cm) = echo time (µs) / 58 |

## How it works

### End-to-end flow

![End-to-end flow from a hand tilt on the glove to motion on the car](docs/images/flow-diagram.png)

If both axes pass 25°, the larger tilt wins. If the glove gets no sensor readings for 60 ms (for example, the sensor comes loose), it sends STOP on its own. On the car, `Motor_Task` runs the checks on the right every time a command arrives, and at least every 50 ms when none does.

### Car state diagram

![Car state diagram: Stopped, Driving, Reversing, ObstacleHold and LinkLost](docs/images/state-diagram.png)

| State | Motor | Servo | Car LEDs |
|---|---|---|---|
| Stopped | off | centre | link LED on |
| Driving | forward (FORWARD, LEFT, RIGHT) | centre, left or right | link LED on |
| Reversing | backward | centre | link LED on; obstacle LED on if something is close |
| ObstacleHold | off | centre | obstacle LED on |
| LinkLost | off | centre | link LED off |

In LinkLost the worst-case time to stop is 300 ms plus one 50 ms Motor_Task check, so 350 ms. If any car task hangs, the watchdog resets the board within about 500 ms and the car starts again in Stopped.

## Project Impact

Honestly, the main point of Jarvis Car is that it's fun: driving a car by tilting your hand is a great way to play with a robot. It's also a more intuitive way to steer, especially for people with limited mobility, and the same kind of control could drive robots in places too dangerous for people.

- **It's fun.** There is nothing to learn. You put on the glove, tilt your hand and the car follows, so anyone can pick it up straight away.
- **It's easier on the hand.** A joystick needs force to push and a steady base to push against. The glove needs only a tilt of the hand, with no grip and no fine finger control. The same idea could steer a powered wheelchair, a mobility scooter or an assistive robot arm for people who find a joystick hard to use.
- **Remote operation in hazardous places.** Inspection robots in mines, pipes, disaster sites or bomb disposal are driven from a distance. Gesture control lets the operator keep their eyes on the robot instead of on a controller.

The engineering behind it also carries over to real systems:

- **Safety that does not depend on the operator.** The car stops on its own when the link drops, when an obstacle is close, or when its software freezes. Industrial robots, drones and driver-assistance systems use the same fail-safe ideas: heartbeats, emergency stops and watchdogs.
- **Timing designed in from the start.** Every task has a deadline, priorities follow deadline-monotonic order, and the design is checked with utilisation and response-time analysis, which is how safety-critical embedded systems are engineered.
- **Education.** The project brings together sensors, filtering, PWM, input capture, wireless communication and FreeRTOS in one system that people can try with their own hand.

## FreeRTOS Implementation

Both boards run FreeRTOS through the CMSIS-RTOS v2 interface, set up in STM32CubeIDE. Settings: 80 MHz system clock, 1000 Hz tick (1 tick = 1 ms), preemption on, 20000-byte heap, 512-word stack per task, stack overflow check 2. Every task, queue, semaphore, mutex and event-flags object is created in the `.ioc` file.

Priorities follow **deadline-monotonic** order: the shorter the deadline, the higher the priority. The `defaultTask` that CubeMX generates is kept but parked: it blocks forever and does no work.

### Tasks

**C** is the worst-case execution time.

> [!NOTE]
> All timing values in this section are design estimates, worked out from the code and the peripheral speeds. We did not measure them on the boards. The firmware has the hooks for it (the PA7 probe pin and the deadline-miss counters), but we never ran those measurements.

**Glove**

| Task | Priority | What it does | Type and period (T) | Deadline (D) | C (estimate) |
|---|---|---|---|---|---|
| `Send_Task` | `osPriorityHigh` | Sends a new command as soon as it arrives from `cmdQueue`, and resends the current command every 50 ms as a heartbeat. Sets the TX OK / TX FAIL event. In XBee mode it also switches the radio to broadcast at boot. | Sporadic, at least 40 ms apart (heartbeat every 50 ms) | 8 ms with XBee (5 ms with nRF24L01) | ≈ 5.2 ms with XBee (blocking UART send of a 5-byte frame at 9600 baud); ≈ 0.1 ms with nRF24L01 |
| `Sensor_Task` | `osPriorityAboveNormal` | Reads the MPU6050 over I2C, computes pitch and roll, subtracts the start-up bias, applies the EWMA filter and puts the angles in `angleQueue`. A failed read is skipped. | Periodic, 20 ms (`osDelayUntil`) | 20 ms | ≈ 1 ms (at most 2 ms when the I2C bus fails) |
| `Gesture_Task` | `osPriorityNormal` | Classifies each reading into a command, debounces it (2 matching readings) and posts changes to `cmdQueue`. Posts STOP if no reading arrives for 60 ms. | Sporadic, on each reading (20 ms) | 20 ms | ≈ 0.1 ms |
| `LED_Task` | `osPriorityLow` | Shows the link state: LED on while sends succeed, blinking while they fail. | Periodic, 100 ms | 100 ms | ≈ 0.05 ms |

**Car**

| Task | Priority | What it does | Type and period (T) | Deadline (D) | C (estimate) |
|---|---|---|---|---|---|
| `Receive_Task` | `osPriorityHigh` | Wakes on the radio interrupt, decodes the received frames, checks each packet and puts valid commands in `rxCmdQueue`. It wakes at least every 100 ms to check in with the watchdog. | Sporadic, at least 40 ms apart | 5 ms | ≈ 0.3 ms |
| `Motor_Task` | `osPriorityAboveNormal` | The only task that drives the motor and the servo. It applies the latest command, blocks forward moves while there is an obstacle, stops after 300 ms without a command, and refreshes the watchdog only when every other task has checked in. | Sporadic, plus a check every 50 ms | 50 ms | ≈ 0.2 ms |
| `Distance_Task` | `osPriorityNormal` | Triggers the HC-SR04, waits for the echo semaphore (at most 40 ms), converts the echo to cm, and sets the obstacle flag below 40 cm or clears it above 50 cm. | Periodic, 60 ms (`osDelayUntil`) | 60 ms | ≈ 0.1 ms (plus up to 40 ms blocked, waiting for the echo) |
| `LED_Task` | `osPriorityLow` | Turns on the link LED while commands arrive, and the obstacle LED while something is too close. In debug builds it also prints the deadline-miss counters. | Periodic, 100 ms | 100 ms | ≈ 0.05 ms |

**Timing requirements**

| Requirement | Target | How it is met (estimated worst case) |
|---|---|---|
| Read the sensor | every 20 ms | `Sensor_Task`, periodic with `osDelayUntil` |
| Hand gesture → car moving | < 100 ms | Worst case ≈ 70 ms: 20 ms to the next reading + 40 ms for two matching readings + ≈ 5 ms to send + ≈ 5 ms to receive and update the outputs |
| Stop after the link is lost | ≤ 350 ms | 300 ms timeout, checked every 50 ms |
| Stop for an obstacle | ≈ 110 ms | Next ping ≤ 60 ms + echo ≈ 1 ms + `Motor_Task` check ≤ 50 ms |
| Recover from a software freeze | ≈ 500 ms | Independent watchdog |

**Schedulability.** Each task is modelled as (C, T, D). Utilisation is U = Σ Cᵢ / Tᵢ, and for 4 tasks the Liu & Layland bound is 4(2^(1/4) − 1) ≈ 0.757. Some deadlines are shorter than their periods, so the exact check is response-time analysis:

Rᵢ = Cᵢ + Bᵢ + Σ ⌈Rᵢ / Tⱼ⌉ · Cⱼ (over the higher-priority tasks j), and it must give Rᵢ ≤ Dᵢ.

With the estimated C values, U ≈ 0.19 on the glove (XBee build) and U ≈ 0.02 on the car, both far below 0.757. Every task also counts its own deadline misses at run time, so a missed deadline would show up instead of staying hidden.

### Task Communication and Synchronization

![Tasks, queues, semaphores and event flags on the glove and the car](docs/images/task-communication.png)

**Glove**

| Object | Type | Between | Purpose |
|---|---|---|---|
| `angleQueue` | Message queue, 5 × `Angles_t` (pitch and roll in centi-degrees) | `Sensor_Task` → `Gesture_Task` | Passes each filtered reading. The sensor puts with timeout 0, so it never blocks. `Gesture_Task` waits at most 60 ms, then treats it as "no data" and sends STOP. |
| `cmdQueue` | Message queue, 5 × `uint8_t` | `Gesture_Task` → `Send_Task` | Passes each new command. `Send_Task` waits 50 ms, and the timeout is its heartbeat. |
| `linkEvents` | Event flags: `TX_OK_EVENT`, `TX_FAIL_EVENT` | `Send_Task` → `LED_Task` | Result of the last send, shown on the LED. |
| `txSemaphore` | Binary semaphore, starts at 0 | nRF24L01 IRQ (EXTI) → `Send_Task` | nRF24L01 link only: `Send_Task` sleeps until the radio reports sent or failed, instead of polling. |
| `uartMutex` | Mutex (priority inheritance) | Any task that prints | Keeps debug lines on USART2 from mixing. Each locked section is a single transmit, and the radio task never prints. |

**Car**

| Object | Type | Between | Purpose |
|---|---|---|---|
| `rfSemaphore` | Binary semaphore, starts at 0 | Radio interrupt → `Receive_Task` | With XBee, the USART1 receive interrupt puts each byte in a 64-byte ring buffer and releases the semaphore. With the nRF24L01, the IRQ pin interrupt releases it. Either way the interrupt only signals, and `Receive_Task` does the work. |
| XBee ring buffer | 64-byte single-producer, single-consumer ring (no lock) | USART1 ISR → `Receive_Task` | Holds received bytes until `Receive_Task` decodes them. The ISR writes only the head and the task writes only the tail, so no lock is needed. |
| `rxCmdQueue` | Message queue, 5 × `uint8_t` | `Receive_Task` → `Motor_Task` | Passes each valid command. `Motor_Task` waits at most 50 ms, then runs its timeout and obstacle checks anyway. |
| `echoSemaphore` | Binary semaphore, starts at 0 | TIM2 input-capture ISR → `Distance_Task` | Released as soon as the echo pulse ends, so the distance is updated about 1 ms after a near echo instead of after a fixed 40 ms wait. |
| `robotEvents` | Event flags: `OBSTACLE_EVENT`, `CONNECTION_LOST_EVENT`, plus watchdog check-in bits `ALIVE_RECEIVE`, `ALIVE_DISTANCE`, `ALIVE_LED` | Several tasks | `Distance_Task` sets or clears OBSTACLE, and `Motor_Task` sets or clears CONNECTION_LOST; `LED_Task` reads both. Each task sets its ALIVE bit once per loop, and `Motor_Task` refreshes the watchdog only when all three are set, then clears them. |
| `uartMutex` | Mutex (priority inheritance) | Any task that prints | Same as on the glove. |

`Motor_Task` is the only task that writes to the motor pins, the PWM channels and the watchdog, so these need no mutex. The echo timing values shared between the TIM2 interrupt and `Distance_Task` are `volatile` counters with exactly one writer each.

## System Photo

**The glove and the car together.** The glove is a NUCLEO-L476RG strapped to the back of the hand, with the MPU6050 and the XBee on top. The car carries the second Nucleo, the L298N driver, the steering servo, the HC-SR04 and the 4 × AA motor pack.

![The glove and the car side by side, and a USB power bank](docs/images/glove-and-car.jpg)

| The glove | The car |
|---|---|
| ![The glove: NUCLEO-L476RG, MPU6050 and XBee on a hand strap](docs/images/glove.jpg) | ![The car: servo-steered chassis with the Nucleo, L298N, HC-SR04 and AA pack](docs/images/car.jpg) |

**In action.** Tilting the hand drives and steers the car.

| Driving in the lab | Steering with the glove |
|---|---|
| ![Driving the car from the glove in the lab](docs/images/in-action.jpg) | ![The glove pointed at the car, ready to drive](docs/images/driving-the-car.jpg) |

## Screenshots

Not required: this is a physical project, so see [System Photo](#system-photo).

## Video

> [!IMPORTANT]
> **TO FILL:** Add the video link (YouTube or uploaded file) with a short description. The video should show each feature:
> - the 3 s start-up calibration;
> - driving forward, backward, left and right, and stopping with a level hand;
> - the obstacle stop, with reversing still allowed;
> - the connection-loss stop when the glove is switched off.

<!-- [![Jarvis Car demo](https://img.youtube.com/vi/VIDEO_ID/0.jpg)](https://www.youtube.com/watch?v=VIDEO_ID) -->

---

## Repository structure and building

```
jarvis-car/      STM32CubeIDE project for the car
jarvis-glove/    STM32CubeIDE project for the glove
tests/host/      unit tests for the decision logic, run on a PC
docs/images/     diagrams and photos for this README (SVG sources in docs/images/src/)
```

In each project, CubeMX generates the peripheral set-up from the `.ioc` file. Our own code is in `Core/Src` and `Core/Inc`. Every tunable number (periods, thresholds, servo pulses) is a named constant in `Core/Inc/app_config.h`. `protocol.h`, `link_frame.c/.h` and `nrf24.c/.h` are identical on both boards, so the two sides always agree on the packet format and radio settings.

1. Open both projects in STM32CubeIDE, build them and flash each board.
2. Run the PC unit tests (drive rules, distance conversion, packet checks, frame decoding, gesture classification):

   ```
   sh tests/host/run_tests.sh
   ```

3. To test each part on its own, `robot_bringup.c` and `glove_bringup.c` contain step-by-step UART tests (servo centre, motor, distance sensor, radio, I2C scan, angles), each selected with `BRINGUP_STEP`.

Build switches in `app_config.h`:

- `LINK_USE_XBEE`: XBee (1) or nRF24L01 (0). It must be the same on both boards.
- `DEBUG_PRINT`: 0 turns off UART messages, for timing runs.
- `DEBUG_STATS`: 1 turns on FreeRTOS run-time statistics.
- `DEBUG_ANGLES` (glove only): prints the angles while tuning. Set it to 0 for the demo.
