<div align="center">

# Motion Control Robot

**An Arduino robot that drives straight, stops on a timer, and dodges a box**

![Arduino](https://img.shields.io/badge/Arduino-Uno-00979D?logo=arduino&logoColor=white)
![Language](https://img.shields.io/badge/Language-C%2B%2B%20(Arduino)-blue)
![Module](https://img.shields.io/badge/Module-PDE4446-orange)
![Status](https://img.shields.io/badge/Status-Complete-brightgreen)

*PDE4446 Motion Control, Coursework 1, MDX*

<img src="Design%20Files/banner.gif" alt="PDE4446 Motion Control and Sensing, Robot Coursework: the finished robot with its components" width="100%">

Photo: [Final bot pic 2](Photos/Final%20bot%20pic%202.jpg)

</div>

## Team

| Name | MISIS No. |
| --- | --- |
| Griffith Arambhan | M01144663 |
| Asbin Dony | M01155024 |

---

## Contents

1. [The task](#the-task)
2. [The test object](#the-test-object)
3. [What the robot does](#what-the-robot-does)
4. [System design](#system-design)
5. [How the control works](#how-the-control-works)
6. [Getting started](#getting-started)
7. [Calibration guide](#calibration-guide)
8. [Testing and results](#testing-and-results)
9. [Limitations](#limitations)
10. [Development history](#development-history)
11. [Repository structure](#repository-structure)

<p align="center">
  <img src="Photos/Final%20bot%20pic%202.jpg" alt="The finished robot" width="600"><br>
  <em>The finished robot</em>
</p>

---

## The task

Build a mobile robot with sensors that travels along a defined route and:

- drives in a straight line,
- stops **three times, every three seconds**, waiting **1 second** at each stop,
- detects a randomly placed obstacle (a plastic cone, 130 mm x 130 mm x 165 mm), **reduces speed**, and navigates around it,
- returns to the original path and normal speed,
- shows the current operating mode on an **LED**.

The coursework track is **446.8 cm** long. The fastest robot that meets every requirement earns a bonus.

## The test object

The robot was tested against a **box** as the obstacle, as well as the cone. The box measures **10 x 10 x 12 cm** (width x depth x height), and it was tested both upright and tilted.

<img src="Photos/Box.jpg" alt="The test box, 10 x 10 x 12 cm" width="400">

Photo: [Box](Photos/Box.jpg)

## What the robot does

| Mode | RGB LED | LCD message | Buzzer |
| --- | --- | --- | --- |
| Waiting to start | Red | Hello MDX / PDE4446 CW 1, then "Lets go yeah!!!" | One beep |
| Normal driving | Green | Driving Straight | Silent |
| Slowing down (object within 60 cm) | Blue | Slowing Down / Object ahead | Silent |
| Planned stop (1 s), after a smooth slow-down | Red | Stopped / Stop n of 3 | Silent |
| Finished (end of the track) | Red | Finished | Silent |
| Dodging the obstacle | Blinking red and yellow | Turning right, Moving away, Curving left, Passing object, Returning to the line, Curving right | Reversing-style beeps |

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Waiting: power on
    Waiting --> Driving: welcome ends
    Driving --> Stopped: 3 s timer
    Stopped --> Driving: after 1 s
    Driving --> Slowing: under 60 cm
    Driving --> Finished: finish time
    Slowing --> Driving: clear
    Slowing --> Dodging: under 20 cm
    Dodging --> Stopped: 3 s timer
    Stopped --> Dodging: resume move
    Dodging --> Driving: back on line
```

The planned stops happen **wherever the robot is**, including in the middle of the obstacle dodge. A stop that interrupts the dodge pauses the current move, waits 1 second, and carries on exactly where it paused.

## System design

### Components

| Part | Role | Why it was chosen |
| --- | --- | --- |
| Arduino Uno | Main controller (the Serial Monitor shows an Arduino UNO) | Two hardware interrupt pins (2 and 3) for the encoders |
| [Pololu Chassis Kit for TI-RSLK MAX](https://www.pololu.com/product/3670) (made by Pololu): TI-RSLK chassis board v1.0, two DC motors, wheels | Platform | Supplied reference chassis. The board carries the motor drivers and the wheel encoder connections |
| Encoder discs with optical sensors, one per wheel | Measure wheel rotation | Counting pulses measures real distance and lets the robot compare the two wheels, so it can drive straight. Timing alone drifts with battery level and floor grip |
| HC-SR04 ultrasonic sensor (front) | Distance to obstacle | Cheap, and a wide enough beam to find a 130 mm cone. Range is far beyond the 60 cm needed |
| TI DRV8838 motor drivers (one per motor, on the Pololu TI-RSLK chassis board) | Drive the two motors | Built into the supplied chassis board. Each is controlled with a PWM, a direction and a sleep pin |
| RGB LED (common anode) | Operating mode | Required by the brief. Colour per mode |
| 1602 LCD with I2C backpack | Mode text | Makes each state readable at the demo |
| Active buzzer (TMB12A05) | Audible alarm | Start beep and a reversing alarm during the dodge |

### The chassis kit

The robot is built on the **Pololu Chassis Kit for TI-RSLK MAX**, made by **Pololu** (the chassis board is the TI-RSLK Chassis Board v1.0). It can be bought here: [Pololu Chassis Kit for TI-RSLK MAX](https://www.pololu.com/product/3670).

<img src="Design%20Files/Kit.png" alt="Pololu Chassis Kit for TI-RSLK MAX" width="450">

Photo: [Kit](Design%20Files/Kit.png)

The Pololu pinout diagram for the board shows where each signal comes out, and was used to choose and check the pins listed in the pin map below.

<img src="Photos/Pololu%20Pinout%20Diagram.png" alt="Pololu pinout diagram" width="700">

Diagram: [Pololu Pinout Diagram](Photos/Pololu%20Pinout%20Diagram.png)

### Pin map

| Pin | Connected to | Pin | Connected to |
| --- | --- | --- | --- |
| D9 | Left motor PWM | D2 | Left encoder (interrupt) |
| D10 | Right motor PWM | D3 | Right encoder (interrupt) |
| D8 | Left motor direction | D12 | Ultrasonic echo |
| D7 | Right motor direction | D13 | Ultrasonic trigger |
| D4 | Left driver sleep | D11 | LED red |
| D5 | Right driver sleep | D6 | LED green |
| A4 (SDA) | LCD data | A0 | LED blue |
| A5 (SCL) | LCD clock | A1 | Buzzer |

### Circuit diagram

Drawn from the pin numbers in the final sketch. Every connection shown is a signal wire to the Arduino.

<img src="Photos/circuit_diagram.png" alt="Circuit diagram of the robot" width="800">

Diagram: [Circuit diagram](Photos/circuit_diagram.png)

**Power.** The kit has a compartment underneath the chassis for the battery pack, which takes 6 x AA batteries. A stable 5 V is supplied to the board, which in turn powers the motors and the other components. The wiring in the diagram above shows signal connections only.

**RGB LED.** The LED is common anode, so its common (positive) leg goes to 5 V and a pin set LOW turns that colour on. Three 220 ohm resistors are used with the LED, one for each colour.

### The finished robot

<img src="Photos/Final%20bot%20pic%202.jpg" alt="Final robot, all hardware integrated" width="450">

Photo: [Final bot pic 2](Photos/Final%20bot%20pic%202.jpg)

All parts are integrated on the chassis: the HC-SR04 on a 3D-printed mount at the front, the LCD and power switch on top of a 3D-printed case that holds the wiring, and the encoders on the motor and wheel assemblies.

### Sensor and control choices

- **Encoders** are used for straight driving, because they measure distance travelled by each wheel directly.
- **The ultrasonic sensor** is used for obstacle detection. Two readings in a row are needed before it acts, which filters single wrong readings.
- **A PID-style correction** compares the left and right wheel counts every 20 ms and adjusts the two motor speeds.
- **No IMU (gyroscope) was used.** The brief needs straight driving and a return to the original path, and the two encoders with error correction already did this well: the robot followed the line almost perfectly and came back from the dodge with a mean deviation of 0.5 cm. An IMU would have added another sensor to wire, read and calibrate, and the extra accuracy was not needed to meet the requirements. It remains a possible improvement (see Limitations).
- **A timed finish stop** ends the run, because counting encoder pulses is not reliable after the dodge (the turns and curves add pulses that are not forward distance). The time is easy to retune for a different track length.
- **Timers based on `millis()`**, not `delay()`, run the LED blinking, the buzzer and the 3-second stop timer, so nothing freezes the robot while it moves.

## How the control works

### Control loop diagram

<img src="Photos/closed_loop_control.png" alt="Closed loop control diagram: the encoders measure left and right pulses, the error is fed to the PID controller, which corrects the motor PWM" width="900">

Diagram: [Closed loop control](Photos/closed_loop_control.png)

The robot drives straight with a closed loop. The wheel encoders measure how far each wheel has turned, the difference between them is the error, and the PID controller adjusts the left and right motor PWM to bring that error back to zero. This repeats every 20 ms.

### 1. Driving straight

Every 20 ms the code reads both encoder counts and calculates `error = left - right`. A positive error means the left wheel is ahead. The correction is:

```
fix = Kp * error + Ki * (sum of past errors) + Kd * (change in error)
left PWM  = speed - trim - fix
right PWM = speed + trim + fix
```

`trim` is a fixed offset that evens out the two motors. After every start or stop, the speed ramps up over 600 ms to avoid wheel slip and veering.

### 2. Planned stops

A timer counts 3 seconds of route time. When it is reached, the robot stops for 1 second (red LED, "Stop n of 3"), then the timer restarts. This happens 3 times, so the stops happen at about 3 s, 7 s and 11 s after the start. The stops depend only on time, not on distance. The timer keeps counting during the obstacle dodge, so a stop can happen at any point on the route.

**Smooth stops.** The robot does not brake suddenly. During the last `stop_slowdown_time` ms before each stop (500 ms by default), its speed falls evenly to zero, so it comes to rest gently. The moments of the stops do not change. This also applies if a stop happens in the middle of the dodge.

### 3. Obstacle detection and speed reduction

| Distance | Behaviour |
| --- | --- |
| Below 60 cm | Slow mode: speed capped at 70, blue LED |
| Below 20 cm | Stop, then start the dodge |

### 4. The dodge

The dodge is a smooth lane change. The robot stops once, turns on the spot, then never stops again until it is back on the line.

```mermaid
flowchart TD
    A[Stop and show Obstacle Detected] --> B[Turn right 45 degrees on the spot]
    B --> C[Straight leg away from the line, 350 pulses]
    C --> D[Curve left 45 degrees]
    D --> E[Straight leg past the cone, 200 pulses]
    E --> F[Curve left 45 degrees]
    F --> G[Straight leg back to the line, 370 pulses]
    G --> H[Curve right 45 degrees]
    H --> I[Ramp up to full speed, LED green]
```

Angles are converted to encoder pulses with two calibration numbers: 2.0 pulses per degree for the turn on the spot, and 4.0 for the curves. Curves keep the inner wheel at 10% of the outer wheel's distance (`arc_ratio = 0.10`).

### 5. Stopping at the finish line

So that nobody has to pick the robot up at the end of the track, it stops by itself. A run clock starts when the robot starts moving and keeps counting through the three stops and the dodge. When it reaches `finish_time`, the robot has slowed smoothly over the last `finish_slowdown_time` ms (500 ms by default), stopped, shown "Finished" with the red LED, and switched its motor drivers off. If the time arrives in the middle of the dodge, it still stops.

The finish is **timed, not measured**. On the 360 cm test track, `finish_time` was set from the measured full-run time of about 17 s, then adjusted by trial. A bigger value makes the robot stop further along the track and a smaller one makes it stop sooner. It must be set again for a different track length.

## Getting started

### Requirements

- Arduino IDE
- The **LiquidCrystal I2C** library (Arduino IDE: Sketch > Include Library > Manage Libraries)
- The robot wired as in the pin map above

### Run it

1. Clone or download this repository.
2. Open the final sketch in the Arduino IDE: [`Final Code/timed_finish`](https://github.com/griffith-ops/Motion-Control-Robo-Project/tree/main/Final%20Code/timed_finish) (the file `timed_finish.ino`).
3. Select your board and port, then click **Upload**.
4. Put the robot on the start line and switch it on. The LCD shows the welcome message for about 3 seconds, then the robot drives.
5. Open the Serial Monitor at **115200 baud**. It first prints a table of the first 75 control steps (time, left and right counts, error, left and right PWM) as comma separated values, then one status line every 250 ms.

If the LCD stays blank, change the I2C address from `0x27` to `0x3F`. If the LED colours are reversed, swap `led_on` and `led_off`. If the buzzer is silent when it should sound, swap `buzzer_on` and `buzzer_off`.

## Calibration guide

All tuning values are at the top of the sketch.

| Goal | Change |
| --- | --- |
| Faster or slower straight driving | `full_speed`, then adjust `trim` (it changes with speed) |
| Robot drifts to one side | `trim` |
| Slow down earlier or later | `slow_distance`, `slow_speed` |
| Gentler or sharper slow-down before each stop | `stop_slowdown_time` (bigger is gentler) |
| Robot stops too early or too late at the finish | `finish_time` (bigger stops further along the track, smaller stops sooner) |
| Gentler or sharper braking at the finish | `finish_slowdown_time` (bigger is gentler) |
| Stop closer to or further from the cone | `obstacle_distance` |
| Turns too big or too small | `pivot_pulses_per_degree` and `arc_pulses_per_degree` (keep the second twice the first) |
| Dodge ends left or right of the line | `diagonal_back_pulses` (longer ends further left) |
| Tighter or wider curves | `arc_ratio` (smaller is tighter) |
| Dodge too short to clear the cone | `pass_pulses` |

## Testing and results

### Test track

The track is two parallel straight lines, one for each wheel. They were marked with a **self-levelling laser level**, so they are straight and parallel, and red insulation tape was stuck along the laser lines. Each wheel follows its own tape line, so any drift is easy to see. The home test track is **360 cm** long.

<img src="Photos/Test%20Track%20with%20red%20tape%20and%20laser%20leveler.jpg" alt="Test track: two red tape lines laid out with a laser level" width="400">

Photo: [Test Track with red tape and laser leveler](Photos/Test%20Track%20with%20red%20tape%20and%20laser%20leveler.jpg)

### Evidence from the tests

**1. Encoder pulses (initial testing).** Each line is one short interval: the pulses counted by the left and right wheel, and the PWM sent to each motor. The left wheel counted about 77 to 80 pulses in an interval while the right counted about 75 to 78, so the left was usually 1 to 3 pulses ahead. The motor PWM values stayed within 119 to 121, so only a very small difference between the two motors was needed to keep the wheels together.

<img src="Photos/Encoder%20pulses.png" alt="Serial Monitor showing left and right pulses per interval with the left and right PWM" width="650">

Photo: [Encoder pulses](Photos/Encoder%20pulses.png)

**2. After adding the correction.** The Serial Monitor shows the left and right counts, the error (left minus right) and the PWM sent to each motor to cancel it. With counts at about 26,500 on each wheel the error stayed between 0 and 2 pulses, and the PWM values shifted by a few steps either side to hold it there. (This log is from an earlier version of the sketch, which printed `err:` instead of `error:`.)

<img src="Photos/Serial%20monitor_encoder%20pulses%20and%20error.png" alt="Serial Monitor with left, right, error and PWM" width="650">

Screenshot: [Serial monitor_encoder pulses and error](Photos/Serial%20monitor_encoder%20pulses%20and%20error.png)

**3. The error fix in the code.** The correction combines the three terms and is then limited, and the sum of past errors is kept between -200 and 200 so it cannot grow without limit:

<img src="Photos/Error%20fix%20in%20code.png" alt="The PID correction lines in the sketch" width="550">

Screenshot: [Error fix in code](Photos/Error%20fix%20in%20code.png)

### Test videos

The videos are hosted on Google Drive (click a name to watch). Make sure each Drive link is set to "Anyone with the link can view".

| Video | What it shows |
| --- | --- |
| [Initial component setup on breadboard](https://drive.google.com/file/d/1SgtsfTxVMq9ia4q-kLrMjm9J2QuNMeD1/view?usp=drive_link) | Every component tested on a breadboard before the real rig was built |
| [Initial Run](https://drive.google.com/file/d/1MAqWBOAzTX9HmGL4wpJoJIAXMO1AiFos/view?usp=drive_link) | One of the first runs, before the 3D-printed parts and proper mounting |
| [LCD display with status](https://drive.google.com/file/d/1Vy6zEga6GmnaFKvMfnLMVSb5IEgA0H9s/view?usp=drive_link) | The LCD showing the course name, the start, the stops, the turning and the obstacle avoidance |
| [Run with obstacle upright](https://drive.google.com/file/d/1UjWNcOYzJZ8llFkUoBQR5Mnwxmcs4fAc/view?usp=drive_link) | The final test run with a mock cone of similar size to the coursework cone, standing upright |
| [Run with obstacle in tilted](https://drive.google.com/file/d/1UYXlWtGiBjKNZo7_CpFvnOutC8_5DXOk/view?usp=drive_link) | The final test run at home with the mock cone tilted |

### Results table

Results from the final rig. Straight-line driving and the dodge can be seen in the test videos above.

| Test | What was checked | Result |
| --- | --- | --- |
| Straight line | Following the line over the track | Followed the line almost perfectly with the error correction on (see the videos). The sideways drift was not measured in cm |
| Stops | When the stops happen | A stop each time the stop timer reaches 3 s, 7 s and 11 s after the start. The stops depend only on time, not on distance |
| Stop duration | Time stopped | 1 s, three times, then the robot carries on until the finish |
| Obstacle detection | The robot detects the object and slows down. Tested with the cone and with a box of 10 x 10 x 12 cm, each upright and tilted | Yes. It detected the object and slowed down in every case |
| Dodge | Avoids the object and returns to the line | Avoided the object well and returned to the line with a mean deviation of 0.5 cm |
| Mode LEDs | Correct colour in every mode | Yes, correct in every mode |
| Full run | Completes the track and all requirements | Yes. On the 360 cm test track the full run, including the 3 stops and the obstacle dodge, took 17 s, and the robot stopped at the end by itself. The time over the 446.8 cm coursework track was not recorded |

Photos of the tests are in [`Photos`](Photos). The videos are linked in the table above.

### Discussion

The connections to the different hardware and components went well. The encoder data shows that one motor turns more than the other when there is no feedback, so the robot drifts to one side (in the logs the left wheel counts more pulses than the right). Adding error correction from the encoders, with three tuning constants (Kp, Ki, Kd) and a trim offset, made the robot follow the line almost perfectly, as seen in the videos. We first considered adding an IMU to help the robot get back onto the line after the dodge, but the encoder correction turned out to be enough.

## Limitations

- **The dodge is a fixed path.** It is measured in encoder pulses and the sensor is not used during it. It works for a cone of the expected size with free space on the right, but it cannot adapt to a different obstacle.
- **Stop positions depend on time, not distance.** A stop period that contains the dodge covers less ground, so the three stops are not always evenly spaced.
- **The finish stop is timed, not measured.** The stopping point depends on battery level and grip, and the time has to be set again for a different track length (the test track was 360 cm and the coursework track is 446.8 cm). It also assumes the robot dodges one obstacle during the run.
- **Calibration depends on conditions.** Battery charge, floor surface and wheel slip change the best values for `trim` and the pulse counts, so they need re-checking before a run.
- **Narrow sensor beam.** The ultrasonic sensor can miss a thin or angled object, or read it wrongly. Two readings in a row reduce, but do not remove, this.
- **Only the first obstacle is dodged** and only to the right.

Possible improvements: a gyroscope (for example an MPU6050 on the same I2C bus) for accurate heading, a side-facing ultrasonic sensor to adapt the pass distance, and a distance-based finish (for example a marker or wall at the end of the track) instead of a timer.

## Development history

The code was built step by step on the robot. The [`Iterations`](Iterations) folder holds **every version that was run on the robot**, including the first attempt. Components were added **gradually, one feature at a time** (straight driving, then obstacle detection, then stops, then the LED, LCD and buzzer) instead of adding everything in one go. That way each new part could be tested on its own, and the versions could be compared to find which code worked best. The history was uploaded to GitHub on 13 December 2026, so earlier work appears in the commits as a single upload.

| Date | Milestone |
| --- | --- |
| 8 Nov 2026 | First attempt, basic motor control |
| 15 Nov 2026 | Straight driving with encoders, startup veer fixed |
| 15 Nov 2026 | Obstacle detection and first dodge (90 degree turns) |
| 15 Nov 2026 | Planned stops, slow-down zone |
| 21 Nov 2026 | RGB LED modes, LCD messages, buzzer |
| 22 Nov 2026 | `drive_stops_anywhere`: planned stops can happen in the middle of the dodge (earlier version, kept in the repository) |
| 6 Dec 2026 | Smooth dodge with curves, tuned on the track |
| 8 Dec 2026 | Latest test videos recorded |
| 14 Dec 2026 | Smooth slow-down before each stop and a timed finish stop. This is the final code, `timed_finish` |

Test videos were recorded on 8 Nov, 13 Nov, 22 Nov, 23 Nov and 8 Dec 2026.

## Repository structure

```
Motion-Control-Robo-Project/
├── Final Code/              timed_finish, the final sketch (upload this one)
├── Iterations/              Every version run on the bot, built up one component at a time
├── Design Files/            Banner and design files
├── Photos/                  Final robot, test track, circuit diagram, encoder and serial monitor evidence
├── Videos/                  Other videos (the main test videos are linked from Google Drive)
└── README.md
```

## AI assistance

**Declaration:** AI (Claude, by Anthropic) was used as a **supplementary tool** to support our research and to help us find errors and debug the program. The robot was built, wired, tested and tuned by the team, and every change suggested by the AI was checked by running it on the robot before it was kept. The use of AI went through these stages:

| Stage | How AI was used |
| --- | --- |
| 1. Finding errors and debugging | Helped read Serial Monitor output and explain faults such as the robot drifting to one side, the startup veer, and the robot driving in a circle. Also helped find wiring and logic mistakes, for example swapped sleep pins. |
| 2. Tuning and testing | Explained which values to change (speed, `trim`, the PID constants, distances, turn angles, pulses per degree), so the team could tune them on the track and record the results. |
| 3. Documentation | Used AI for initial drafting, refinement, and structuring of the README, circuit diagram, and banner. All photos, videos, test data, dates, and results are the team's own. |

