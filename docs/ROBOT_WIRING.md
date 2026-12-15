# Studica Stack 4WD robot wiring

Device `classroom-01`, profile `studica_stack_4wd`. This drawing combines the
recorded power arrangement, historical hardware observations and the current
ROS 2 profile. A technician still needs to reconcile it with the installed
cables and connector labels before it can be accepted as a complete as-built
electrical drawing.

The last recorded spare-card state is `UNCOMMISSIONED`, with both
the normal runtime and the stationary qualification service inactive.
See the [production handoff](PRODUCTION_HANDOFF.md).

## 1. Power and signal overview

![Stack 4WD recorded wiring diagram](diagrams/stack-4wd-recorded-wiring.png)

```mermaid
flowchart LR
    BAT["12 V nominal battery"]
    MAIN["Main power switch<br/>reported whole-robot cutoff"]
    TITAN["Titan Quad<br/>CAN ID 42 in profile"]
    VMX["VMXPi controller<br/>on Raspberry Pi 4"]
    PC["Instructor / student PC"]
    RF["M0 • right front"]
    RR["M1 • right rear"]
    LF["M2 • left front"]
    REARLEFT["M3 • left rear"]
    PANEL["Local panel<br/>DIO 8–13"]
    LIDAR["YDLIDAR X2"]
    CAM["Orbbec Gemini E"]
    BAT --> MAIN --> TITAN
    TITAN -->|"Accessory power to VMXPi assembly"| VMX
    TITAN <-->|"CANH / CANL"| VMX
    TITAN -->|"Motor power"| RF
    TITAN -->|"Motor power"| RR
    TITAN -->|"Motor power"| LF
    TITAN -->|"Motor power"| REARLEFT
    RF -.->|"Encoder feedback"| TITAN
    RR -.->|"Encoder feedback"| TITAN
    LF -.->|"Encoder feedback"| TITAN
    REARLEFT -.->|"Encoder feedback"| TITAN
    PANEL <-->|"Button inputs / LED outputs"| VMX
    LIDAR ---|"USB"| VMX
    CAM ---|"USB"| VMX
    VMX <-->|"Ethernet or Wi-Fi"| PC
```

The diagram identifies functional connections. Individual connector pin
positions, battery protection and installed fuse values must be recorded from
the physical assembly. The main switch and shared power arrangement follow the
historical [physical training record](PHYSICAL_TRAINING.md#revised-training-scope--2026-09-07).
Studica identifies the Titan accessory output as a power source for VMXPi
assemblies. [Titan Quad documentation](https://docs.wsr.studica.com/en/latest/docs/Titan/titan.html)

## 2. Power distribution

| Item | Recorded arrangement | As-built verification |
|---|---|---|
| Battery | Titan uses a nominal 12 V DC supply | Actual chemistry, capacity, protection and connector to record |
| Main power switch | Operator reported a whole-robot battery cutoff | Trace switch and confirm its independent isolation function |
| Titan power input | Supplied by the robot battery | Record supply wiring, protection, ratings and connector orientation |
| VMXPi assembly power | Reported as supplied by the Titan accessory output | Verify the complete logic-power path, regulation and protection |
| Motor outputs | Titan M0 through M3 | Record physical cables, polarity, fuse labels and installed values |
| E-stop power path | Operator reported DIO8-only wiring | Independent motor-energy isolation remains unverified |

Actual installed power component ratings are pending inspection. Use the
manufacturer's documentation for the identified board and power accessories.

## 3. Titan motor and encoder assignment

Wheel names are relative to the direction of travel when the robot faces
forward. The table is the current configuration in
[`robot_profile.yaml`](../bringup/config/profiles/studica_stack_4wd/robot_profile.yaml).
It should be compared with the physical cable labels.

| Titan port | Wheel | Motor software inversion | Encoder software inversion |
|---|---|---|---|
| M0 | Right front | Yes | No |
| M1 | Right rear | Yes | No |
| M2 | Left front | No | No |
| M3 | Left rear | No | No |

The M2 motor and corresponding feedback connection were physically traced to
the front-left wheel during the September 1, 2026 investigation. The remaining
port-to-wheel assignments are recorded profile values requiring as-built
confirmation. Motor inversion is a software setting; it does not specify
the physical wire polarity. See [motor acceptance evidence](HARDWARE_SAFETY_GATE.md).

The Titan provides quadrature encoder inputs. The motor and associated
encoder are expected to belong to the same physical wheel. Its current
software profile expects 1464 counts per output rotation; that value was
established on earlier firmware 2.0.5. The later reported firmware 2.0.7
needs exact-target verification. [Encoder calibration record](ROBOT_HEALTH_AND_PID.md).

## 4. CAN and local control panel

The VMXPi exchanges drive commands and encoder/controller feedback with
Titan over its CANH/CANL pair. The Titan identity in the Stack profile is
CAN ID 42. Record the actual bus cable, connector labels, termination
arrangement and device identity on inspection.

The local control panel uses VMX HAL channel numbers. The driver directly
uses `VMXChannelIndex` and configures input pull-ups. These logical channel
numbers must be matched to the board's documented physical connector
labels; WPILib logical addressing has a separate mapping.
[VMX connector guide](https://docs.wsr.studica.com/en/latest/docs/VMX/setup.html)
and [WPI channel addressing](https://docs.wsr.studica.com/en/latest/docs/VMX/wpi-channel-addressing.html).

| HAL channel | Panel label | Recorded contact/module | Software interpretation |
|---|---|---|---|
| DIO 8 | Emergency stop status | Normally closed (NC) contact | Grounded while healthy; open signals stop/fault |
| DIO 9 | Start | Momentary normally open (NO) contact | Active low |
| DIO 10 | Reset | Momentary NO contact | Active low |
| DIO 11 | Stop | Momentary NC contact | Grounded while healthy; open clears authorization |
| DIO 12 | Start LED | Active-high 5 V LED module | Indicates local software enable |
| DIO 13 | Stop LED | Active-high 5 V LED module | Indicates software gate disabled |

The button circuits were recorded as contacts between their signal channel
and VMX ground. The earlier output acceptance record specifies 5 V LED
modules, with the applicable output-voltage and direction jumpers reviewed
for that installation. Confirm the actual connector bank, jumper positions,
module ratings and ground returns against the installed panel.
The DIO 8–13 panel passed historical input/output checks on September 3,
2026. See the [physical circuit and acceptance record](HARDWARE_SAFETY_GATE.md#physical-circuit-contract).

## 5. Sensors and computers

| Component | Recorded connection | Evidence |
|---|---|---|
| VMXPi and Pi 4 | VMX controller integrated with Raspberry Pi 4 Model B | RT spare-card board record |
| IMU | VMX onboard IMU via the HAL | Stack profile and [IMU checks](HARDWARE.md#imu-data-convention-and-physical-checks) |
| LiDAR | YDLIDAR X2 USB device, recorded alias `/dev/ydlidar` | [Physical LiDAR verification](PHYSICAL_LIDAR_VERIFICATION_2026-09-07.md) |
| Camera | Orbbec Gemini E USB camera | [Camera verification](OBSERVER_CAMERA_DEPLOYMENT_2026-09-07.md) |
| PC | Ethernet or Wi-Fi; high-level ROS 2 applications | [Networking guide](NETWORKING.md) |

Record the actual USB socket/hub, auxiliary supply, cable routing and sensor
labels. The physical LiDAR and camera results apply to the earlier
installation; the guarded RT spare still awaits native qualification.

## 6. Motor-power isolation acceptance

### Proposed independent supply architecture

![Proposed independent motor-power isolation diagram](diagrams/motor-power-isolation-proposed.png)

The proposed engineering review uses separate protected power branches after
the whole-robot disconnect. The motor branch provides a secured physical
isolation function and an independent safety-controlled DC motor cutoff.
The logic branch supplies the VMXPi assembly independently of the Titan
accessory output. The whole-robot disconnect remains available to isolate
the entire assembly.

The block diagram describes functions and connections for design review.
Component selection, DC switching capability, fault and inrush ratings,
fuse coordination, conductor ratings, terminal assignments, return paths
and the detailed safety circuit require an electrical design for the
actual hardware. A safety-controlled stop and secured electrical isolation
are distinct functions. The latter must prevent unexpected re-energization
throughout stationary qualification.

| Connection or function | Proposed review requirement |
|---|---|
| Battery and main protection | Existing whole-robot supply and disconnect, with verified protective devices |
| Motor branch | Protected Titan supply with a secured isolation function and independently controlled motor-power interruption |
| Logic branch | Protected supply compatible with the installed VMXPi board power input and total Pi/sensor load |
| Existing Titan accessory feed | Retired as the logic supply in the proposed architecture; assess all other power paths and prevent unintended parallel feeds |
| E-stop primary contacts | Independent safety circuit for the motor cutoff, including reviewed reset and feedback behavior |
| E-stop auxiliary contact | Recorded DIO 8 feedback remains available to the VMXPi |
| Motor and encoder cables | Retain the documented M0–M3 channel pairing; verify actual encoder pinouts, supply and return |
| CAN, USB and auxiliary power | Review return and backfeed paths, bus behavior when Titan is unpowered, and auxiliary supply limits |

The VMX-pi manufacturer lists a 6–16 V DC board input with a two-pin JST-VH
connector and onboard voltage regulation for the Raspberry Pi. The Titan
Quad power input is documented for a nominal 12 V battery. Verify the
actual board revision and manufacturer-specified adapter before selecting
the logic supply. The proposed supply terminates at the reviewed VMXPi
assembly power input. The Raspberry Pi's own supply is handled by its
specified regulation path.
[VMX-pi electrical specifications](https://pdocs.kauailabs.com/vmx-pi/intro/technical-specifications/)
· [Titan Quad specifications](https://docs.wsr.studica.com/en/latest/docs/Titan/titan.html).

### Required stationary evidence

The recorded E-stop opens a VMX input. The independent hardware motor-power
isolation path remains unresolved. A DIO state, status LED, ROS diagnostic
or stationary wheel observation cannot establish that the motor supply is
electrically isolated.

For the planned stationary qualification, a qualified technician must
identify and verify a physical means of isolating all motor-energy paths
while keeping VMXPi logic powered. The existing shared Titan/VMXPi power
arrangement must be considered explicitly. The stop and isolation design,
electrical measurements and secured test configuration require independent
review before any stationary run permit is issued.

Use the [native qualification guide](NATIVE_QUALIFICATION.md) for the
acceptance process. The physical stop under load and Titan watchdog
remain separate production gates.

## 7. As-built completion record

With the equipment safely isolated, the technician should record:

| Required evidence | Record |
|---|---|
| Date, device ID, technician and independent reviewer | Pending |
| Battery model, protection, switch and wiring ratings | Pending |
| Photos of Titan power, CAN, motor and encoder connectors | Pending |
| VMXPi connector labels, DIO panel and jumper positions | Pending |
| Motor and encoder cable identity at all four wheels | Pending |
| LiDAR and camera USB routing and auxiliary supplies | Pending |
| Actual independent motor-power isolation arrangement | Pending |
| Measurement record and independent acceptance decision | Pending |

Retain the completed drawing, cable labels and signed measurement record
with the exact-artifact qualification evidence. This document records the
available engineering evidence and has not been validated by a fresh
physical inspection.
