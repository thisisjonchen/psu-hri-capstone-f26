# PALS: Paired Aerial Lift System

> *PALS is a joint project of Penn State University (PSU) and Honda Research
Institute (HRI). Two Duckiedrone DD24 quadcopters fly autonomously, carrying
a payload that hangs from a cable between them.*

[![Watch Meet PALS on YouTube — two drones share a cable to move a payload from the pickup zone to the drop-off zone](diagrams/system-concept.png)](https://www.youtube.com/watch?v=oKGxCKke3GU "Watch Meet PALS on YouTube")

<p align="center">
  <a href="https://www.youtube.com/watch?v=oKGxCKke3GU"><img src="https://upload.wikimedia.org/wikipedia/commons/f/fd/YouTube_full-color_icon_%282024%29.svg" width="24" align="texttop" alt="YouTube"> <strong>Meet PALS ↗</strong></a>
</p>

We have 3 core objectives:
- **Autonomous Payload Transport**: Demonstrate coordinated autonomous takeoff, payload lift, point-to-point transport over a predefined route, controlled delivery, and drone landing without human intervention.
- **Inter-Drone Coordination**: Implement communication protocols between drones to enable the exchange of sensor data and mission states. Drones should remain in a stable flight configuration and limit payload motion during transport.
- **Safety and Fault Handling**: Detect predefined abnormal conditions, such as communication loss, unsafe position, or obstructions. Execute a safe response such as holding position, lowering payload, or terminating the mission.

## Documentation

- **Setup** · [DD24 setup](src/README.md) · [Clock synchronization](tools/clock/README.md)
- **Operation** · [Workspace layout](diagrams/hl-diagram.png) · [Solo and paired routines](src/routines/README.md) · [Routine logs](tools/diagnostics/ROUTINE_LOGS.md)
- **Development** · [Flight architecture](src/flight/README.md) · [Recordings and analysis](recordings/README.md) · [Payload testing and training](tools/payload/README.md)

## System design

Two drones identify the payload, pickup zone and drop-off zone, sharing
flight data to follow the route together and keep the payload steady.

![Data flow between the base station, onboard ROS nodes, sensors and flight controller](diagrams/system-design.png)

The diagram shows the overall design. To see which ROS nodes run on each
drone, check the [startup script](src/boot/screen_node.sh) and
[launch files](src/launch/).

## Subsystems

### Onboard ROS package

Both drones run the same ROS package, `pidrone_pkg`, in [`src/`](src/).

| Folder | What it does |
| --- | --- |
| [`src/boot/`](src/boot/) | Starts ROS nodes, Screen sessions and the ROS bridge. |
| [`src/flight/`](src/flight/) | Communicates with the flight controller, controls motion, runs watchdogs and coordinates the drones. |
| [`src/localization/`](src/localization/) | Estimates position and motion using ultra-wideband (UWB) signals, ToF, the inertial measurement unit (IMU) and camera images. |
| [`src/localization/native/`](src/localization/native/) | Runs the same C++ extended Kalman filter (EKF) in flight and during replay. |
| [`src/perception/`](src/perception/) | Detects and maps AprilTags. Checks whether each hook caught the payload. |
| [`src/routines/`](src/routines/) | Defines solo and paired flights, including paired pickup and delivery. |
| [`src/launch/`](src/launch/) | Contains ROS launch files. |
| [`src/msg/`](src/msg/) | Defines ROS messages. |
| [`src/params/`](src/params/) | Stores sensor, flight and coordination settings and the pickup classifier. |

### Laptop tools

| Folder | What it does |
| --- | --- |
| [`tools/dashboard/`](tools/dashboard/) | Runs the web interface, calibrates anchors and relays plans and status between drones. |
| [`tools/diagnostics/`](tools/diagnostics/) | Records telemetry, analyzes logs and replays EKF data offline. |
| [`tools/payload/`](tools/payload/) | Prepares payload images and trains classifiers. |
| [`tools/clock/`](tools/clock/) | Synchronizes both drone clocks with the laptop. |
| [`tools/migration/`](tools/migration/) | Contains the firmware bundle, [patches](tools/migration/README.md) and Wi-Fi startup files. |

You can test the [onboard code](tests/) and the [dashboard](tools/dashboard/tests/) without drones.

## Dashboard

The dashboard shows a shared map and each drone's camera feed, telemetry
and terminal. [Start the dashboard](src/README.md#standard-operation).

![PALS dashboard with both drones’ camera feeds, map positions, telemetry and terminals](diagrams/interface.png)

## Hardware

![PALS hardware diagram](diagrams/hardware-diagram.png)

- Two Duckiedrone DD24 quadcopters
- Raspberry Pi 4 onboard computers
- Onboard cameras and time-of-flight (ToF) sensors
- Ultra wideband (UWB) sensors
- Shared cable and payload mechanism

## Acknowledgments

### PJ1E team

- **Arjun Gupta**, Computer Engineer
- **Aiden Derr**, Computer Engineer
- **Jacob Meert**, Computer Engineer
- **V V Shivkumar**, Computer Scientist
- **Louis Nguyen**, Computer Engineer
- **Jon Chen**, Software Engineer

### Honda Research Institute (sponsor)

- **Brain Coy**, Principal Research Engineer at HRI
- **Rajeev Chhajer**, Chief Engineer / Group Lead at HRI
- **Ryan Lingo**, Applied AI Engineer / Dev Advocate at HRI

### Penn State College of Engineering

- **Kyusun Choi**, Professor and Advisor
