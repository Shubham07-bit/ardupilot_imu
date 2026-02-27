# ardupilot_imu

A ROS package for reading Inertial Measurement Unit (IMU) data from ArduPilot-based vehicles via MAVLink protocol. This node bridges ArduPilot autopilots with the ROS sensor messaging ecosystem.

## Overview

The `ardupilot_imu` package provides a ROS node that:
- Connects to an ArduPilot vehicle via MAVLink (serial, TCP, or UDP)
- Receives IMU data at configurable rates
- Publishes ROS `sensor_msgs/Imu` messages
- Supports flexible timestamp modes (ROS time or message time with offsets)

## Installation

This package is part of a Catkin workspace. To build:

```bash
cd ~/catkin_ws
catkin build ardupilot_imu
```

### Dependencies

- **ROS**: rospy
- **Messages**: sensor_msgs, std_msgs
- **External**: pymavlink

Install pymavlink if not already available:
```bash
pip install pymavlink
```

## Usage

### Running the Node

```bash
roslaunch ardupilot_imu imu.launch
```

### Configuration

Create or modify `config/imu.yaml` with your MAVLink connection settings:

```yaml
mavlink:
  connection: "/dev/ttyUSB0"      # Serial port or TCP/UDP address
  baudrate: 115200                # Baud rate (for serial connections)

imu:
  message_id: 33                  # MAVLink message ID (33 = RAW_IMU, 3 = SCALING)
  rate_hz: 50                      # Requested message rate in Hz

timestamp:
  mode: "ros"                      # "ros" or "mavlink"
  offset_sec: 0.0                 # Time offset in seconds (for sync adjustments)

frame_id: "imu_link"              # ROS frame ID for IMU data
```

### Published Topics

- `/imu/data` - Raw IMU measurements (sensor_msgs/Imu)

## Package Structure

```
ardupilot_imu/
├── scripts/
│   └── ardupilot_imu_node.py    # Main ROS node
├── launch/
│   └── imu.launch                # ROS launch file
├── config/
│   └── imu.yaml                  # Configuration file
├── CMakeLists.txt
├── package.xml
└── README.md
```

## License

TODO

## Maintainers

- shubhamjolapara256@gmail.com
