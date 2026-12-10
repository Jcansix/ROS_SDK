# em_line_sensor

ESP32-S3 electromagnetic line sensor bridge for the WHEELTEC ROS2 Humble workspace.

This package does not modify `turn_on_wheeltec_robot`. The chassis keeps using:

```text
/cmd_vel -> wheeltec_robot_node -> /dev/wheeltec_controller -> STM32
```

The two electromagnetic modules use one independent ESP32-S3 USB serial device:

```text
front/rear EM modules -> ESP32-S3 -> /dev/em_line_sensor -> em_line_sensor_node
```

## Serial Frame

ESP32-S3 sends one ASCII line per synchronized front/rear sample:

```text
$EML2,seq,f_det,f_err,f_pos,f_sum,f_l,f_m,f_r,r_det,r_err,r_pos,r_sum,r_l,r_m,r_r*CS
```

Example:

```text
$EML2,645,1,-25,71,2101,614,1487,0,1,18,103,1940,201,1556,183*73
```

`CS` is the XOR checksum of the payload between `$` and `*`.
The legacy `$EML` frame is still accepted; it provides front-module compatibility only.
For the example above, the XOR checksum is `73`.

## ROS2 Topic

Topic:

```text
/em_line
```

Type:

```text
std_msgs/msg/Int16MultiArray
```

Data order:

```text
[det, err, pos, sum, l, m, r]
```

Meanings:

```text
det: 0 no line, 1 line detected
err: normalized line error, -100 left, 0 center, +100 right
pos: calibrated raw position
sum: signal strength
l/m/r: raw ADC values
```

The synchronized dual-module topic is `/em_line_pair`, type
`em_line_sensor/msg/EmLinePair`. It contains the shared sequence and timestamp plus
all seven front-module and seven rear-module values. The serial bridge publishes
`/em_line` from the front module for existing tools.

## Build

From the workspace root:

```bash
cd ~/wheeltec_ros2
colcon build --packages-select em_line_sensor
source install/setup.bash
```

## Create Serial Alias

On RDK X5, plug in the ESP32-S3 and run:

```bash
cd ~/wheeltec_ros2/src/em_line_sensor
sudo chmod 777 em_line_udev.sh
sudo sh em_line_udev.sh
```

Unplug and replug the ESP32-S3, then check:

```bash
ls -l /dev/em_line_sensor
```

If the alias is not created, run with the real device name first:

```bash
ls -l /dev/ttyACM* /dev/ttyUSB*
ros2 launch em_line_sensor em_line_sensor.launch.py port_name:=/dev/ttyACM0
```

## Run

Start only the electromagnetic sensor node:

```bash
ros2 launch em_line_sensor em_line_sensor.launch.py
```

If the ESP32-S3 is not aliased yet, pass the real device:

```bash
ros2 launch em_line_sensor em_line_sensor.launch.py port_name:=/dev/ttyACM0
```

Check:

```bash
ros2 topic echo /em_line_pair
```

## Use With The Chassis

Start the WHEELTEC chassis as usual:

```bash
ros2 launch turn_on_wheeltec_robot base_serial.launch.py
```

Then start this package in another terminal:

```bash
ros2 launch em_line_sensor em_line_sensor.launch.py
```

Then start the follower node:

The follower supports `sensor_side:=front|rear` and publishes its suggestion to a
caller-selected topic. The mission launch runs one follower per module: the front
module guides outbound travel and forward parking trims; the rear module guides
reverse trims and the return leg. Both suggestions go through the mission
controller; only the mission controller publishes final `/cmd_vel` commands to
the chassis. A missing or stale selected module stops the task; it never switches
to the other module automatically.

Launch it with:

```bash
ros2 launch em_line_sensor em_line_follower.launch.py
```

## Behavior

The first version is deliberately simple:

```text
det = 0 or stale data -> stop
det = 1 -> forward speed + steering correction from err
```

Optional lost-line search:

```text
stale data -> stop
det = 0 and search_when_lost = false -> stop
det = 0 and search_when_lost = true -> rotate right in place
det = 1 -> resume line following
```

Control law:

```text
linear.x = base_speed * speed_scale
angular.z = -(kp * err + kd * d_err)
```

Recommended starting values:

```text
base_speed = 0.06
kp = 0.008
kd = 0.0
max_angular_z = 0.5
lost_timeout_ms = 300
search_when_lost = false
lost_search_angular_z = 0.25
```

Enable right-search mode:

```bash
ros2 launch em_line_sensor em_line_follower.launch.py search_when_lost:=true lost_search_angular_z:=0.25
```

Use a small search speed first. For most WHEELTEC chassis, start with `lost_search_angular_z`
between `0.20` and `0.35` rad/s. If the robot spins too slowly to reacquire the line, increase it
slightly; if it overshoots the line, decrease it.

## Enable Control

The follower can be paused by a supervisor node. Start it disabled:

```bash
ros2 launch em_line_sensor em_line_follower.launch.py follow_enabled:=false
```

Then switch it with:

```bash
ros2 topic pub /em_line_follow_enable std_msgs/msg/Bool "{data: true}" --once
ros2 topic pub /em_line_follow_enable std_msgs/msg/Bool "{data: false}" --once
```

When disabled, the follower does not publish `/cmd_vel`.
If it was moving before the switch, publish a zero `Twist` before starting another controller.

## Important

Only one node should publish `/cmd_vel` at a time.
Do not run keyboard teleop or navigation while testing line following.
