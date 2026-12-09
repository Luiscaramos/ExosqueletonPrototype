# ExosqueletonPrototype

A hand exoskeleton prototype with four motor-driven fingers (index, middle,
ring, little). An ESP32 reads one distance sensor and one current sensor per
finger and drives the motors. A PC running ROS 2 collects the ESP32 data
together with two references for the real finger angles: CapturyLive (the
ground truth) and a webcam with MediaPipe. Everything is stamped on the PC
clock, so the sources can be compared.

This file explains what to install and how to run each part, alone or
together.

## What is in this repository

| Folder | What it is |
|---|---|
| `DEMO_1/` | ESP32 firmware: sensors, motors, and publishing to ROS 2 |
| `Periferals/` | Small test sketches, one per sensor or actuator |
| `ros2_ws/src/mano_mediapipe/` | ROS 2 node: webcam + MediaPipe → finger angles |
| `ros2_ws/src/captury_bridge/` | ROS 2 node: CapturyLive → finger angles and joint positions |
| `ros2_ws/src/exo_registro/` | One launch file that records everything, and the node that exports a test for MATLAB |
| `ros2_ws/src/exo_fusion/` | Kalman filter: MediaPipe + ESP32 → finger angles |
| `third_party/remotecaptury/` | Captury's Python library with a small patch this project needs |
| `matlab/` | MATLAB script that estimates the finger model from the exported tests |
| `test_scripts/` | Stand-alone Python script from an earlier demo |
| `Schematics/` | KiCad schematic and PCB |

## What you need

- **PC**: Ubuntu 22.04 with ROS 2 Humble.
- **Docker**, to run the micro-ROS agent that connects the ESP32 to ROS 2.
- **Arduino IDE** with the ESP32 board package, to upload the firmware.
- **A webcam**, only for MediaPipe.
- **Network access to the CapturyLive PC**, only for Captury.

---

## 1. ESP32 firmware (`DEMO_1`)

### 1.1 Libraries to install

The sketch already contains the `#include` lines. You only have to install
the libraries below in the Arduino IDE.

| Library | How to install it | Used for | Version on the development PC |
|---|---|---|---|
| **esp32** by Espressif Systems | *Tools → Board → Boards Manager* | The board itself. Also provides `Wire`, `WiFi`, `WiFiUdp` and `esp_timer` | 3.3.12 |
| **Adafruit VL6180X** | *Tools → Manage Libraries* | Distance sensors | 1.4.4 |
| **Adafruit BusIO** | Installed automatically with the one above | Dependency of the Adafruit library | 1.17.4 |
| **micro_ros_arduino** | Not in the Library Manager. Download the release ZIP from <https://github.com/micro-ROS/micro_ros_arduino/releases>, then *Sketch → Include Library → Add .ZIP Library* | ROS 2 on the ESP32 (`rcl`, `rclc`, `rmw_microros`, `std_msgs`) | 2.0.8-kilted |

The INA219 current sensors need no library: the firmware talks to them
directly over I2C with `Wire`.

### 1.2 Create `secrets.h`

`DEMO_1/secrets.h` holds the WiFi name and password. It is not in git, so
create it yourself. The firmware needs it even when you use the USB cable.

```cpp
#pragma once
#define WIFI_SSID     "your-network-name"
#define WIFI_PASSWORD "your-password"   // at least 8 characters
```

### 1.3 Choose how the ESP32 talks to the PC

Near the top of `DEMO_1/DEMO_1.ino`:

```cpp
const RosTransport ROS_TRANSPORT = ROS_SERIAL;   // or ROS_WIFI
```

| Setting | Connection | What to know |
|---|---|---|
| `ROS_SERIAL` | USB cable, 115200 baud | The serial port belongs to micro-ROS. Debug prints are off and you cannot type a set point. Keep the Serial Monitor closed. |
| `ROS_WIFI` | WiFi | The ESP32 creates its own network, named as in `secrets.h`, with address `10.16.1.1`. It looks for the agent at `10.16.1.4`, port `8888` (`ROSMANO_AGENT_IP` in `RosHand.h`). Connect the PC to that network and give it that address, or change the constant. The serial port is free for debug prints. |

The setting must match the agent you start on the PC (section 3.1).

### 1.4 Choose how the fingers move

Also near the top of `DEMO_1.ino`:

| Constant | Default | Meaning |
|---|---|---|
| `BARRIDO` | `true` | `true`: the set point goes back and forth by itself. `false`: type the set point (mm) in the Serial Monitor, WiFi mode only. |
| `SP_A_MM`, `SP_B_MM` | 10, 40 | The two ends of the sweep, in mm |
| `PAUSA_MS` | 1000 | Pause at each end |
| `TIMEOUT_MOV_MS` | 5000 | If the fingers have not arrived after this time, the sweep turns around anyway |

### 1.5 Upload

1. Open `DEMO_1/DEMO_1.ino` in the Arduino IDE.
2. Select the board and the port in *Tools*.
3. Upload. The firmware waits 5 seconds after power-up before it starts.

> TODO: write here the exact board name selected in *Tools → Board*.

### 1.6 What the ESP32 publishes

Topic `/esp32/sensores`, type `std_msgs/Float64MultiArray`, 10 times per
second:

- `data[0]`: time the message was built.
- Then 6 numbers per finger, in the order index, middle, ring, little:

| Field | Meaning |
|---|---|
| `t_distance` | Time the distance was read |
| `distance_mm` | Slide position (mm) |
| `t_current` | Time the current was read |
| `current_mA` | Motor current (mA) |
| `speed` | Motor command, -255 to 255 |
| `set_point` | Target position (mm) |

Times are seconds on the PC clock. A value is `NaN` when its sensor is
offline, and times are `NaN` until the ESP32 has synchronized its clock with
the PC.

### 1.7 Test sketches in `Periferals/`

| Sketch | Purpose | Library |
|---|---|---|
| `INA_219/` | Read the current sensors | None (`Wire` only) |
| `VL6180X/` | Read the distance sensors | Adafruit VL6180X |
| `opticalsensor/` | Read two distance sensors with another library | VL6180X by Pololu (*Manage Libraries*) |
| `arduino_actuators/` | Earlier demo: motors follow finger values sent over serial by `test_scripts/handtoarduino.py` | None |

---

## 2. PC setup (once)

### 2.1 Build the ROS 2 workspace

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build
```

In every new terminal, before any `ros2` command:

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
```

After editing a Python file in `ros2_ws/src`, run `colcon build` again. The
nodes run from the built copy, not from the source.

### 2.2 MediaPipe

```bash
python3 -m pip install --user mediapipe "numpy<2"
cp hand_landmarker.task ~/
```

The second line copies the hand model to your home folder. Without it the
node downloads the model the first time it runs.

### 2.3 Captury library

The project uses a patched copy of Captury's Python library. The reason is
in `third_party/remotecaptury/PATCH_NOTES.md`.

```bash
cd third_party/remotecaptury
pip install --user .
python3 -c "import remotecaptury; print(remotecaptury.__version__)"   # 1.1.0+exo1
```

### 2.4 micro-ROS agent

```bash
docker pull microros/micro-ros-agent:humble
```

### 2.5 PlotJuggler (optional)

Only needed for the plots of `mano.launch.py` (section 3.2).

```bash
sudo apt install ros-humble-plotjuggler-ros
```

---

## 3. Running each part on its own

Each part below can run alone. Section 3.6 runs them all together.

### 3.1 ESP32 only: the micro-ROS agent

The agent passes the ESP32 messages into ROS 2. Use the line that matches
`ROS_TRANSPORT` in the firmware.

```bash
# USB cable
docker run -it --rm --net=host --privileged -v /dev:/dev \
    microros/micro-ros-agent:humble serial --dev /dev/ttyUSB0 -b 115200

# WiFi
docker run -it --rm --net=host microros/micro-ros-agent:humble udp4 --port 8888
```

Check that data arrives:

```bash
ros2 topic hz /esp32/sensores
ros2 topic echo /esp32/sensores
```

Only one program can use the serial port. Close the Arduino Serial Monitor
and any other agent first (`docker ps` lists the running ones).

### 3.2 MediaPipe only

```bash
ros2 run mano_mediapipe mediapipe_node
```

With options:

```bash
ros2 run mano_mediapipe mediapipe_node --ros-args \
    -p hand:=Left -p camera:=0 -p show_image:=false -p smoothing:=0.0
```

| Parameter | Default | Meaning |
|---|---|---|
| `camera` | `0` | Camera index (`0` = `/dev/video0`) |
| `hand` | `Right` | Hand to follow: `Right` or `Left`. If the camera sees the back of the hand, MediaPipe swaps the names: pick the other one (the angles are the same) |
| `smoothing` | `0.5` | 0 = raw angles; closer to 1 = smoother and slower |
| `rate` | `30.0` | How often a frame is read (Hz) |
| `show_image` | `true` | Show the camera window |

It publishes:

- `/mano_mp/angulos`: 15 joint angles in degrees, 0 = straight.
- `/mano_mp/landmarks`: the 21 raw hand points, so the angles can be
  recomputed later.

Every 10 seconds the node prints the real frame rate and how often it found
the hand. Check with `ros2 topic echo /mano_mp/angulos`.

There is also a launch file that adds PlotJuggler:

```bash
ros2 launch mano_mediapipe mano.launch.py hand:=Left
ros2 launch mano_mediapipe mano.launch.py plot:=false    # without PlotJuggler
```

It also starts `porcentaje_a_angulos`, a node from an earlier version that
listens to `/esp32/dedos`. The current firmware does not publish that topic,
so the node does nothing; `esp32:=false` leaves it out.

### 3.3 Captury only: the bridge

Before starting:

- CapturyLive is open on its PC, with an actor being tracked.
- This PC is connected to Captury's camera network with an address in
  `192.168.4.x`. CapturyLive is at `192.168.4.1`, port `2101`.

```bash
ros2 run captury_bridge bridge_node
```

With options:

```bash
ros2 run captury_bridge bridge_node --ros-args \
    -p host:=192.168.4.1 -p mano:=left -p etiquetas:=true
```

| Parameter | Default | Meaning |
|---|---|---|
| `host` | `192.168.4.1` | Address of the CapturyLive PC |
| `port` | `2101` | CapturyLive port |
| `mano` | `left` | Hand to publish: `left` or `right` |
| `actor` | `-1` | Actor id; `-1` = the first one that appears |
| `etiquetas` | `true` | Draw the joint numbers in RViz |
| `log_captury` | `false` | Show the library's own messages |

It publishes:

| Topic | Content |
|---|---|
| `/mano/angulos` | Flexion angle of each joint (degrees, 0 = straight) |
| `/mano/articulaciones` | Position and orientation of the wrist and every hand joint (m) |
| `/mano/posicion` | Wrist position |
| `/mano/nombres` | Name of each entry of `/mano/articulaciones`, sent once |
| `/mano/dedos` | Markers for RViz: joints, bones, numbers and measured lengths |

When it starts, the bridge prints the skeleton it received and the order of
the joints.

To see the hand in RViz, use the launch file instead. It starts the bridge
and RViz together:

```bash
ros2 launch captury_bridge captury.launch.py
ros2 launch captury_bridge captury.launch.py host:=192.168.4.1
```

### 3.4 Extractor only: a test file for MATLAB

The extractor measures the phalanx lengths once, then saves the Captury,
MediaPipe and ESP32 data, and writes one file when you stop it with Ctrl+C.
It only listens, so the other parts (or a bag being replayed) must be
running. Use it while calibrating the model; afterwards it is not needed.

```bash
ros2 run exo_registro extractor
ros2 run exo_registro extractor --ros-args -p carpeta:=~/other_folder
```

From a bag recorded earlier, in two terminals:

```bash
ros2 run exo_registro extractor --ros-args -p fin_sin_datos:=3.0
ros2 bag play ~/exo_bags/<bag folder>
```

| Parameter | Default | Meaning |
|---|---|---|
| `carpeta` | `matlab/tests` | Folder where the test is written |
| `numero` | `-1` | Test number; `-1` = the next free one |
| `muestras` | `100` | Captury poses used to measure the phalanges |
| `espera` | `15.0` | Seconds to wait for Captury before continuing without lengths |
| `fin_sin_datos` | `0.0` | Export and exit after this many seconds without messages; `0` = only on Ctrl+C |

The result is `test_<number>.csv`. Its format is described at the top of
`matlab/finger_model.m`.

### 3.5 Kalman filter: MediaPipe + ESP32

Combines MediaPipe and the ESP32 into one estimate of the angles of the four
exoskeleton fingers. It needs MediaPipe and/or the ESP32 running (sections
3.1 and 3.2), live or from `ros2 bag play`.

```bash
ros2 launch exo_fusion kalman.launch.py
```

- MediaPipe measures the angles directly.
- The ESP32 slide `s` is turned into angles with the model from MATLAB:
  `mcp = (180/π)(s − s0)/r_eff`, `pip = k1·mcp`, `dip = k2·pip`.
- Each source is trusted according to its error: the smaller the error, the
  more the filter follows it.

The parameters are in `ros2_ws/src/exo_fusion/config/kalman.yaml`:

| Parameter | Default | Where the value comes from |
|---|---|---|
| `index.r_eff`, `index.s0`, `index.k1`, `index.k2` (same for `middle`, `ring`, `pinky`) | `0` | `finger_model.m` on a test with the exoskeleton. While `r_eff` is `0` that finger uses MediaPipe only |
| `ruido_esp32` | `[5, 15, 15]` | Error of the ESP32 model in degrees [mcp, pip, dip]: `L2_mcp`, `L2_pip`, `L2_dip` from `finger_model.m` |
| `ruido_mp` | `[10, 10, 10]` | Error of MediaPipe in degrees [mcp, pip, dip], compared with CapturyLive |
| `sigma_acel` | `1000` | How fast the finger can change speed (degrees/s²). Larger follows fast moves better, smooths less |
| `latencia_mp` | `0.0` | Seconds the camera lags behind; subtracted from the MediaPipe time |
| `retraso` | `0.15` | Seconds the filter waits to put the two sources in time order |

After editing the YAML, rebuild (`colcon build --packages-select exo_fusion`)
or pass the file directly: `ros2 launch exo_fusion kalman.launch.py config:=<path>`.

It publishes:

- `/mano_kf/angulos`: 12 angles (`index_mcp` … `pinky_dip`) in degrees, and
  their speeds in degrees/s. Same names as Captury and MediaPipe, so they can
  be plotted together.
- `/mano_kf/sigma`: how uncertain each angle is, in degrees.

### 3.6 Everything together: record a test

One command starts the agent, the bridge, the extractor and the recording:

```bash
ros2 launch exo_registro registro.launch.py nombre:=subject1_open_close
```

Stop with Ctrl+C. You get:

- a rosbag in `~/exo_bags/<nombre>_<date>_<time>/`
- a test file in `matlab/tests/test_<number>.csv`

Each source can be switched on or off:

| Argument | Default | Meaning |
|---|---|---|
| `nombre` | `prueba` | Name of the test, used in the bag folder name |
| `carpeta` | `~/exo_bags` | Where bags are saved |
| `esp32` | `true` | Record `/esp32/sensores` |
| `agente` | `true` | Start the micro-ROS agent |
| `transporte` | `serial` | `serial` or `udp`; must match the firmware |
| `dev` | `/dev/ttyUSB0` | Serial port of the ESP32 |
| `captury` | `true` | Start the Captury bridge and record its topics |
| `captury_host` | `192.168.4.1` | Address of the CapturyLive PC |
| `mano` | `left` | `left` or `right`, for Captury and MediaPipe |
| `mediapipe` | `false` | Start MediaPipe and record its topics |
| `mano_mp` | (same as `mano`) | `Left` or `Right` for MediaPipe only. MediaPipe names the hand by how it looks: if the camera sees the back of the hand it gets the name backwards, so use the other one |
| `camara` | `0` | Camera index for MediaPipe |
| `show_image` | `true` | Show the camera window |
| `rviz` | `true` | Open RViz to watch the hand and the measured phalanx lengths (only with `captury:=true`) |
| `exportar` | `true` | Run the extractor and write the test file |
| `tests` | `matlab/tests` | Folder for the test file |

Examples:

```bash
ros2 launch exo_registro registro.launch.py mediapipe:=true          # add the camera
ros2 launch exo_registro registro.launch.py rviz:=false              # without RViz
ros2 launch exo_registro registro.launch.py transporte:=udp          # ESP32 over WiFi
ros2 launch exo_registro registro.launch.py captury:=false           # without Captury
ros2 launch exo_registro registro.launch.py tests:=~/my_tests        # other test folder
ros2 launch exo_registro registro.launch.py exportar:=false          # bag only
```

---

## 4. Analysing a test in MATLAB

Open `matlab/finger_model.m`, set the tests, the test the model is estimated
on, and the finger at the top, then run it:

```matlab
tests      = [1 2];     % tests to check
paramsFrom = 1;         % test whose model is used for all of them
finger     = "index";
```

The model has two levels:

- **Level 1, finger coupling**: `pip = k1 · mcp`, `dip = k2 · pip`. It needs
  CapturyLive only, so it works for tests with or without the exoskeleton.
- **Level 2, motor slide to finger**: `mcp = (s − s0) / r_eff`. It needs the
  ESP32 slide position, so it only works for tests with the exoskeleton.

The script estimates the model on the `paramsFrom` test, predicts the angles
of every test in `tests`, and prints the error in degrees. A small error on
the other tests means one test predicts the others. It also prints each
test's own parameters, draws one figure per test and, when the model has
level 2, prints the equations in the form the ESP32 will compute.

Typical runs, with tests 1–2 recorded without the exoskeleton and 3–4 with it:

```matlab
tests = [1 2];  paramsFrom = 1;   % free test 1 predicts free test 2
tests = [3 4];  paramsFrom = 3;   % exoskeleton test 3 predicts test 4
tests = [1 3];  paramsFrom = 1;   % does the free-finger coupling hold inside the exoskeleton?
```

To record a test without the exoskeleton (CapturyLive only):

```bash
ros2 launch exo_registro registro.launch.py nombre:=free_finger_1 esp32:=false agente:=false
```

MATLAB does not connect to ROS; it only reads the test files.

---

## 5. Common problems

| Problem | What to check |
|---|---|
| No messages on `/esp32/sensores` | The Serial Monitor or another agent is using the port. The port is not `/dev/ttyUSB0` (`ls /dev/ttyUSB*`). `ROS_TRANSPORT` does not match the agent. |
| Times in `/esp32/sensores` are `NaN` | The ESP32 has not yet synchronized its clock with the PC. It retries every 10 seconds. |
| The bridge keeps retrying the connection | CapturyLive is closed, or the PC has no address in `192.168.4.x`. |
| "Protocol not available" when connecting to Captury | The address belongs to a camera, not to the CapturyLive PC. Use `192.168.4.1`. |
| `mano.launch.py` fails with "package 'plotjuggler' not found" | Install PlotJuggler (section 2.5) or add `plot:=false`. |
| MediaPipe: "No se pudo abrir la camara" | Wrong camera index, or another program is using the camera. |
| A code change has no effect | Run `colcon build` again and source `install/setup.bash`. |
| The test file has `NaN` phalanx lengths | Captury sent no poses in the first 15 seconds. `finger_model.m` does not accept that file. |
