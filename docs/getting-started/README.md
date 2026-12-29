# Build, test and run

[Guide](../GUIDE.md) · [Sensor connections](../hardware/README.md) · [Offline replay](../benchmarks/README.md)

## 1. Build from the workspace

The tested host uses Ubuntu 24.04, ROS 2 Jazzy and Python 3.12.
These steps assume ROS, colcon and rosdep are installed and rosdep is initialized.
Skip the clone step if you already have a working checkout.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/slam_ws/src
cd ~/slam_ws/src
git clone https://github.com/JaideepChouhan/openvio_slam.git
cd ~/slam_ws
rosdep install --from-paths src/openvio_slam --ignore-src -r -y
sudo apt install g++ nodejs python3-pytest python3-tornado python3-yaml python3-opencv \
  ros-jazzy-rosbag2-py ros-jazzy-rosbag2-storage-mcap
colcon build --packages-select openvio_slam --symlink-install
source install/setup.bash
ros2 pkg executables openvio_slam
```

Expect `openvio_slam_node`, `imu_publisher_node` and `web_controller_node`.
Rebuild after changing installed entry points. Keep nested build trees out
of the checkout. [Python requirements](../../requirements.txt) are separate
from ROS packages. Use a Python environment that can import Jazzy's `rclpy`.

## 2. Check the software first

```bash
cd ~/slam_ws/src/openvio_slam
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
bash tests/check.sh
ros2 launch openvio_slam openvio_slam.launch.py --show-args
```

The [software checks](../../tests/README.md) do not open the physical Uno. For estimator experiments
without hardware, continue to [recorded replay](../benchmarks/README.md).

## 3. Prepare the full robot stack

The launch also uses `rosbridge_server` and a **separate ROS package**
named `slam_project` providing `slam_bridge_node`. The reference laptop
has this package in `~/slam_ws/src/slam_project`. It is not distributed
in this repository. Obtain the matching package from the project team
for a new machine. The offline path works without it.

```bash
sudo apt install ros-jazzy-rosbridge-server
cd ~/slam_ws
colcon build --packages-select slam_project openvio_slam --symlink-install
source install/setup.bash
ros2 pkg executables slam_project | grep slam_bridge_node
```

Check the [hardware guide](../hardware/README.md). Keep motor power
disconnected, the chassis resting and the phone rigidly mounted.
The current account needs access to the Uno's serial device. Close any
other serial reader first. The phone relay expects a certificate and
matching private key in `~/certs/cert.pem` and `~/certs/key.pem`.
Use a certificate trusted by the phone for the laptop's network address.
Keep keys out of Git and use a private network for the controller.

## 4. Start Indoor15

In terminal A, use the measured rig only with the matching hardware and mount.

```bash
source /opt/ros/jazzy/setup.bash
source ~/slam_ws/install/setup.bash
cd ~/slam_ws/src/openvio_slam
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1
ros2 launch openvio_slam openvio_slam.launch.py \
  slam_yaml:="$PWD/config/indoor15.yaml" \
  rig_yaml:="$PWD/config/uno_phone_rig.yaml" serial_port:=/dev/ttyUSB0
```

In terminal B, identify the laptop's Wi-Fi address. Enter that IPv4
address when prompted. The relay connects to local rosbridge on 9090.

```bash
source /opt/ros/jazzy/setup.bash
source ~/slam_ws/install/setup.bash
cd ~/slam_ws/src/openvio_slam
ip -4 -br address
read -rp 'Laptop Wi-Fi IPv4 address  ' HOST_IP
python3 tools/phone_relay.py "$HOST_IP" --rig-yaml config/uno_phone_rig.yaml
```

1. Open the printed `https://<laptop-ip>:8443/phone/` URL on the mounted phone on the same network. Select 15 FPS, tap CONNECT and keep the page in front.
2. Open the dashboard on the laptop at port 8080 using the scheme in the startup log. It uses HTTPS when the certificates load.
3. Leave the robot still facing a textured scene until VIO reports initialization. Phone ONLINE only confirms the connection.
4. From another terminal with the same ROS setup and domain, inspect `ros2 topic hz /imu`, `ros2 topic hz /image` and `ros2 topic hz /odom` separately. Expect about 100 Hz IMU and up to 15 Hz images and poses.
5. Tap STOP on the phone. Close the relay and launch with Ctrl+C. Leave the robot resting until the serial process exits.

If the stream stalls, check [topic ownership](../architecture/README.md),
network address, the certificate and `/diagnostics` before changing any estimator settings.
