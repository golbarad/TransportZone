# B1 — nto_polygon

Copy `nto_polygon` into `catkin_workspace/src`. ROS Noetic / Gazebo 11. On a standard Clover VM use its existing workspace instead. Install dependencies:

```bash
sudo apt-get update
sudo apt-get install python3-opencv python3-qrcode python3-yaml python3-numpy ros-noetic-gazebo-ros-pkgs
python3 -c 'import cv2; assert hasattr(cv2,"aruco")'
```

Inside Docker as root omit sudo. If ArUco is absent install a compatible OpenCV contrib build; do not overwrite Clover's ROS OpenCV libraries blindly.

```bash
source /opt/ros/noetic/setup.bash
cd /root/workspace/catkin_workspace # or actual workspace
catkin_make
source devel/setup.bash
rosrun nto_polygon start_simulation.py --seed 42
```

This runs the world and moving platform without a drone, headless by default. Add `--gui` only with a working display. For a standard Clover VM with Clover and PX4 already installed, use `rosrun nto_polygon start_simulation.py --seed 42 --gui --drone`. The launcher copies and adapts vendor launch XML to the package, not vendor files. Requires the upstream launch layout documented in https://github.com/CopterExpress/clover. Check camera, PX4, marker orientation and pose in your installed version. Docker base environment alone does not include Clover or PX4.

`rostopic echo /platform/speed` shows commanded speed. `rqt_image_view` topic `/aruco_detect/debug` for flight checks. Stop launch before changing seed or configuration; only one instance per package directory is supported. Generated world contains absolute texture paths and is regenerated before each launch. Route is kinematic (set_model_state), wheels are decorative; landing contact and pose updates must be tested in Gazebo. The default route is a rectangle; changing route requires ensuring that it stays inside the field and avoids pole and drone spawn. Static objects are regenerated outside the route clearance. `ground_truth` is for judges only. CSV schema is a chosen format (not specified in B1); cargo and container z indicate top height. Platform ID 120 excluded from map. No B2 logic reads ground truth.

Tested here: Python syntax, 80 map markers, XML structure, repeatability and change of CSV for seeds 42/43. ROS/Gazebo/PX4 runtime not available here. GUI, actual texture orientation, QR detection at altitude, localization and landing interaction are not verified. Video and clean VM acceptance must be completed separately.
