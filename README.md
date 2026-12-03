# ITRobotics-Project_SWARM
MAY THE SWARM BEFALL UPON US

## ArUco ROS 2 message package

The repository includes `arucows/src/aruco_interfaces`, which defines
`ArucoMarker` and `ArucoMarkerArray` for the camera detector and game bridge.
The ArUco interface belongs to the separate `arucows` workspace shown on the
Raspberry Pi, not `tank_ws`. After copying/pulling this repository on the Pi,
build it from that workspace:

```bash
cd ~/ITRobotics-Project_SWARM/arucows
source /opt/ros/humble/setup.bash
colcon build --packages-up-to aruco_interfaces
source install/local_setup.bash
ros2 interface show aruco_interfaces/msg/ArucoMarkerArray
python3 -c "from aruco_interfaces.msg import ArucoMarkerArray; print('import OK')"
```

Replace `humble` with the ROS 2 distro installed on the Pi. The game bridge
sources both `arucows/install/local_setup.bash` and
`tank_ws/install/local_setup.bash`. The camera detector needs the ROS underlay
and `arucows/install/local_setup.bash`. The bridge defaults its remote
`ROS_DOMAIN_ID` to `11`, matching the current Pi setup, while respecting an
already-set value. Rebuild and source `arucows` after changing either message
definition.

To inspect camera data without running the game or sending tank commands, start
the camera detector on the Pi, then run this on Windows:

```powershell
python mBot\python\camera_data_test.py
```

It prints each detected marker's ID, pixel coordinates, camera-relative pose,
and distance about once per second. Use `--host` to select another Pi, or
`--interval 0.5` to display frames more often.

## SSH connection

`mBot/python/sshConnect.py` connects to `ubuntu@caterpillar.local`, enters
`~/ITRobotics-Project_SWARM/tank_ws`, sources the ROS 2 underlay and
`tank_ws/install/local_setup.bash`, then runs
`ros2 launch tankpkg robot_bringup.launch.py`. It does not build or install
packages. The helper uses an existing `ros2` on `PATH`, the `ROS_DISTRO`
underlay, or the only
`/opt/ros/*/setup.bash` it finds. If
there are multiple ROS installations, select the correct one with
`--ros-setup /opt/ros/<distro>/setup.bash`.
It waits up to 60 seconds for `/tank_motor_controller` to subscribe to
`/cmd_vel`. On success it reports all discovered ROS nodes and their
connections, the topic/type list, and the detailed `/cmd_vel` endpoint. It
sends no movement test commands. The remote workspace must already be built.
The equivalent commands on the tank are:

```bash
cd ~/ITRobotics-Project_SWARM/tank_ws
# Replace humble with the ROS 2 distro installed on the tank.
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch tankpkg robot_bringup.launch.py
```

Run the SSH helper from the Windows PC:

```powershell
python mBot\python\sshConnect.py
```

You can optionally pass a different SSH host or `user@host`. OpenSSH prompts
for the account password when needed; do not store passwords in the script.
The SSH connection remains open while the robot bringup is running. Press
Ctrl+C to stop the bringup and close the connection. If startup checks fail,
the helper prints the ROS nodes and topic diagnostics it could collect.

## Start robot bringup over SSH

Use `sshCheck.py` to connect to the Pi and run the launch file:

```powershell
python mBot\python\sshCheck.py
```

It sources the Humble underlay and the tank workspace setup, then runs
`ros2 launch tankpkg robot_bringup.launch.py`. OpenSSH prompts for the account
password; credentials are not stored in the script. Pass a different host if
needed:

```powershell
python mBot\python\sshCheck.py ubuntu@caterpillar.local
```

## mBot green-light/red-light game

Connect any number of mBot USB dongles to the Windows PC and run:

```powershell
python mBot\python\main.py
```

The visual dashboard shows the live red/green light, current round, and any
cheater(s) detected. Xbox control is disabled in this game for now; all
connected mBots participate. Start the tank bringup first (see
[Start robot bringup over SSH](#start-robot-bringup-over-ssh)); the game opens a
second SSH connection to `ubuntu@caterpillar.local` to receive
`/aruco/markers` and publish tank commands to `/cmd_vel`. Use `--host` to select
a different Pi host.

At the beginning of a game, the dashboard captures a camera frame containing
all connected bots' markers. The first run asks you to pair marker IDs with
mBot dongles; the pairing is saved locally for those USB devices. Keep all
mBot markers in the camera view during setup and scoring.

Each round, all active mBots drive forward for 2.5 seconds. Forty percent of
them, rounded to the nearest whole robot, continue forward for one second after
the red light; for example, 2 of 5 mBots. If at least one bot is selected to
fail, one is guaranteed to cheat; any additional failing bots use their
history-based cheat chance: 0% before any non-cheating losses, 20% after one,
and 60% after two or more. The cheater stops after the extra second; the other
failing mBots reverse for one second. Camera movement checks begin only
after those return commands are sent. Only bots selected as cheaters are
eliminated; other failing bots remain active and their non-cheating losses are
kept in the game history. The dashboard's **Stillness threshold** defaults to
5 cm and is used to report camera-observed return movement, not to eliminate
ordinary failing bots.

For each selected cheater, the tank approaches the marker but stops 0.10 m
away to avoid contact, then replays its timed route in reverse. This return is
approximate because the tank has no odometry/localization in this project.
The approach assumes camera-relative +Z is forward and that the tank's angular
steering matches the controller; verify both in a clear area before gameplay.
At the end of X rounds, the winner is the bot with the smallest final
camera-to-marker distance after the tank returns. This score is only available
when all mapped markers are visible in the final camera frame; it is relative
to the tank's parked position, not a world-map finish line.

Set the round count in the dashboard, or provide an initial value with
`--rounds`, for example
`python mBot\python\main.py --rounds 1`. mBot reverse returns can be imprecise
because of wheel slip. The stillness threshold can also be set with
`--return-motion-threshold-cm 5`. Closing the dashboard stops the mBots and
tank.
