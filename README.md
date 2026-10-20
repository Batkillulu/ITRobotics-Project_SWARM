# ITRobotics-Project_SWARM
MAY THE SWARM BEFALL UPON US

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

## Straight-line mBot stop-and-return followed by tank movement

Connect exactly three mBot USB dongles to the Windows PC and run:

```powershell
python mBot\python\main.py
```

`main.py` includes its own SSH connection and tank-node startup logic, so it
does not depend on `sshConnect.py`. Once the tank's `/cmd_vel` topic is
available, all mBots drive straight forward at a fixed speed for a randomly
selected 5-10 seconds. Then two stop while one randomly selected mBot continues
straight for another random 5-10 seconds. That mBot reverses for the same
duration as an approximate return to its starting point; without position
sensors, wheel slip can make the return imprecise. After all mBots stop, the
program publishes a forward command to `/cmd_vel` so the tank moves at 50%
command speed for two seconds, then publishes a zero command to stop it. Press
Ctrl+C to stop the mBots and close the SSH connection. OpenSSH may prompt for
the remote account password. Remote ROS and SSH diagnostics are displayed
with a `[remote]` prefix.
