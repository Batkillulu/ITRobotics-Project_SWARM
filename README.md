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

## mBot green-light/red-light game

Connect any number of mBot USB dongles to the Windows PC and run:

```powershell
pip install pygame
python mBot\python\main.py
```

At startup, one mBot is randomly selected for exclusive Xbox control, and its
ID is printed in the console. The selection stays fixed for the whole game;
LB/RB do not switch robots. The game waits for the Xbox controller to connect
before starting. The manually controlled mBot does not participate in the
automatic game movement; all other connected mBots do.

Each round, all game mBots drive forward for four seconds. Forty percent of
them, rounded to the nearest whole robot, continue forward for 0.8 seconds
after the red light; for example, 2 of 5 mBots. One is randomly selected as
the cheater and stays stopped in place for subsequent rounds. The other
continuing mBots reverse for 4.5 seconds to return toward their starting
positions. The next round begins after the cheater has been stopped and the
non-cheaters have returned. The default game lasts two rounds; choose a
different positive number with `--rounds`, for example
`python mBot\python\main.py --rounds 1`. Without position sensors, wheel slip
can make returns imprecise. Press Ctrl+C to stop all mBots.
