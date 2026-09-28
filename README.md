# ITRobotics-Project_SWARM
MAY THE SWARM BEFALL UPON US

## SSH connection

`mBot/python/sshConnect.py` connects to `ubuntu@caterpillar.local`, sources
`~/ITRobotics-Project_SWARM/tank_ws/install/setup.bash`, and starts the motor
controller with `ros2 run tankpkg motor_pkg` if installed, falling back to
`tank_ws/src/tankpkg/tankpkg/motor_sub.py` otherwise. It waits up to 30 seconds
for `/tank_motor_controller` to subscribe to `/cmd_vel`. It sends no movement
test commands. The remote workspace must already be built. Run:

```powershell
python mBot\python\sshConnect.py
```

You can optionally pass a different SSH host or `user@host`. OpenSSH prompts
for the account password when needed; do not store passwords in the script.
The SSH connection remains open while the remote motor controller is running.

## Synchronizing local mBots with the remote tank

Connect exactly three mBot USB dongles to the Windows PC and run:

```powershell
python mBot\python\main.py
```

`main.py` includes its own SSH connection and tank-node startup logic, so it
does not depend on `sshConnect.py`. After the tank subscribes to `/cmd_vel`,
it publishes a five-second forward command (`linear.x = 1.0`) and then repeats
the stop command three times. The same messages drive the tank and all three
locally connected mBots; mBot motor speed is capped at 250/255. With the shown
tank controller, `linear.x = 1.0` requests its maximum motor speed. This moves
the robots quickly: test only with a clear path and the robots safely
positioned. OpenSSH may prompt for the remote account password. Remote ROS
and SSH diagnostics are displayed with a `[remote]` prefix.
