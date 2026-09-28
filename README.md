# ITRobotics-Project_SWARM
MAY THE SWARM BEFALL UPON US

## SSH connection

`mBot/python/sshConnect.py` opens an interactive SSH shell to
`ubuntu@caterpillar.local` by default. OpenSSH prompts for the password in the
terminal when needed; do not put passwords in the script. Run:

```powershell
python mBot\python\sshConnect.py
```

You can optionally pass a different SSH host or `user@host`. This starts a
separate SSH connection; it does not attach to an already-open terminal
session.
