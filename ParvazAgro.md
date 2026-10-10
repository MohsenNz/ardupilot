# ParvazAgro.md

```
cd ArduCopter
../Tools/autotest/sim_vehicle.py -v ArduCopter --custom-location=29.777548,52.5304846,0,0 --console --map
```

It will listen on ports:

    TCP 5760
    TCP 5762
    TCP 5763
    UDP 14550

Each port only accept one client at a time.

## Scripting

In the MAVProxy console, enable scripting and reboot the sim:

```
param set SCR_ENABLE 1
reboot
```
