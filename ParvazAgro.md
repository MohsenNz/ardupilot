# ParvazAgro.md

Clone the project:
```
git clone --recurse-submodules https://github.com/MohsenNz/ardupilot.git
git submodule update --init --recursive
```

Install dependencies:
```
uv sync
```

Enter dev shell:
```
source .venv/bin/activate
```

Run ArduCopter:
```
Tools/autotest/sim_vehicle.py -w -v ArduCopter --custom-location=29.777548,52.5304846,1799,0 --console --map --add-param-file=ArduCopter/parvazagro_sitl.parm
```

It will listen on ports:

    TCP 5760
    TCP 5762
    TCP 5763
    UDP 14550

Each port only accept one client at a time.

Exist from dev shell:
```
deactivate
```
