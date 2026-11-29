# ArduPilot patches

Made for Copter-4.5.7-3-gb72075518f, the commit pinned in `.devcontainer/Dockerfile`.
Run the commands in the container, in `~/ardupilot`.

## tilt_full_thrust.patch

The lean angle comes from the full thrust vector (a_xy, g + a_z), not from (a_xy, g). Stock gives a horizontal
acceleration of a_xy * (g + a_z) / g while climbing or descending. The header of the patch lists what it changes.

Apply and build. `sim_vehicle.py -N` in `sitl.launch.py` does not rebuild, so you have to run `waf` yourself:

    cd ~/ardupilot
    git apply ~/ros2_ws/patches/ardupilot/tilt_full_thrust.patch
    ./waf copter

Back to stock:

    cd ~/ardupilot
    git apply -R ~/ros2_ws/patches/ardupilot/tilt_full_thrust.patch
    ./waf copter
