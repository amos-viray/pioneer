Howdy.

Must run colcon build in /home/ws/ws if done any changes to launch file:
Otherwise,
In terminal:
cd /home/ws/ws
source install/setup.bash

To run the simulations:
ros2 run pioneer_nav pioneer_sim.launch.py

But remember to export DISPLAY and run XLaunch otherwise simulation won't show up at all

:/
