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

UPDATE:

Here's the link to the docker image: https://hub.docker.com/repository/docker/pimaster314/pioneer/general

Run docker pull pimaster314/pioneer:latest

Then docker run -it pimaster314/pioneer:latest /bin/bash
