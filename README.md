# ball_balancer

A robot that balances a ball on a two-axis plate. A camera finds the ball and a PID controller tilts the plate.
EE 463 Introduction to Robotics course project at Izmir Institute of Technology.
Tested with ROS 2 Jazzy and Gazebo Harmonic on Ubuntu 24.04.

![Simulation with the camera view](docs/scene.png)

## Results (simulation)

| Measurement | Result |
|---|---|
| Time to reach the center (error below 1 cm) | 1.60 s |
| Error while standing in the center (RMS) | 1.3 mm |
| Time to recover from a 0.5 m/s push | 1.20 s |
| Error on the circle (RMS) | 5.0 mm |
| Error on the figure eight (RMS) | 8.6 mm |

![Target and real path of the ball](docs/tracking.png)

## Build

    mkdir -p ~/ros2_ws/src && git clone https://github.com/bencagatay/ball-balancer-ros2.git ~/ros2_ws/src/ball_balancer
    cd ~/ros2_ws && colcon build --packages-select ball_balancer
    source install/setup.bash

Needed packages: `ros-jazzy-ros-gz`, `python3-opencv`, `python3-numpy`, `python3-matplotlib`

## Run

| Command | What it does |
|---|---|
| `ros2 launch ball_balancer demo.launch.py` | starts the simulation, the vision node and the controller |
| `ros2 launch ball_balancer demo.launch.py kp:=2.25 ki:=0.375 kd:=2.7` | the same with other gains |
| `ros2 run ball_balancer remote` | keyboard: 1 center, 2 circle, 3 figure eight, 4 push, r reset, q quit |
| `ros2 run ball_balancer experiment results` | 52 s test, saves data and plots (start it before the launch file) |
| `ros2 run ball_balancer compare folder` | compares saved experiments: `slow_1`, `chosen_1`, `fast_1`, ... |

## Files

| File | Content |
|---|---|
| `worlds/balancer.sdf` | plate, two joints, ball, camera |
| `ball_balancer/vision.py` | camera image to ball position in metres |
| `ball_balancer/controller.py` | target path, speed filter, PID, limits |
| `ball_balancer/remote.py` | keyboard control |
| `ball_balancer/experiment.py` | automatic test and plots |
| `ball_balancer/compare.py` | comparison of the gain settings |
