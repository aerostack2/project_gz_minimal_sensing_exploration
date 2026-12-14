# Gazebo Minimal Sensing Exploration

This repository is part of the academic work *Exploring Unstructured Environments using Minimal Sensing on Cooperative Nano-Drones [IEEE RA-L 2024]*.
Main repository at [pariaspe/minimal_sensing_exploration](https://github.com/pariaspe/minimal_sensing_exploration). The work is released under BSD 3-Clause License.


## Setup using Docker

Go to the root folder of the repository and run:

```bash
xhost + # this will enable rviz2/gazebo visualization
docker compose up -d # use the -d for keep the container alive in background
```

With this there is a running instance of the container with this project mounted in ```/gz_exploration```.
Now you can run as much terminals as you need by running: 

```bash
docker exec -it aerostack2_gz_exploration /bin/bash
```

> For stopping the container run ```xhost - ; docker compose down ``` command on the repo root folder. This will also remove the access to the XServer from the container.


## How to launch
```bash
./launch_as2.bash
```

By default launches one drone exploration in word instance 60 (60 obstacles in 20x20m). Check options to change launching.
```bash
$ ./launch_as2.bash -h
Usage: ./launch_as2.bash [-i <instance>] [-2] [-3] [-r] [-t]
  options:
      -i: choose world instance (default: '60')
      -2: launch two drones
      -3: launch three drones
      -r: record rosbag
      -t: launch keyboard teleoperation
```

## How to start exploration
```bash
# Go to last tmux window (or open new terminal)
python explore.py
```

## How to stop
```bash
# On one tmux window
./kill.bash
```

## Known issues
- Sometimes Gazebo process is not killed properly. In that case, run `killall gzserver` and `killall gzclient` manually.

## Citation
If you use this code in your academic work, please consider citing:

```latex
@article{arias2024exploring,
  title={Exploring Unstructured Environments using Minimal Sensing on Cooperative Nano-Drones},
  author={Arias-Perez, Pedro and Gautam, Alvika and Fernandez-Cortizas, Miguel and Perez-Saura, David and Saripalli, Srikanth and Campoy, Pascual},
  journal={IEEE Robotics and Automation Letters},
  volume={9},
  number={12},
  pages={11202-11209},
  year={2024},
  publisher={IEEE},
  doi={10.1109/LRA.2024.3486212}
}
```