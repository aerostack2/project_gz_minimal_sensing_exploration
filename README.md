# Gazebo exploration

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
