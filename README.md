# lidar_sim

Simulation of a LiDAR against a YAML world of geometric primitives, or a PLY or OBJ triangle mesh. The simulator runs with no GPU. A YAML world is the scene to use on the CPU. A triangle mesh is ray-cast on the GPU and needs a CUDA toolkit when the package is built. Below an example for a Lidar with 64 rings and 1024 azimuth steps.

![image](.images/example.png)

## Standalone viewer (Ubuntu 22.04 and 24.04)

This is the primary setup. Ubuntu 22.04 and 24.04 have no ROS 1 packages. The viewer builds with plain CMake and needs Eigen, yaml-cpp and Qt 6:

```bash
git clone git@github.com:adrianomcr/lidar_sim.git
cd lidar_sim
sudo apt install build-essential cmake pkg-config libeigen3-dev libyaml-cpp-dev \
  qt6-base-dev libgl1-mesa-dev
./build.sh
./build/lidar_sim_viewer
./build.sh -i   # also install ~/.local/bin/lidar_sim_viewer and a desktop entry
```

Run the viewer from the `lidar_sim` directory. It opens `config/params.yaml` in the current directory when that file exists. `./build.sh` passes `-DLIDAR_SIM_WITH_ROS=OFF`, so this build stays independent of any ROS workspace.

`lidar_sim_viewer` reads `config/params.yaml`, `config/worlds/room_primitives.yaml` and the LiDAR model `config/lidars/ouster_os0_64.yaml`. The side panel edits the motion parameters the ROS nodes use, and the Save icon writes them back to the parameter file. The LiDAR list switches between the models of `config/lidars/`. LiDAR → Edit model changes a model, and Save model as writes it to a new file. Browse picks a YAML world or a PLY or OBJ mesh, and the parameter file. The toolbar icons play the circle (`sim_motion`) or the drone mission (`sim_drone`); the speed box is 1x by default. View → Decay is how long returns stay on screen in simulation seconds (0 keeps the latest scan). View → Color paints the points by height, in one flat color, or by a return field of the loaded model. Left drag orbits the view, right drag pans, the wheel zooms.

```bash
./build/lidar_sim_viewer --world my_world.yaml --lidar config/lidars/velodyne_vlp16.yaml --params my_params.yaml
./build/lidar_sim_viewer --check    # load, tessellate and compute one scan, then exit
```

## Scenes

YAML worlds in `config/worlds/` are ray-cast on the CPU. That is the recommended scene when there is no GPU, and it is what `example.launch` loads by default. Motion, skew, range limits and range noise are all available on this path. A machine with no NVIDIA driver and no CUDA toolkit builds and runs these worlds.

A `.ply` or `.obj` file is a triangle mesh and is ray-cast on the GPU, with the same beams, skew, range limits, range noise and return strength. OBJ may include an MTL file and texture images. Colors and textures become reflectivity; a mesh with neither uses `default_reflectivity`. Opening one in a binary built without CUDA reports `this build has no CUDA toolkit`. A point cloud with no faces is rejected. The Docker image compiles meshes with CUDA 11.8; running one needs the NVIDIA container runtime and the host driver.

### Building with CUDA

CUDA is enabled on its own when `nvcc` is on `PATH` at configure time. There is no extra CMake flag to turn it on. The NVIDIA driver (`nvidia-smi`) is needed to run a mesh. The toolkit is needed to compile it.

On Ubuntu, the toolkit package puts `nvcc` on the default `PATH`:

```bash
sudo apt install nvidia-cuda-toolkit
nvcc --version
```

A toolkit installed under `/usr/local/cuda` stays invisible until that shell exports it:

```bash
export PATH=/usr/local/cuda/bin:$PATH
export LD_LIBRARY_PATH=/usr/local/cuda/lib64:${LD_LIBRARY_PATH:-}
```

Configure again from an empty build directory. A cache written before `nvcc` was installed keeps the CPU-only result.

Standalone viewer:

```bash
rm -rf build
./build.sh
```

ROS, from a sourced workspace:

```bash
catkin clean lidar_sim
catkin build lidar_sim --cmake-args -DCMAKE_BUILD_TYPE=Release
```

The configure log has to contain `lidar_sim: triangle meshes on CUDA`. `CUDA toolkit not found` means that shell still cannot run `nvcc`.

The default GPU targets are Pascal (`sm_61`), Ampere (`sm_86`), and PTX that the driver JIT-compiles onto newer cards. To name one architecture, pass it at configure time, and only an architecture this `nvcc` can emit (CUDA 11.5 cannot emit `sm_89`; the default PTX still runs there):

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DLIDAR_SIM_WITH_ROS=OFF \
  -DCMAKE_CUDA_ARCHITECTURES=86
```

## ROS (Ubuntu 20.04)

The ROS nodes need ROS Noetic, which is packaged for Ubuntu 20.04. Install it on a 20.04 machine, or run the Docker image below from a 22.04 or 24.04 host.

The native viewer and the Docker image can be used together on Ubuntu 24.04. `./build.sh` writes the viewer to `./build` on the host. The image is a separate Ubuntu 20.04 system: it copies this package and compiles it inside the image. Starting the container does not install ROS on the host and does not use `./build`. One clone of the repository is enough for both.

### Native Noetic

Requires ROS Noetic, Eigen 3 and yaml-cpp (`sudo apt install libeigen3-dev libyaml-cpp-dev python3-yaml`).

```bash
mkdir -p ~/simulation_ws/src
cd ~/simulation_ws/src
git clone git@github.com:adrianomcr/lidar_sim.git
cd ~/simulation_ws
catkin build --cmake-args -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

`./build.sh ros` is the same catkin build, run from a sourced workspace. With Qt 5 installed (`qtbase5-dev` and `libgl1-mesa-dev`), that build also produces the viewer.

### Docker

The image is based on `ros:noetic-ros-base-focal` (Ubuntu 20.04). During the image build it installs the ROS tools and these packages:

```bash
sudo apt install qtbase5-dev libgl1-mesa-dev libeigen3-dev libyaml-cpp-dev pkg-config
```

That install happens inside the image, not on the host. Qt 5 is what Ubuntu 20.04 provides, so the image builds `lidar_sim_viewer` together with the ROS nodes.

The same image installs CUDA 11.8 (the compiler and the runtime, not a driver) and CMake 3.27. Ubuntu 20.04's `nvidia-cuda-toolkit` package is CUDA 10.1, and the image's apt `cmake` is 3.16. That pair cannot build the GPU mesh path: CMake 3.16 has no `FindCUDAToolkit`, and CUDA 10.1 cannot compile `sm_86`. Do not install `nvidia-cuda-toolkit` in the container. The host NVIDIA driver is used at run time through the NVIDIA container runtime (`runtime: nvidia` in `docker-compose.yaml`). An RTX 4070 runs the compiled `sm_86` PTX.

From the `lidar_sim` directory, build the image:

```bash
docker compose -f docker-compose.yaml build
```

Give Docker access to the X server, then open a shell in the container:

```bash
xhost +local:docker
docker compose -f docker-compose.yaml run --rm --name lidar_sim lidar_sim bash
```

The container is named `lidar_sim`. `./docker.sh -r` does the same, and `./docker.sh -e` opens another shell in it. `docker compose run` without `--name` ignores `container_name` and creates `lidar_sim-lidar_sim-run-<hash>`.

Inside the container, `roslaunch lidar_sim example.launch` starts the simulation. A `.ply` or `.obj` world is ray-cast on the GPU when `nvidia-smi` sees the host GPU. A YAML world does not need it.

The Dockerfile copies the package and compiles it while the image is built. `docker-compose.yaml` does not mount the source tree, so a container keeps the files from the image. After changing code, configuration, or the Dockerfile, rebuild the image before starting the container again:

```bash
docker compose -f docker-compose.yaml build
docker compose -f docker-compose.yaml run --rm --name lidar_sim lidar_sim bash
```


## Use it

On the host, run `./build/lidar_sim_viewer`. With ROS, on 20.04 or inside the container:

```bash
roslaunch lidar_sim example.launch
```

Launch arguments:

| Argument | Default | Description |
| --- | --- | --- |
| `world` | `config/worlds/hangar_airplane.yaml` | Scene. A YAML world is the CPU path. A `.ply` or `.obj` mesh needs a [CUDA build](#building-with-cuda) |
| `lidar` | `ouster_os0_64` | LiDAR model: a file name in `config/lidars/`, without `.yaml` |
| `lidar_file` | `config/lidars/<lidar>.yaml` | Path of any LiDAR model file; overrides `lidar` |
| `params` | `config/params.yaml` | Parameters of all nodes |
| `motion` | `sim_motion` | Node that moves the LiDAR: `sim_motion` or `sim_drone` |
| `rviz` | `true` | Start RViz |
| `goal_knobs` | `false` | Open a window of sliders and a yaw dial that publish `drone_goal`. Use with `sim_drone` |

For example, `roslaunch lidar_sim example.launch lidar:=velodyne_vlp16 motion:=sim_drone rviz:=false`,
or `roslaunch lidar_sim example.launch motion:=sim_drone goal_knobs:=true` to fly the drone by hand.

### The viewer as a ROS node

A viewer built by catkin has a ROS box. Checking "Publish on ROS" makes the viewer the node
`lidar_sim_viewer`: what it simulates and draws is also published, with the topics and TF of
`sim_lidar` and of the motion node. No launch file or RViz is needed. The viewer offers to start
`roscore` when no master answers. While publishing, the simulation runs in real time (1x), and Pause
stops the messages. From a terminal:

```bash
rosrun lidar_sim lidar_sim_viewer --ros --motion drone
```

Do not run it next to `example.launch`, which publishes the same topics
([details](docs/ros_interface.md#publishing-from-the-viewer)).

### Nodes

- `sim_lidar` subscribes to `lidar_odom_gt` (`nav_msgs/Odometry`, the sensor pose) and publishes
  `velodyne_points` (`sensor_msgs/PointCloud2` with fields `x y z intensity ring azimuth distance`,
  a timestamp, and `return_number`) and the ground-truth TF. By default this is `lidar -> world`
  (`tf_inverse`), so a SLAM can parent `lidar`. Set `tf_inverse: false` to publish
  `world -> tf_child_frame` instead (`lidar`, or another child such as `lidar_gt`).
- `sim_motion` moves the LiDAR along a circle. It publishes `lidar_odom_gt`, `imu/data` and the
  `marker_lidar` marker.
- `sim_drone` flies a quadrotor carrying the LiDAR through a waypoint mission. Besides the topics
  of `sim_motion`, it publishes `drone_odom_gt` and the `marker_setpoint` marker. Dragging the
  "Drone goal" marker in RViz, or publishing a pose on `drone_goal`, replaces the mission with
  that goal. The viewer has the same control as sliders and a yaw dial
  ([live goal](docs/motion_models.md#live-goal)).
- `investigate` prints a few points of `velodyne_points`, useful for debugging.


## Configuration

### Parameters: `config/params.yaml`
The runtime settings of the nodes: LiDAR frames, point time format, intensity, threads and
initial pose, the motion models (gains, gravity, start delays), the drone waypoints and the
markers. Each top-level key is the private namespace of a node, so it must match the node name.

### LiDAR models: `config/lidars/`
One file per sensor: rate, columns, beam elevations, range, noise and spin direction, with
values from the manufacturer datasheets.

| File | Sensor | Rings | Vertical FOV | Max range |
| --- | --- | --- | --- | --- |
| `ouster_os0_64.yaml` | Ouster OS0-64 (default) | 64 | ±45.4° | 75 m |
| `ouster_os0_128.yaml` | Ouster OS0-128 | 128 | ±45.4° | 75 m |
| `ouster_os1_64.yaml` | Ouster OS1-64 | 64 | ±21.2° | 170 m |
| `ouster_os1_128.yaml` | Ouster OS1-128 | 128 | ±21.2° | 170 m |
| `ouster_os2_128.yaml` | Ouster OS2-128 | 128 | ±11.25° | 350 m |
| `ouster_osdome_128.yaml` | Ouster OSDome-128 | 128 | −0.8° to 87.4°, the upper hemisphere | 45 m |
| `velodyne_vlp16.yaml` | Velodyne VLP-16 | 16 | ±15° | 100 m |
| `velodyne_vlp32c.yaml` | Velodyne VLP-32C | 32 | −25° to 15°, denser near the horizon | 200 m |
| `velodyne_hdl32e.yaml` | Velodyne HDL-32E | 32 | −30.67° to 10.67° | 100 m |
| `velodyne_hdl64e.yaml` | Velodyne HDL-64E S3 | 64 | −24.9° to 2° | 120 m |

The maximum range is the datasheet figure for a bright (80 %) target; the simulated surfaces
take their reflectivity from the hit surface. The range noise follows the datasheet precision. Other channel counts and
modes are a copy of a file with `num_rings`, `num_azimuth_steps` or `scan_rate` changed. Rings
are evenly spaced unless the file lists them in `elevations_deg`, as the OSDome and the
VLP-32C files do.

### Worlds: `config/worlds/`
Three example scenes are provided:

| File | Scene |
| --- | --- |
| `hangar_airplane.yaml` | Aircraft hangar (70 x 60 m, roof at 25 m) with an airplane and a few cut shapes. Default |
| `hangar_helicopter.yaml` | The same hangar with a helicopter on a landing pad |
| `room_primitives.yaml` | Closed 30 x 20 x 10 m room with a window, holding one or more examples of each primitive and of common plane-constraint cuts |

Pick one with `world:=$(rospack find lidar_sim)/config/worlds/room_primitives.yaml`, or with
`--world` or Browse in the viewer. The motion and drone settings in `params.yaml` are tuned
for the hangar; in the room, both the circle and the drone mission leave it.

A scene is a list of objects, each one a geometric primitive:

```yaml
objects:
- type: cylinder                 # plane, sphere, cylinder, cone or ellipsoid
  description: Cylinder with plane constraint
  center: [-5, 12, 9]            # [m]
  angles: [1.57, 0, 0]           # roll, pitch, yaw [rad], optional
  radius: 0.5                    # sphere and cylinder
  plane_constraints:             # optional
  - normal: [0, 0, 1]
    point: [0, 0, -1]
- type: ellipsoid
  description: Airplane main fuselage
  center: [-30, 0, 5]
  size: [28, 4, 4]               # semi-axes along the local x, y and z axes [m]
```

Planes, cylinders and cones are infinite: the plane normal and the cylinder or cone axis are the
local z axis. A cone uses `slope` $k$, with local radius $k\lvert z \rvert$.
A plane constraint keeps only the part of the primitive where `normal . (p - point) > 0`, with `p`
expressed in the local frame of the primitive. This is how the finite cylinders and the open
ellipsoids of the example scenes are built.

The files in `config/worlds/` are generated by `scripts/create_worlds.py`; edit the script and
run it to change the example scenes:
```bash
rosrun lidar_sim create_worlds.py                    # rewrites every file in config/worlds/
rosrun lidar_sim create_worlds.py room_primitives    # rewrites only this one
rosrun lidar_sim create_worlds.py -o /tmp hangar_helicopter
```


## Documentation

The [docs](docs/README.md) folder explains the code in depth: the
[architecture](docs/architecture.md), the [conventions](docs/conventions.md), the math of the
[ray casting](docs/ray_casting.md), [primitives](docs/primitives.md) and
[plane constraints](docs/constraints.md), the [LiDAR model](docs/lidar_model.md), the
[motion models](docs/motion_models.md), the full [parameter reference](docs/configuration.md)
and the [ROS interface](docs/ros_interface.md).

## About the software

The package is split in two libraries, plus a Qt viewer that does not need ROS:

- `lidar_sim_core` has no ROS dependency. It contains the primitives and constraints
  (`include/lidar_sim/geometry`), the `World` and its YAML loader, the `LidarScanner`, and the
  motion models (`include/lidar_sim/motion`): `MotionSimulator` (circular trajectory) and
  `DroneSimulator` (quadrotor controller and waypoint mission).
- `lidar_sim_ros` wraps the core in ROS nodes (`include/lidar_sim/ros`): parameter loading,
  message conversions and the node classes used by the executables in `src/nodes`.
- `lidar_sim_viewer` (`src/viewer`) is the Qt window described above. The plain CMake build links
  only the core; the catkin build also links `lidar_sim_ros`, for the ROS box.

The LiDAR can therefore be simulated without ROS:

```cpp
#include "lidar_sim/lidar_scanner.h"
#include "lidar_sim/sim_config.h"
#include "lidar_sim/world_file.h"

lidar_sim::World world = lidar_sim::loadWorldFile("config/worlds/hangar_airplane.yaml");
lidar_sim::LidarModel model = lidar_sim::loadLidarModel("config/lidars/velodyne_vlp16.yaml");

lidar_sim::SimulationConfig::Lidar settings;  // threads, intensity, skew; defaults here
settings.num_threads = 8;
lidar_sim::LidarScanner scanner(settings.scannerConfig(model));
// Or fill a lidar_sim::LidarConfig by hand: rate, rings, elevations [rad], ranges, ...

std::vector<lidar_sim::LidarReturn> returns;
scanner.scan(world, Eigen::Vector3d(0, 0, 2), Eigen::Quaterniond::Identity(), returns);
for (const auto& r : returns) {
  if (r.valid) { /* r.point, r.distance, r.ring, ... */ }
}
```

### Available geometric primitives

- Plane
- Sphere
- Cylinder
- Ellipsoid

### Available constraints

- Plane

## Contact

Adriano Rezende

adrianomcr18@gmail.com
