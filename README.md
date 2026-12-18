# RoboCar
RoboCar is a modular, low footprint and easy to deploy autonomous driving software based on ROS2.<br>

<img src="./robocar_viz.png" width="520"/>

### Software and Hardware Overview
<img src="./robocar_overview.png" width="770"/>

#### Hardware List
- **Vehicle:** KIA Soul EV (2018), with built-in drive-by-wire capabilities
- **Drive-by-wire:** PolySync DriveKit CAN interface, based on [OSCC](https://github.com/PolySync/oscc)
- **GNSS-INS:** Trimble BX992 with dual roof antennas, RTK-corrected, using the GSOF protocol
- **Cameras:** 6× GSML cameras (60°/120°/190° horizontal FOV) roof-mounted covering front, rear and sides, plus a V4L2 windshield-mounted camera
- **LiDAR:** [Ouster OS1-64](https://ouster.com/products/hardware/os1-lidar-sensor), 64 channels, 360° FOV

## Get Started

### Prerequisites
The provided Dockerfile can be used to get a development environment easily.<br>
Use `docker build -f docker/Dockerfile -t ubix/robocar .` and then run with `bash docker/run.sh`. Some nodes (e.g `robocar_ai`) will need a dedicated GPU to work properly.<br>
Please note that some specific adjustments might be needed for deployment in a vehicle.

### Configuration
RoboCar parameters are managed through the [`robocar.yaml`](./src/robocar/config/robocar.yaml) file.<br>
The configuration file is structured around a `/robocar_launch` section and component (ROS2 node) sections. A component section name must match a registered RoboCar component, see [`src/robocar/src/main.cc`](./src/robocar/src/main.cc) for how to register components. The `/robocar_launch` section manages RoboCar's nodes composition via the use of launch groups. When a component is added to a launch group, and the launch group is selected, the component will be loaded at runtime. In the sample configuration file below, if the `launch_group` is set to `group_a`, both `component_a` and `component_b` will be loaded when starting RoboCar.<br>

External ROS2 nodes should be added and configured using [`robocar.launch.py`](./src/robocar/launch/robocar.launch.py) while loading can also be conditioned using the  `launch_group` parameter.

```yaml
/robocar_launch:
  ros__parameters:
    group_a: [
      "component_a",
      "component_b"
    ]
    group_b: [
      "component_a"
    ]

/robocar_component_a:
  ros__parameters:
    param_a: 10
    param_b: 0.25
    other_params: "..."

/robocar_component_b:
  ros__parameters:
    param_a: 0.75
    param_b: 40
    other_params: "..."
```

### Build
* Debug : `bash scripts/build.sh debug`.<br>
* Release : `bash scripts/build.sh release`.

### Run
First, source using `source install/setup.sh`.<br>
RoboCar can be run using ROS2 launch : `ros2 launch robocar robocar.launch.py launch_group:=sim`. The `launch_group` parameter can be set to any value matching a defined launch group in [`robocar.yaml`](./src/robocar/config/robocar.yaml).

Once RoboCar is running, pressing `SHIFT` will toggle autonomous driving (AD) mode, other basic commands can be found in the [`hmi_component`](./src/robocar/include/robocar/hmi/hmi_component.h).
Safety checks are implemented in the [`vehicle_component`](./src/robocar/src/vehicle/vehicle_component.cc) and they can prevent AD mode from engaging, refer to parameters and implementation to disable these checks.

> **Note:** To use the [`tod_component`](./src/robocar/include/robocar/tod/tod_component.h), you need to generate `robocar.crt` and `robocar.key` in the root directory of the project using `openssl`, for example:
> ```bash
> openssl req -x509 -newkey rsa:4096 -nodes -keyout robocar.key -out robocar.crt -days 365 -subj "/CN=localhost"
> ```

## Citation
If you find RoboCar useful or relevant for your research, please cite our paper:
```bibtex
@ARTICLE{10924789,
  author={Testouri, Mehdi and Elghazaly, Gamal and Frank, Raphael},
  journal={IEEE Intelligent Transportation Systems Magazine}, 
  title={RoboCar: A Rapidly Deployable Open Source Platform for Autonomous Driving Research}, 
  year={2025},
  volume={17},
  number={4},
  pages={83-95},
  keywords={Hardware;Cameras;Autonomous vehicles;Laser radar;Middleware;Computer architecture;Location awareness;Full stack;Automobiles;Urban areas;Autonomous driving},
  doi={10.1109/MITS.2025.3546755}}
```

## License
See [NOTICE](./NOTICE.txt) and [LICENSE](./LICENSE.txt).
