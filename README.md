# RoboMaitri: Cooperative Warehouse Robots over oneM2M and ETSI MEC

Two warehouse robots (ROS 2 Humble + Gazebo) share their pick lists over oneM2M. When an item is closer to the other robot, the owner asks it for help. Each warehouse zone has its own edge MN-CSE and robots hand over between zones (make-before-break). A local ETSI MEC sandbox (STF 685) decides each robot's zone and reports it through the ETSI MEC 013 Location API.

![Architecture](docs/robomaitri_architecture.png)

## Results (Gazebo)
- Fleet driving distance: 43.4 m -> 29.7 m (-32 %), order time: 165.0 s -> 104.1 s (-37 %)
- oneM2M zone handover (make-before-break): 32-37 ms
- MEC zone decision: switched within one 0.1 m step of the designed boundary (calibration sweep)

## Repository layout
- `robomaitri_onem2m/` - ROS 2 package: robot agents, fleet monitor, MEC twin bridge, launch files, maps, worlds
- CSE configs: `robomaitri_onem2m/config/acme.ini` (IN-CSE 8080), `acme-mn-a.ini` (8081), `acme-mn-b.ini` (8082); zone geometry in `zones.yaml`; robot-status flexContainer in `robomaitri.fcp`
- `mec/` - MEC sandbox scenario generator (make_warehouse.py), calibration sweep (sweep.py), generated scenario robomaitri-warehouse.yaml
- `docs/` - architecture diagram, cover image, measured MEC handovers

## Requirements
Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, Nav2, ACME oneM2M CSE, ETSI MEC Sandbox (STF 685 branch) in a multipass VM (see oneM2M TR-0086, Annex B).
The four ETSI MEC definition files (mec-dev.fcp, mec-lc.fcp, mec-mc.fcp, resourceTypes.rtp) come from the sandbox repo (`go-apps/meep-iot-pltf/meep-acme-mn-cse/acmecse/init`) and go into every CSE's `init/` folder, next to `robomaitri.fcp`.

## Build
```bash
mkdir -p ~/robomaitri_ws/src && cp -r robomaitri_onem2m ~/robomaitri_ws/src/
cd ~/robomaitri_ws && colcon build --packages-select robomaitri_onem2m && source install/setup.bash
```

## Run
1. Start the MEC sandbox VM, sign in at https://10.97.0.248 and select the `robomaitri-warehouse` scenario.
2. Start the CSEs (IN first):
```bash
~/acme-venv/bin/acmecse --base-directory ~/acme --headless
~/acme-venv/bin/acmecse --base-directory ~/acme-mn-a --headless
~/acme-venv/bin/acmecse --base-directory ~/acme-mn-b --headless
```
3. In separate terminals:
```bash
ros2 launch robomaitri_onem2m multi_robot_sim.launch.py
ros2 launch robomaitri_onem2m multi_robot_nav.launch.py
ros2 launch robomaitri_onem2m cooperation.launch.py transport:=onem2m zones:=true
ros2 run robomaitri_onem2m mec_twin_bridge --ros-args -p sandbox:=<your-sandbox-name>
ros2 run robomaitri_onem2m fleet_monitor --ros-args -p transport:=onem2m
ros2 run robomaitri_onem2m send_task robot1 rack_A rack_D  robot2 rack_D rack_C
```

## Credits
Team RoboMaitri - oneM2M / ESTIMED Hackathon 2026. ETSI ESTIMED / STF 685 (MEC sandbox, MEC-IPE, TR-0086), ACME oneM2M CSE (Andreas Kraft), bcr_bot, AWS RoboMaker small warehouse world.
