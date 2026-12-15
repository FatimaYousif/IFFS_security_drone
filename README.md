# Two-Drone Communication Test

## Objective
Test only the communication setup between 2 drones in ROS 2 + PX4 SITL, without perception (no fire detection).

**Sequence**
1. Drone 1 takes off and flies to x = 1 m.
2. Drone 1 sends its position to Drone 2 on `/drone1/position` and lands.
3. Drone 2 takes off, flies to the received position and holds.

## Requirements
- PX4-Autopilot (SITL, Gazebo) and `px4_msgs`
- Micro XRCE-DDS Agent

## Running
Use one terminal per step, in this order.

1. Start the agent:
   ```bash
   MicroXRCEAgent udp4 -p 8888
   ```
2. Start PX4 drone 1:
   ```bash
   cd ~/PX4-Autopilot
   PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4 -i 1
   ```
3. Start PX4 drone 2 (spawned 1 m east of drone 1):
   ```bash
   cd ~/PX4-Autopilot
   PX4_GZ_MODEL_POSE="1,0" PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4 -i 2
   ```
4. Run the node:
   ```bash
   python3 drone_relay.py --ros-args -p pos_topic:=vehicle_local_position_v1 -p takeoff_alt:=3.0 -p d2_offset_x:=0.0 -p d2_offset_y:=1.0
   ```
