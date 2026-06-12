## Dual Arm Shm Command
26.05.22. 
Chanyoung Ahn

### Terminal 1. Sheared Memory 

Just try ... `sudo su` then `shm`.

```shell
cd ~/Dual_Arm_Hand_Imp_Ctrl_V1.0/build/test
sudo su

./Dual_Arm_Hand_Imp_Ctrl_V1_0 
```

### Terminal 2. ROS Topic Publisher

Just try `rs`.

```shell
source /opt/ros/humble/setup.bash

cd ~/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2
source install/setup.bash

export ROS_DOMAIN_ID=9
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0

ros2 launch trajectory_receiver dual_arm.launch.py
```

### Terminal 3. Check Ros Topic list (optional)

Just try `nd`.

```shell
source /opt/ros/humble/setup.bash

cd ~/Dual_Arm_Hand_Imp_Ctrl_V1.0/ros2
source install/setup.bash

export ROS_DOMAIN_ID=9
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0

ros2 topic list
```

Check! 
```
/fr3_gripper/joint_states
/franka/arm_state/left
/franka/arm_state/right
/franka/arm_target/left
/franka/arm_target/right
/franka/joint_states
/hand/state/left
/hand/state/right
/hand/target/left
/hand/target/right
/joint_states
/joint_states_l
/joint_states_r
/parameter_events
/robot_description
/rosout

```

