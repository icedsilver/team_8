# team_8
마커 인식

터미널 1: 카메라 (D435를 USB 3.x 포트에 연결)
source ~/ros2_ws/install/setup.bash
ros2 run realsense2_camera realsense2_camera_node

터미널 2: 마커 검출 노드
source ~/ros2_ws/install/setup.bash
ros2 run marker_detection detection_realsense

터미널 3: 결과 확인 (선택)
source ~/ros2_ws/install/setup.bash
ros2 run rqt_image_view rqt_image_view


시각화))
터미널 1: rviz,gazebo 실행
ros2 launch twolink_gazebo gazebo.launch.py

터미널 2: 로봇 시각화
ros2 run twolink_control serial_node

터미널 3: 로봇 시각화
ros2 run twolink_gazebo joint_publisher.py


cmakelists.txt 수정)) : ament_package()위에 작성
install(PROGRAMS
  scripts/joint_publisher.py
  scripts/dummy_data_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)
>>명령어 실행
cd ~/ros2_ws

chmod +x src/twolink_gazebo/scripts/joint_publisher.py

chmod +x src/twolink_gazebo/scripts/dummy_data_publisher.py

터미널 1: ros2 run pbvs_control pbvs_node
터미널 2: ros2 run pbvs_control pbvs_driver

-------------------------------------------------------------
source /opt/ros/$ROS_DISTRO/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 topic list

ros2 topic list -t

ros2 topic hz /joint_states
ros2 topic echo /aruco/detected --once

source /opt/ros/$ROS_DISTRO/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch twolink_gazebo <런치파일명>.launch.py

source /opt/ros/$ROS_DISTRO/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run <인식_패키지명> aruco_detector_node_realsense

source /opt/ros/$ROS_DISTRO/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run pbvs_control <실행파일명>

source /opt/ros/$ROS_DISTRO/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 topic list
ros2 topic echo /aruco/detected --once


[INFO] [1795770050.549502225] [smooth_pbvs_controller]: e_fwd=-0.098, e_lat=-0.028 | d1=0.0262, d2=-0.0262 -> next=(0.026, -0.026)
[INFO] [1795770051.081573158] [smooth_pbvs_controller]: e_fwd=-0.104, e_lat=-0.042 | d1=0.0262, d2=-0.0262 -> next=(0.026, -0.026)
[INFO] [1795770051.615451828] [smooth_pbvs_controller]: e_fwd=-0.099, e_lat=-0.030 | d1=0.0262, d2=-0.0262 -> next=(0.026, -0.026)
[INFO] [1795770052.216287193] [smooth_pbvs_controller]: e_fwd=-0.102, e_lat=-0.045 | d1=0.0262, d2=-0.0262 -> next=(0.026, -0.026)
[INFO] [1795770052.748181404] [smooth_pbvs_controller]: e_fwd=-0.113, e_lat=-0.036 | d1=0.0262, d2=-0.0262 -> next=(0.026, -0.026)
[INFO] [1795770053.281623567] [smooth_pbvs_controller]: e_fwd=-0.127, e_lat=-0.057 | d1=0.0262, d2=-0.0262 -> next=(0.026, -0.026)
[INFO] [1795770054.382067160] [smooth_pbvs_controller]: e_fwd=-0.142, e_lat=-0.048 | d1=0.0262, d2=-0.0262 -> next=(0.026, -0.026)

[WARN] [1796194397.732079175] [smooth_pbvs_controller]: Waiting for /joint_states (joint1, joint2)...
[WARN] [1796194398.765350344] [smooth_pbvs_controller]: Waiting for /joint_states (joint1, joint2)...
[INFO] [1796194637.899263943] [smooth_pbvs_controller]: e_fwd=-0.138, e_lat=-0.055 | d1=-0.0262, d2=0.0262 -> next=(-0.025, 1.597)
[INFO] [1796194638.432391361] [smooth_pbvs_controller]: e_fwd=-0.133, e_lat=-0.044 | d1=-0.0262, d2=0.0262 -> next=(-0.025, 1.597)
[INFO] [1796194638.965722926] [smooth_pbvs_controller]: e_fwd=-0.116, e_lat=-0.043 | d1=-0.0262, d2=0.0262 -> next=(-0.025, 1.597)
[INFO] [1796194639.498912536] [smooth_pbvs_controller]: e_fwd=-0.107, e_lat=-0.050 | d1=-0.0262, d2=0.0262 -> next=(-0.025, 1.597)
[INFO] [1796194640.232297357] [smooth_pbvs_controller]: e_fwd=-0.175, e_lat=-0.032 | d1=-0.0262, d2=0.0262 -> next=(-0.025, 1.597)
[INFO] [1796194640.765606309] [smooth_pbvs_controller]: e_fwd=-0.117, e_lat=-0.052 | d1=-0.0262, d2=0.0262 -> next=(-0.025, 1.597)
[INFO] [1796194641.299109093] [smooth_pbvs_controller]: e_fwd=-0.072, e_lat=-0.061 | d1=-0.0262, d2=-0.0262 -> next=(-0.025, 1.544)
[INFO] [1796194641.832205488] [smooth_pbvs_controller]: e_fwd=-0.026, e_lat=-0.056 | d1=-0.0262, d2=-0.0262 -> next=(-0.025, 1.544)
[INFO] [1796194642.365557599] [smooth_pbvs_controller]: e_fwd=-0.037, e_lat=-0.046 | d1=-0.0262, d2=-0.0262 -> next=(-0.025, 1.545)
[INFO] [1796194642.865599344] [smooth_pbvs_controller]: e_fwd=-0.053, e_lat=-0.041 | d1=-0.0262, d2=-0.0161 -> next=(-0.025, 1.555)
[INFO] [1796194643.365681749] [smooth_pbvs_controller]: e_fwd=-0.057, e_lat=-0.039 | d1=-0.0262, d2=-0.0063 -> next=(-0.025, 1.564)
[INFO] [1796194643.867172561] [smooth_pbvs_controller]: e_fwd=-0.062, e_lat=-0.041 | d1=-0.0262, d2=-0.0049 -> next=(-0.025, 1.566)
[INFO] [1796194644.399188394] [smooth_pbvs_controller]: e_fwd=-0.069, e_lat=-0.035 | d1=-0.0262, d2=0.0225 -> next=(-0.025, 1.593)
[INFO] [1796194644.932787777] [smooth_pbvs_controller]: e_fwd=-0.067, e_lat=-0.038 | d1=-0.0262, d2=0.0116 -> next=(-0.025, 1.582)
[INFO] [1796194645.465629790] [smooth_pbvs_controller]: e_fwd=-0.068, e_lat=-0.039 | d1=-0.0262, d2=0.0100 -> next=(-0.025, 1.581)
[INFO] [1796194645.965662282] [smooth_pbvs_controller]: e_fwd=-0.068, e_lat=-0.039 | d1=-0.0262, d2=0.0101 -> next=(-0.025, 1.581)
[INFO] [1796194646.499622204] [smooth_pbvs_controller]: e_fwd=-0.067, e_lat=-0.039 | d1=-0.0262, d2=0.0085 -> next=(-0.025, 1.579)
[INFO] [1796194647.032468148] [smooth_pbvs_controller]: e_fwd=-0.068, e_lat=-0.039 | d1=-0.0262, d2=0.0096 -> next=(-0.025, 1.580)
[INFO] [1796194647.899307207] [smooth_pbvs_controller]: e_fwd=0.111, e_lat=0.039 | d1=0.0262, d2=0.0262 -> next=(-1.774, 2.893)
[INFO] [1796194648.466488865] [smooth_pbvs_controller]: e_fwd=0.069, e_lat=-0.105 | d1=0.0262, d2=-0.0262 -> next=(-1.796, 3.078)
[INFO] [1796194701.498847068] [smooth_pbvs_controller]: e_fwd=0.022, e_lat=-0.126 | d1=0.0262, d2=-0.0262 -> next=(-1.794, 3.119)






[WARN] [1796195733.632552713] [smooth_pbvs_controller]: Waiting for /joint_states (joint1, joint2)...
[INFO] [1796195860.899629271] [smooth_pbvs_controller]: e_fwd=-0.146, e_lat=-0.006 | d1=-0.0262, d2=0.0262 -> next=(-0.026, 1.597)
[INFO] [1796195861.432911478] [smooth_pbvs_controller]: e_fwd=-0.090, e_lat=-0.051 | d1=-0.0262, d2=0.0089 -> next=(-0.026, 1.580)
[INFO] [1796195863.466074960] [smooth_pbvs_controller]: e_fwd=-0.036, e_lat=-0.056 | d1=-0.0262, d2=-0.0262 -> next=(-0.026, 1.544)
[INFO] [1796195863.966466515] [smooth_pbvs_controller]: e_fwd=-0.009, e_lat=-0.020 | d1=-0.0148, d2=-0.0262 -> next=(-0.015, 1.544)
[INFO] [1796195864.499910856] [smooth_pbvs_controller]: e_fwd=-0.011, e_lat=-0.009 | d1=-0.0185, d2=-0.0050 -> next=(-0.019, 1.566)
[INFO] [1796195865.032980829] [smooth_pbvs_controller]: e_fwd=-0.025, e_lat=-0.011 | d1=-0.0262, d2=0.0135 -> next=(-0.026, 1.585)
[INFO] [1796195865.566292055] [smooth_pbvs_controller]: e_fwd=-0.027, e_lat=-0.016 | d1=-0.0262, d2=0.0072 -> next=(-0.026, 1.578)
[INFO] [1796195871.332999135] [smooth_pbvs_controller]: e_fwd=-0.098, e_lat=-0.003 | d1=0.0262, d2=-0.0262 -> next=(0.121, -0.024)
[INFO] [1796195871.933761127] [smooth_pbvs_controller]: e_fwd=-0.117, e_lat=0.028 | d1=0.0262, d2=-0.0262 -> next=(-0.002, -0.125)
[INFO] [1796195932.266151612] [smooth_pbvs_controller]: e_fwd=2.044, e_lat=0.798 | d1=0.0262, d2=-0.0262 -> next=(2.275, 2.465)
[INFO] [1796195932.799455408] [smooth_pbvs_controller]: e_fwd=2.005, e_lat=0.785 | d1=0.0262, d2=-0.0262 -> next=(2.275, 2.465)

ros2 run pbvs_control pbvs_driver
ros2 topic pub --once /joint_trajectory_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: ['joint1', 'joint2'], points: [{positions: [0.15, 1.571]}]}"

# 터미널 1: 드라이버 (12 deg/s)
ros2 run pbvs_control pbvs_driver --ros-args -p max_vel_deg_s:=12.0

# 터미널 2: 제어기 (목표 거리 10cm, kp 0.15)
ros2 run pbvs_control pbvs_node --ros-args -p target_dist:=0.10 -p kp:=0.15 -p max_vel_deg_s:=20.0




[INFO] [1796198520.023043216] [smooth_pbvs_controller]: PBVS Controller ready (target=0.10m, max_vel=12.0 deg/s, kp=0.15)
[INFO] [1796198677.288575748] [smooth_pbvs_controller]: e_fwd=0.442, e_lat=-0.251 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198678.388476476] [smooth_pbvs_controller]: e_fwd=0.463, e_lat=-0.174 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198678.988572628] [smooth_pbvs_controller]: e_fwd=0.437, e_lat=-0.130 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198679.488670421] [smooth_pbvs_controller]: e_fwd=0.367, e_lat=-0.055 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198679.988959016] [smooth_pbvs_controller]: e_fwd=0.273, e_lat=-0.025 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198680.588514940] [smooth_pbvs_controller]: e_fwd=0.221, e_lat=-0.024 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198681.088755882] [smooth_pbvs_controller]: e_fwd=0.188, e_lat=-0.024 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198681.688504626] [smooth_pbvs_controller]: e_fwd=0.177, e_lat=-0.026 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198682.188556114] [smooth_pbvs_controller]: e_fwd=0.184, e_lat=-0.013 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198682.688602140] [smooth_pbvs_controller]: e_fwd=0.184, e_lat=0.011 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198683.288544028] [smooth_pbvs_controller]: e_fwd=0.175, e_lat=0.039 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198683.888624043] [smooth_pbvs_controller]: e_fwd=0.162, e_lat=0.056 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198684.488533044] [smooth_pbvs_controller]: e_fwd=0.148, e_lat=0.070 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198684.989347278] [smooth_pbvs_controller]: e_fwd=0.141, e_lat=0.082 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198686.189335187] [smooth_pbvs_controller]: e_fwd=0.127, e_lat=0.084 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198686.789411883] [smooth_pbvs_controller]: e_fwd=0.126, e_lat=0.048 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198687.388572188] [smooth_pbvs_controller]: e_fwd=0.138, e_lat=0.038 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198687.988588513] [smooth_pbvs_controller]: e_fwd=0.159, e_lat=0.025 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198688.489037015] [smooth_pbvs_controller]: e_fwd=0.119, e_lat=0.001 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198689.088574764] [smooth_pbvs_controller]: e_fwd=0.073, e_lat=-0.018 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198689.588823761] [smooth_pbvs_controller]: e_fwd=0.068, e_lat=-0.035 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198690.188591529] [smooth_pbvs_controller]: e_fwd=0.078, e_lat=-0.056 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198690.988623011] [smooth_pbvs_controller]: e_fwd=0.094, e_lat=-0.064 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796198691.488723529] [smooth_pbvs_controller]: e_fwd=0.087, e_lat=-0.037 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)


[INFO] [1796199063.849067634] [hardware_motor_driver]: Direct serial driver started on /dev/ttyACM0 @ 9600 (tx_hz=10.0, max_vel=18.0 deg/s)

source ~/ros2_ws/install/setup.bash
ros2 topic echo /joint_states --once

WARNING: topic [/joint_states] does not appear to be published yet
Could not determine the type for the passed topic

aruco/detected
/aruco/image
/aruco/marker_pose
/camera/camera/color/camera_info
/camera/camera/color/image_raw
/camera/camera/color/image_raw/compressed
/camera/camera/color/image_raw/compressedDepth
/camera/camera/color/image_raw/theora
/camera/camera/color/metadata
/camera/camera/depth/camera_info
/camera/camera/depth/image_rect_raw
/camera/camera/depth/image_rect_raw/compressed
/camera/camera/depth/image_rect_raw/compressedDepth
/camera/camera/depth/image_rect_raw/theora
/camera/camera/depth/metadata
/camera/camera/extrinsics/depth_to_color
/camera/camera/extrinsics/depth_to_infra1
/camera/camera/extrinsics/depth_to_infra2
/camera/camera/infra1/camera_info
/camera/camera/infra1/image_rect_raw
/camera/camera/infra1/image_rect_raw/compressed
/camera/camera/infra1/image_rect_raw/compressedDepth
/camera/camera/infra1/image_rect_raw/theora
/camera/camera/infra1/metadata
/camera/camera/infra2/camera_info
/camera/camera/infra2/image_rect_raw
/camera/camera/infra2/image_rect_raw/compressed
/camera/camera/infra2/image_rect_raw/compressedDepth
/camera/camera/infra2/image_rect_raw/theora
/camera/camera/infra2/metadata
/parameter_events
/rosout
/tf_static

source ~/ros2_ws/install/setup.bash
ros2 run pbvs_control pbvs_driver

ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null

source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 node list


pkill -f "sub_serial|serial_node|pbvs_driver" || true
ls -l /dev/ttyACM*

cd ~/ros2_ws
colcon build --packages-select pbvs_control --symlink-install
source install/setup.bash
ros2 run pbvs_control pbvs_driver

lee@lee-550XDA:~/ros2_ws$ cd ~/ros2_ws
colcon build --packages-select pbvs_control --symlink-install
source install/setup.bash
ros2 run pbvs_control pbvs_driver
Starting >>> pbvs_control
Finished <<< pbvs_control [1.02s]

Summary: 1 package finished [1.24s]
[INFO] [1796200650.126342668] [hardware_motor_driver]: Direct serial driver started on /dev/ttyACM0 @ 9600 (tx_hz=10.0, max_vel=18.0 deg/s)


header:
  stamp:
    sec: 1796200967
    nanosec: 866887782
  frame_id: ''
name:
- joint1
- joint2
position:
- -0.0024929046630859375
- 1.5710153579711914
velocity:
- 0.0048847198486328125
- -0.014652252197265625
effort: []
---



source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 topic echo /joint_states --once

----------------------------------------------------
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run pbvs_control pbvs_node --ros-args -p target_dist:=0.10 -p kp:=0.15 -p max_vel_deg_s:=12.0




umble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run pbvs_control pbvs_node --ros-args -p target_dist:=0.10 -p kp:=0.15 -p max_vel_deg_s:=12.0
[INFO] [1796201126.435535200] [smooth_pbvs_controller]: PBVS Controller ready (target=0.10m, max_vel=12.0 deg/s, kp=0.15)
[INFO] [1796201155.723831102] [smooth_pbvs_controller]: e_fwd=0.154, e_lat=-0.058 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201156.323534402] [smooth_pbvs_controller]: e_fwd=0.146, e_lat=-0.047 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201157.223738019] [smooth_pbvs_controller]: e_fwd=0.192, e_lat=-0.057 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201157.823593511] [smooth_pbvs_controller]: e_fwd=0.181, e_lat=-0.026 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201158.324397787] [smooth_pbvs_controller]: e_fwd=0.172, e_lat=-0.001 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201158.923918828] [smooth_pbvs_controller]: e_fwd=0.155, e_lat=0.007 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201159.523581853] [smooth_pbvs_controller]: e_fwd=0.082, e_lat=-0.013 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201160.024306997] [smooth_pbvs_controller]: e_fwd=0.072, e_lat=-0.014 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201160.524606162] [smooth_pbvs_controller]: e_fwd=0.069, e_lat=-0.011 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201161.024758154] [smooth_pbvs_controller]: e_fwd=0.066, e_lat=-0.008 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201161.624550395] [smooth_pbvs_controller]: e_fwd=0.065, e_lat=-0.006 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201162.124905766] [smooth_pbvs_controller]: e_fwd=0.066, e_lat=-0.004 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201162.724785461] [smooth_pbvs_controller]: e_fwd=0.063, e_lat=-0.000 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201163.225199309] [smooth_pbvs_controller]: e_fwd=0.059, e_lat=0.026 | d1=0.0209, d2=-0.0209 -> next=(0.018, 1.550)
[INFO] [1796201164.024626913] [smooth_pbvs_controller]: e_fwd=0.069, e_lat=0.055 | d1=0.0209, d2=0.0020 -> next=(0.018, 1.573)
[INFO] [1796201172.623662712] [smooth_pbvs_controller]: e_fwd=0.098, e_lat=0.063 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.016)
[INFO] [1796201173.124373768] [smooth_pbvs_controller]: e_fwd=0.071, e_lat=0.014 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.016)
[INFO] [1796201173.624492618] [smooth_pbvs_controller]: e_fwd=0.072, e_lat=-0.033 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.025)
[INFO] [1796201174.224861444] [smooth_pbvs_controller]: e_fwd=0.071, e_lat=-0.044 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.025)
[INFO] [1796201174.824053479] [smooth_pbvs_controller]: e_fwd=0.066, e_lat=-0.042 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.025)
[INFO] [1796201175.424439486] [smooth_pbvs_controller]: e_fwd=0.065, e_lat=-0.041 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.025)
[INFO] [1796201176.724288948] [smooth_pbvs_controller]: e_fwd=0.106, e_lat=-0.074 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.025)
[INFO] [1796201177.224414366] [smooth_pbvs_controller]: e_fwd=0.113, e_lat=-0.050 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201177.724593043] [smooth_pbvs_controller]: e_fwd=0.116, e_lat=-0.049 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201178.324519260] [smooth_pbvs_controller]: e_fwd=0.114, e_lat=-0.054 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201179.624543521] [smooth_pbvs_controller]: e_fwd=0.104, e_lat=-0.072 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201180.225022331] [smooth_pbvs_controller]: e_fwd=0.104, e_lat=-0.045 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201180.825030575] [smooth_pbvs_controller]: e_fwd=0.099, e_lat=-0.025 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201181.424315231] [smooth_pbvs_controller]: e_fwd=0.094, e_lat=-0.002 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201182.024283651] [smooth_pbvs_controller]: e_fwd=0.089, e_lat=0.019 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201182.524538994] [smooth_pbvs_controller]: e_fwd=0.082, e_lat=0.037 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201183.024689163] [smooth_pbvs_controller]: e_fwd=0.080, e_lat=0.051 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201183.624667387] [smooth_pbvs_controller]: e_fwd=0.085, e_lat=0.033 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201184.224071349] [smooth_pbvs_controller]: e_fwd=0.122, e_lat=-0.006 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201184.724236362] [smooth_pbvs_controller]: e_fwd=0.149, e_lat=-0.033 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201185.324215675] [smooth_pbvs_controller]: e_fwd=0.204, e_lat=-0.044 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201185.825207381] [smooth_pbvs_controller]: e_fwd=0.242, e_lat=-0.054 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201186.424339671] [smooth_pbvs_controller]: e_fwd=0.249, e_lat=-0.047 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201186.925195131] [smooth_pbvs_controller]: e_fwd=0.246, e_lat=-0.052 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201187.524287949] [smooth_pbvs_controller]: e_fwd=0.214, e_lat=-0.077 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201188.124317810] [smooth_pbvs_controller]: e_fwd=0.205, e_lat=-0.090 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201188.624491106] [smooth_pbvs_controller]: e_fwd=0.211, e_lat=-0.066 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201189.224483560] [smooth_pbvs_controller]: e_fwd=0.221, e_lat=-0.033 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201189.823722875] [smooth_pbvs_controller]: e_fwd=0.218, e_lat=0.003 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201190.323915322] [smooth_pbvs_controller]: e_fwd=0.210, e_lat=0.025 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201190.824474114] [smooth_pbvs_controller]: e_fwd=0.202, e_lat=0.044 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201191.424136624] [smooth_pbvs_controller]: e_fwd=0.190, e_lat=0.066 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201192.024675294] [smooth_pbvs_controller]: e_fwd=0.178, e_lat=0.082 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201192.524839048] [smooth_pbvs_controller]: e_fwd=0.177, e_lat=0.078 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201193.123631413] [smooth_pbvs_controller]: e_fwd=0.180, e_lat=0.069 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201193.624539012] [smooth_pbvs_controller]: e_fwd=0.181, e_lat=0.062 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201194.223693041] [smooth_pbvs_controller]: e_fwd=0.185, e_lat=0.053 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201194.823600091] [smooth_pbvs_controller]: e_fwd=0.188, e_lat=0.041 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201195.323608324] [smooth_pbvs_controller]: e_fwd=0.193, e_lat=0.026 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201195.923639584] [smooth_pbvs_controller]: e_fwd=0.199, e_lat=0.012 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201196.523639006] [smooth_pbvs_controller]: e_fwd=0.201, e_lat=0.005 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201197.024616747] [smooth_pbvs_controller]: e_fwd=0.205, e_lat=-0.003 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201197.624646228] [smooth_pbvs_controller]: e_fwd=0.208, e_lat=-0.010 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201198.124747585] [smooth_pbvs_controller]: e_fwd=0.207, e_lat=-0.010 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201198.724429788] [smooth_pbvs_controller]: e_fwd=0.202, e_lat=-0.007 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201199.224505797] [smooth_pbvs_controller]: e_fwd=0.196, e_lat=-0.006 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201199.823913612] [smooth_pbvs_controller]: e_fwd=0.196, e_lat=-0.007 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201200.324433742] [smooth_pbvs_controller]: e_fwd=0.199, e_lat=-0.007 | d1=0.0209, d2=-0.0209 -> next=(0.023, -0.021)
[INFO] [1796201200.923537969] [smooth_pbvs_controller]: e_fwd=0.200, e_lat=0.007 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201201.423551687] [smooth_pbvs_controller]: e_fwd=0.203, e_lat=0.013 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201202.023549900] [smooth_pbvs_controller]: e_fwd=0.207, e_lat=0.027 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201202.523706281] [smooth_pbvs_controller]: e_fwd=0.206, e_lat=0.042 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201203.024208786] [smooth_pbvs_controller]: e_fwd=0.203, e_lat=0.053 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201203.623632313] [smooth_pbvs_controller]: e_fwd=0.198, e_lat=0.072 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201204.223921772] [smooth_pbvs_controller]: e_fwd=0.191, e_lat=0.092 | d1=-0.0209, d2=0.0209 -> next=(-0.018, 0.021)
[INFO] [1796201205.423505690] [smooth_pbvs_controller]: e_fwd=0.180, e_lat=0.101 | d1=-0.0209, d2=0.0209 -> next=(0.006, 0.016)
[INFO] [1796201206.124298828] [smooth_pbvs_controller]: e_fwd=0.128, e_lat=0.011 | d1=0.0209, d2=-0.0209 -> next=(0.079, -0.063)
[INFO] [1796201206.624347506] [smooth_pbvs_controller]: e_fwd=0.129, e_lat=-0.000 | d1=0.0209, d2=-0.0209 -> next=(0.072, -0.038)
[INFO] [1796201207.124386064] [smooth_pbvs_controller]: e_fwd=0.135, e_lat=0.007 | d1=0.0209, d2=-0.0209 -> next=(0.072, -0.038)


source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 node list
ros2 topic info /joint_trajectory_controller/joint_trajectory -v




aruco_detector_node_realsense
/camera/camera
/hardware_motor_driver
/rqt_gui_cpp_node_12284
/smooth_pbvs_controller
Type: trajectory_msgs/msg/JointTrajectory

Publisher count: 1

Node name: smooth_pbvs_controller
Node namespace: /
Topic type: trajectory_msgs/msg/JointTrajectory
Endpoint type: PUBLISHER
GID: 01.0f.ee.26.58.35.88.fc.00.00.00.00.00.00.14.03.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): UNKNOWN
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Subscription count: 1

Node name: hardware_motor_driver
Node namespace: /
Topic type: trajectory_msgs/msg/JointTrajectory
Endpoint type: SUBSCRIPTION
GID: 01.0f.ee.26.64.35.e4.c7.00.00.00.00.00.00.11.04.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): UNKNOWN
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite
