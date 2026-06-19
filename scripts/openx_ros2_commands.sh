pkill -f gz
pkill -f parameter_bridge

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
sudo chmod 666 /dev/ttyUSB0


ros2 launch open_manipulator_bringup open_manipulator_x_gazebo.launch.py

ros2 run ros_gz_bridge parameter_bridge \
/table_camera/image@sensor_msgs/msg/Image@gz.msgs.Image \
/table_camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo \
/table_camera/depth_image@sensor_msgs/msg/Image@gz.msgs.Image \
/table_camera/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked

ros2 run rqt_image_view rqt_image_view /table_camera/image

source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 run ros_gz_bridge parameter_bridge \
/table_camera/image@sensor_msgs/msg/Image@gz.msgs.Image \
/table_camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo \
/table_camera/depth_image@sensor_msgs/msg/Image@gz.msgs.Image \
/table_camera/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked \
/world/empty/model/open_manipulator_x/link/gripper_left_link/sensor/left_gripper_contact_sensor/contact@ros_gz_interfaces/msg/Contacts@gz.msgs.Contacts \
/world/empty/model/open_manipulator_x/link/gripper_right_link/sensor/right_gripper_contact_sensor/contact@ros_gz_interfaces/msg/Contacts@gz.msgs.Contacts


#!/bin/bash

source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

sudo chmod 666 /dev/ttyUSB0
echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer

ros2 launch open_manipulator_bringup open_manipulator_x.launch.py \
port_name:=/dev/ttyUSB0 \
init_position:=false
