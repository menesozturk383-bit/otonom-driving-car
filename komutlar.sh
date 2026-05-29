ros2 run ros_gz_bridge parameter_bridge /cmd_vel@geometry_msgs/msg/Twist@ignition.msgs.Twist
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 1.0}}"



 ros2 run ros_gz_bridge parameter_bridge /front_camera@sensor_msgs/msg/Image@ignition.msgs.Image
 ros2 run rqt_image_view rqt_image_view /front_camera

  ros2 run ros_gz_bridge parameter_bridge /right_camera@sensor_msgs/msg/Image@ignition.msgs.Image
 ros2 run rqt_image_view rqt_image_view /right_camera

 lidar_sensor
 ros2 run ros_gz_bridge parameter_bridge /lidar@sensor_msgs/msg/LaserScan@ignition.msgs.LaserScan
 
 ros2 run ros_gz_bridge parameter_bridge /lidar/points@sensor_msgs/msg/PointCloud2@ignition.msgs.PointCloudPacked