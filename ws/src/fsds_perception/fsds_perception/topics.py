"""Topic names for the perception graph.

Sensor inputs are the topics fsds_ros2_bridge already publishes.
Every later arrow is std_msgs/Empty until the message formats are chosen.

LiDAR (hardware node omitted; Lidar1 stands in for the VLP-32C):
  /lidar/Lidar1                         PointCloud2
    -> ground_filtering
  /perception/lidar/ground_filtered     Empty
    -> cone_filtering
  /perception/lidar/cone_filtered       Empty
    -> cone_reconstruction
  /perception/lidar/cones               Empty

Mono (hardware node omitted; cam1 stands in for the Point Grey):
  /fsds/cam1/image_color                Image
    -> mono_pipeline          YOLOv8, RektNet, PnP
  /perception/mono/cones                Empty

Stereo (hardware node omitted; cam1 + cam2 are the pair):
  /fsds/cam1/image_color                Image
  /fsds/cam2/image_color                Image
    -> stereo_pipeline        SIFT, ZED SDK
  /perception/stereo/cones              Empty

Late fusion:
  the three */cones topics
    -> ekf_slam
  /perception/ekf/cones                 Empty
    -> cone_output          3D cone coordinates + color
  /control_command                      fs_msgs/ControlCommand
    advertised for later planning; nothing is published yet
"""

LIDAR_POINTS = '/lidar/Lidar1'
MONO_IMAGE = '/fsds/cam1/image_color'
STEREO_LEFT = '/fsds/cam1/image_color'
STEREO_RIGHT = '/fsds/cam2/image_color'

LIDAR_GROUND_FILTERED = '/perception/lidar/ground_filtered'
LIDAR_CONE_FILTERED = '/perception/lidar/cone_filtered'
LIDAR_CONES = '/perception/lidar/cones'
MONO_CONES = '/perception/mono/cones'
STEREO_CONES = '/perception/stereo/cones'
EKF_CONES = '/perception/ekf/cones'
CONTROL_COMMAND = '/control_command'
