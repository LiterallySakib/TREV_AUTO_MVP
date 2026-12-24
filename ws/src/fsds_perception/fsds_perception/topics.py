"""Topic names for the perception graph.

Sensor inputs are the topics fsds_ros2_bridge already publishes.
Every later arrow has its own message in fsds_perception_msgs. Those files have no fields yet.

LiDAR (hardware node omitted; Lidar1 and Lidar2 stand in for the vehicle lidars):
  /lidar/Lidar1                         PointCloud2
  /lidar/Lidar2                         PointCloud2
    -> lidar_pipeline         RANSAC, DBSCAN, reconstruction
  /perception/lidar/cones               LidarCones
  lidar_pipeline publishes after both lidar topics have arrived.

Mono (hardware node omitted; cam1 stands in for the Point Grey):
  /fsds/cam1/image_color                Image
    -> mono_pipeline          YOLO, RektNet, PnP
  /perception/mono/cones                MonoCones

Stereo (hardware node omitted; cam1 + cam2 are the pair):
  /fsds/cam1/image_color                Image
  /fsds/cam2/image_color                Image
    -> stereo_pipeline        SIFT, ZED SDK
  /perception/stereo/cones              StereoCones

Planning subscribes to every /perception topic above.
"""

LIDAR1_POINTS = '/lidar/Lidar1'
LIDAR2_POINTS = '/lidar/Lidar2'
MONO_IMAGE = '/fsds/cam1/image_color'
STEREO_LEFT = '/fsds/cam1/image_color'
STEREO_RIGHT = '/fsds/cam2/image_color'

LIDAR_CONES = '/perception/lidar/cones'
MONO_CONES = '/perception/mono/cones'
STEREO_CONES = '/perception/stereo/cones'
