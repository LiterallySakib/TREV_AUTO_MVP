import rclpy
from fsds_perception_msgs.msg import GroundFiltered
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

from fsds_perception.topics import LIDAR_GROUND_FILTERED, LIDAR_POINTS


class GroundFiltering(Node):
    def __init__(self):
        super().__init__('ground_filtering')
        self._pub = self.create_publisher(GroundFiltered, LIDAR_GROUND_FILTERED, 10)
        self.create_subscription(PointCloud2, LIDAR_POINTS, self._on_cloud, 10)

    def _on_cloud(self, _msg: PointCloud2):
        # RANSAC ground removal.
        self._pub.publish(GroundFiltered())


def main(args=None):
    rclpy.init(args=args)
    node = GroundFiltering()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

#------------------------------------------------old------------------------------------------

# import open3d as o3d
# import numpy as np


# # ============================================================
# # 1. LOAD LiDAR DATA
# # ============================================================

# # Read binary data as 32-bit floating-point numbers
# data = np.fromfile("cfs_vargarda8/points/0000001.bin", dtype=np.float32)

# # Each row contains [x, y, z, intensity]
# data = data.reshape(-1, 4)

# # Extract XYZ coordinates from every row
# # We do not need intensity for ground filtering
# points = data[:, :3]

# # Initialize an empty Open3D point cloud
# pcd = o3d.geometry.PointCloud()

# # Convert NumPy coordinates into Open3D points
# pcd.points = o3d.utility.Vector3dVector(points)

# print("Original point count:", len(pcd.points))


# # ============================================================
# # 2. VOXEL DOWNSAMPLING
# # ============================================================

# # Divide the 3D space into small 5 cm cubes.
# # Replace the points inside each occupied cube
# # with their average position.
# #
# # This reduces the number of points and improves speed.

# pcd = pcd.voxel_down_sample(voxel_size=0.05)

# print("Downsampled point count:", len(pcd.points))


# # ============================================================
# # 3. RANSAC PLANE SEGMENTATION
# # ============================================================

# # RANSAC repeatedly selects 3 random points.
# # It uses these points to construct a candidate plane.
# #
# # Points within 5 cm of the plane are considered inliers.
# # The plane with the strongest support is selected.

# plane_model, inliers = pcd.segment_plane(
#     distance_threshold=0.05,
#     ransac_n=3,
#     num_iterations=1000
# )


# # ============================================================
# # 4. EXTRACT THE PLANE EQUATION
# # ============================================================

# # The equation of a plane is:
# #
# # ax + by + cz + d = 0
# #
# # a, b, c represent the components of the normal vector.
# # d represents the plane's offset.

# a, b, c, d = plane_model

# # Create the normal vector
# normal = np.array([a, b, c])

# # Calculate the magnitude of the normal vector
# magnitude = np.linalg.norm(normal)

# # Normalize the plane coefficients
# normal = normal / magnitude
# d = d / magnitude

# # Make sure the normal vector points upwards.
# # Assumes positive Z represents the upward direction.
# if normal[2] < 0:
#     normal = -normal
#     d = -d

# print("Plane normal:", normal)
# print("Plane offset:", d)


# # ============================================================
# # 5. CHECK IF THE PLANE IS ACTUALLY GROUND
# # ============================================================

# # The expected ground normal is approximately [0, 0, 1].
# up_vector = np.array([0, 0, 1])

# # Calculate the dot product between the two unit vectors.
# # A value close to 1 means the plane is nearly horizontal.
# alignment = np.dot(normal, up_vector)

# # Convert the dot product into an angle in degrees.
# angle = np.degrees(
#     np.arccos(np.clip(alignment, -1, 1))
# )

# print("Ground inclination:", angle, "degrees")

# # Reject planes tilted more than 20 degrees.
# # This prevents accidentally removing a vertical wall.
# if angle > 20:
#     raise ValueError("Detected plane is not ground!")


# # ============================================================
# # 6. SEPARATE GROUND AND NON-GROUND POINTS
# # ============================================================

# # Inliers are the indices of points belonging to the plane.
# ground_cloud = pcd.select_by_index(inliers)

# # invert=True selects everything except the inliers.
# non_ground_cloud = pcd.select_by_index(
#     inliers,
#     invert=True
# )

# print("RANSAC ground points:", len(ground_cloud.points))

# print("Remaining points:", len(non_ground_cloud.points))


# # ============================================================
# # 7. ADDITIONAL SIGNED-DISTANCE FILTERING
# # ============================================================

# # Convert the remaining points into a NumPy matrix.
# points = np.asarray(non_ground_cloud.points)

# # Calculate the signed distance from every point to the plane.
# #
# # Distance = (n dot p) + d
# #
# # We already normalized the plane coefficients in Step 4.
# #
# # Positive distance = above the plane
# # Negative distance = below the plane
# # Zero distance     = on the plane
# #
# # The @ operator performs matrix multiplication.

# distances = points @ normal + d

# # Keep only points more than 10 cm above the ground.
# #
# # This removes additional ground points that RANSAC missed
# # as well as points below the estimated ground plane.

# filtered_points = points[distances > 0.10]

# # Create a new Open3D point cloud for the filtered points.
# filtered_cloud = o3d.geometry.PointCloud()

# filtered_cloud.points = o3d.utility.Vector3dVector(
#     filtered_points
# )

# print("Final point count:", len(filtered_cloud.points))


# # ============================================================
# # 8. COLOR THE POINT CLOUDS
# # ============================================================

# # Open3D uses RGB values between 0 and 1.

# # Original point cloud = gray
# pcd.paint_uniform_color([0.5, 0.5, 0.5])

# # Detected ground = red
# ground_cloud.paint_uniform_color([1, 0, 0])

# # RANSAC remaining points = blue
# non_ground_cloud.paint_uniform_color([0, 0, 1])

# # Final filtered points = green
# filtered_cloud.paint_uniform_color([0, 1, 0])


# # ============================================================
# # 9. VISUALIZE EACH STAGE
# # ============================================================

# # Close each visualization window to open the next one.

# # Original downsampled point cloud
# o3d.visualization.draw_geometries(
#     [pcd],
#     window_name="1. Original Point Cloud"
# )

# # Ground detected by RANSAC
# o3d.visualization.draw_geometries(
#     [ground_cloud, non_ground_cloud],
#     window_name="2. RANSAC Segmentation"
# )

# # Remaining points after RANSAC
# o3d.visualization.draw_geometries(
#     [non_ground_cloud],
#     window_name="3. RANSAC Ground Removal"
# )

# # Remaining points after additional filtering
# o3d.visualization.draw_geometries(
#     [filtered_cloud],
#     window_name="4. Final Ground Filtering"
# )


# # ============================================================
# # 10. SAVE THE FILTERED POINT CLOUD
# # ============================================================

# o3d.io.write_point_cloud(
#     "filtered_cloud.pcd",
#     filtered_cloud
# )
