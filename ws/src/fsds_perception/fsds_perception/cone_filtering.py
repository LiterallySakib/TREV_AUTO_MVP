import rclpy
from fsds_perception_msgs.msg import ConeFiltered, GroundFiltered
from rclpy.node import Node

from fsds_perception.topics import LIDAR_CONE_FILTERED, LIDAR_GROUND_FILTERED


class ConeFiltering(Node):
    def __init__(self):
        super().__init__('cone_filtering')
        self._pub = self.create_publisher(ConeFiltered, LIDAR_CONE_FILTERED, 10)
        self.create_subscription(GroundFiltered, LIDAR_GROUND_FILTERED, self._on_cloud, 10)

    def _on_cloud(self, _msg: GroundFiltered):
        # DBSCAN cone clustering.
        self._pub.publish(ConeFiltered())


def main(args=None):
    rclpy.init(args=args)
    node = ConeFiltering()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


#----------------------------------------OLD--------------------------------------------

# import open3d as o3d
# import numpy as np


# # ============================================================
# # 1. LOAD LiDAR DATA
# # ============================================================

# # Read the binary file containing LiDAR points.
# data = np.fromfile(r"cfs_vargarda8\points\0000001.bin", dtype=np.float32)

# # Each row contains [x, y, z, intensity].
# data = data.reshape(-1, 4)

# # Extract only the XYZ coordinates.
# points = data[:, :3]

# # Create an Open3D point cloud.
# pcd = o3d.geometry.PointCloud()
# pcd.points = o3d.utility.Vector3dVector(points)

# print("Original points:", len(pcd.points))


# # ============================================================
# # 2. VOXEL DOWNSAMPLING
# # ============================================================

# # Reduce the number of points using 5 cm cubes.
# pcd = pcd.voxel_down_sample(voxel_size=0.05)

# print("Downsampled points:", len(pcd.points))


# # ============================================================
# # 3. RANSAC GROUND PLANE DETECTION
# # ============================================================

# # Find the dominant plane in the point cloud.
# plane_model, inliers = pcd.segment_plane(
#     distance_threshold=0.05,
#     ransac_n=3,
#     num_iterations=1000
# )

# # Extract the plane equation:
# # ax + by + cz + d = 0
# a, b, c, d = plane_model

# # Construct the normal vector.
# normal = np.array([a, b, c])

# # Normalize the plane coefficients.
# magnitude = np.linalg.norm(normal)

# normal = normal / magnitude
# d = d / magnitude

# # Make sure the normal points upwards.
# if normal[2] < 0:
#     normal = -normal
#     d = -d

# # Check that the plane is approximately horizontal.
# up_vector = np.array([0, 0, 1])

# alignment = np.dot(normal, up_vector)

# angle = np.degrees(
#     np.arccos(np.clip(alignment, -1, 1))
# )

# if angle > 20:
#     raise ValueError("Detected plane is not ground!")

# # Remove the points belonging to the ground plane.
# non_ground_cloud = pcd.select_by_index(
#     inliers,
#     invert=True
# )


# # ============================================================
# # 4. ADDITIONAL GROUND FILTERING
# # ============================================================

# # Convert Open3D points into a NumPy array.
# points = np.asarray(non_ground_cloud.points)

# # Calculate the signed distance of each point
# # from the estimated ground plane.
# distances = points @ normal + d

# # Keep points more than 10 cm above the ground.
# filtered_points = points[distances > 0.10]

# # Convert back into an Open3D point cloud.
# filtered_cloud = o3d.geometry.PointCloud()

# filtered_cloud.points = o3d.utility.Vector3dVector(
#     filtered_points
# )

# print("Points after ground removal:",
#       len(filtered_cloud.points))

# if len(filtered_cloud.points) == 0:
#     raise ValueError("No points remain after ground filtering!")

# # Visualize the points before clustering.
# filtered_cloud.paint_uniform_color([0.5, 0.5, 0.5])

# o3d.visualization.draw_geometries(
#     [filtered_cloud],
#     window_name="Before DBSCAN"
# )


# # ============================================================
# # 5. DBSCAN CLUSTERING
# # ============================================================

# # eps:
# # Maximum distance used to define a point's neighborhood.
# #
# # min_points:
# # Minimum number of points in a neighborhood
# # for a point to become a core point.
# #
# # DBSCAN expands clusters by connecting nearby core points
# # and including their neighboring border points.

# labels = np.array(
#     filtered_cloud.cluster_dbscan(
#         eps=0.25,
#         min_points=4,
#         print_progress=True
#     )
# )

# # Each point now has a cluster label.
# #
# # Example:
# # labels = [0, 0, 1, 1, 1, -1, 2, 2]
# #
# #  0 = Cluster 0
# #  1 = Cluster 1
# #  2 = Cluster 2
# # -1 = Noise (does not belong to any cluster)

# # Cluster labels start at zero.
# # Therefore, the number of clusters is max_label + 1.
# max_label = labels.max()
# num_clusters = max_label + 1

# print("Number of clusters:", num_clusters)

# # Count points classified as noise.
# noise_count = np.sum(labels == -1)

# print("Noise points:", noise_count)


# # ============================================================
# # 6. ASSIGN COLORS TO EACH CLUSTER
# # ============================================================

# # Create an empty color matrix.
# #
# # Every point gets three values: [R, G, B].
# #
# # Number of rows = number of points.
# # Number of columns = 3.

# colors = np.zeros((len(labels), 3))

# # Initialize a random number generator.
# # The seed makes the colors reproducible.
# rng = np.random.default_rng(42)

# # Generate a different random RGB color for each cluster.
# cluster_colors = rng.random((num_clusters, 3))

# # Loop through every cluster.
# for cluster_id in range(num_clusters):

#     # Find the points belonging to this cluster
#     # and give them the same color.
#     colors[labels == cluster_id] = cluster_colors[cluster_id]

# # Color noise points gray.
# colors[labels == -1] = [0.5, 0.5, 0.5]

# # Assign the colors to the Open3D point cloud.
# filtered_cloud.colors = o3d.utility.Vector3dVector(colors)

# # Visualize the DBSCAN results.
# o3d.visualization.draw_geometries(
#     [filtered_cloud],
#     window_name="DBSCAN Clusters"
# )


# # ============================================================
# # 7. REMOVE NOISE POINTS
# # ============================================================

# # Find the indices of all points that have a valid
# # cluster label.
# valid_indices = np.where(labels != -1)[0]

# # Keep only the points belonging to clusters.
# clustered_cloud = filtered_cloud.select_by_index(
#     valid_indices.tolist()
# )

# print("Points after noise removal:",
#       len(clustered_cloud.points))


# # ============================================================
# # 8. CALCULATE CLUSTER CENTROIDS
# # ============================================================

# # Convert the filtered point cloud into a NumPy array.
# points = np.asarray(filtered_cloud.points)

# # Create an empty list to store the cluster centers.
# centroids = []

# for cluster_id in range(num_clusters):

#     # Extract all points belonging to this cluster.
#     cluster_points = points[labels == cluster_id]

#     # Calculate the average X, Y and Z coordinates.
#     #
#     # axis=0 means calculate the average of each column.
#     centroid = np.mean(cluster_points, axis=0)

#     # Store the centroid in our list.
#     centroids.append(centroid)

#     print(
#         "Cluster:", cluster_id,
#         "Points:", len(cluster_points),
#         "Centroid:", centroid
#     )


# # ============================================================
# # 9. VISUALIZE CENTROIDS
# # ============================================================

# # Create a list containing everything we want to visualize.
# geometries = [clustered_cloud]

# # Create a red sphere at the center of each cluster.
# for centroid in centroids:

#     sphere = o3d.geometry.TriangleMesh.create_sphere(
#         radius=0.08
#     )

#     # Move the sphere from the origin to the centroid.
#     sphere.translate(centroid)

#     # Color the sphere red.
#     sphere.paint_uniform_color([1, 0, 0])

#     # Calculate normals for proper lighting.
#     sphere.compute_vertex_normals()

#     # Add the sphere to our visualization list.
#     geometries.append(sphere)

# # Display the clusters and their centroids.
# o3d.visualization.draw_geometries(
#     geometries,
#     window_name="DBSCAN Cluster Centroids"
# )


# # ============================================================
# # 10. SAVE RESULTS
# # ============================================================

# # Save the clustered point cloud without noise.
# o3d.io.write_point_cloud(
#     "clustered_cloud.pcd",
#     clustered_cloud
# )

# # Save the XYZ coordinates of each cluster centroid.
# np.save(
#     "centroids.npy",
#     np.asarray(centroids).reshape(-1, 3)
# )

# print("DBSCAN complete!")
