"""Persistent GTSAM process. Only finite numeric data crosses the Python version boundary."""
import json
from pathlib import Path
import sys

from gtsam.symbol_shorthand import X
import yaml

from .cone_observation import ConeObservation
from .graph_slam import GraphSLAM
from .odometry import MAX_TRAIL_POSES
from .pose2d import Pose2D


def main():
    config = yaml.safe_load(Path(sys.argv[1]).read_text())
    graph = GraphSLAM(config)
    colors = {}
    print('ready', flush=True)
    for line in sys.stdin:
        dt, delta, variances, cones, reset, history = json.loads(line)
        if reset:
            graph = GraphSLAM(config)
            colors.clear()
        if dt > 0:
            graph.add_odometry(Pose2D(*delta), dt, variances)
        if cones is not None:
            associations = graph.add_observations([ConeObservation(x, y) for x, y, _ in cones])
            for match in associations:
                if match.status == 'new':
                    colors[match.landmark_id] = cones[match.observation_index][2]
        graph.update_isam()
        pose = graph.get_pose_estimate()
        landmarks = [[float(x), float(y), colors[i]]
                     for i, (x, y) in graph.get_landmark_estimates().items()]
        # Re-read optimized poses so graph corrections also move the past trajectory.
        if graph.map_frozen:
            # Keep the final path available even if the viewer connects later.
            history = min(graph.pose_index + 1, MAX_TRAIL_POSES)
        trail = []
        for i in range(graph.pose_index + 1 - history, graph.pose_index + 1):
            p = graph.initial.atPose2(X(i))
            trail.append([p.x(), p.y(), p.theta()])
        print(json.dumps([[pose.x(), pose.y(), pose.theta()], graph.pose_covariance().tolist(),
                          landmarks, graph.map_frozen, trail], allow_nan=False), flush=True)
        if graph.map_frozen:
            return


if __name__ == '__main__':
    main()
