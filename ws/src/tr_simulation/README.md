# FSDS sensor adapter

Launch with `ros2 launch tr_bringup simulation.launch.py`. The adapter publishes
`/sensors/imu`, `/sensors/gps`, and `/sensors/ground_speed`; the original FSDS
topics are unchanged.

Configuration is loaded at startup from `config/` (restart the adapter after
changing a YAML file):

- `imu_noise.yaml`: startup bias standard deviations and random seed. FSDS
  supplies its own white noise and bias random walk.
- `gps_noise.yaml`: select `gps_noise.profile: standalone` or `rtk`. Each profile
  contains its own white noise and correlated bias parameters. The RTK profile
  approximates fixed-RTK accuracy, not a satellite receiver or correction service.
  `enabled: false` disables added noise, but keeps the native covariance correction.
- `sensor_config.yaml`: mounting positions in metres, roll/pitch/yaw in degrees,
  frame IDs, and additional transport latency in seconds. All default positions
  and orientations are zero relative to `fsds/FSCar` (the simulator's vehicle
  origin). The adapter publishes static transforms to `imu_link`, `gps_link`, and `gss_link`.
  A future nonzero IMU offset uses rotational acceleration estimated from raw
  simulator attitudes; a nonzero GPS offset needs a recent raw IMU attitude.
  IMU vectors and covariance are rotated into the configured sensor frame; GPS
  covariance remains ENU. No ground-truth attitude is published on `/sensors/imu`.
- `sensor_config.yaml` also sets `gss_noise`. The two-axis GSS measures local
  x/y velocity at its mount, including the rotational contribution for an offset
  sensor. Each axis has a fixed scale error per run and independent white noise.
  Set both standard deviations to zero for ideal planar measurements. Fuse only
  linear x/y. Vertical and angular channels contain zero with variance 1e6.

Latency is measured from adapter receipt using a monotonic clock. Original
acquisition timestamps are preserved, and repeated acquisition timestamps are
not published twice. The extra delay is independent of existing bridge latency.
When connecting state estimation to these topics, transform sensor-frame vectors
into the vehicle frame and account for delayed measurements by acquisition time.

All noise and latency values are provisional. The covariance describes marginal
measurement uncertainty, including correlated bias; an estimator with explicit
bias states should model those states separately to avoid counting bias twice.
No artificial GPS signal dropouts, multipath, or fix transitions are simulated.
