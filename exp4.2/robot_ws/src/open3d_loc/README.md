# Open3D localization for the A1 simulation

CPU ROS 2 Humble integration of seeded multi-scale ICP against a PCD map.
See [deployment and usage](../../docs/pcd_navigation.md) and [source provenance](UPSTREAM.md).

Inputs: `/Odometry`, `/cloud_registered`, `/initialpose`.
Outputs: `/localization_ready`, `/localization_3d`, `/baselink2map`, `/odom2map`,
`/navigation/odometry`; estimated TF chain `map -> camera_init -> body -> nav_base`.
The `body -> nav_base` extrinsic compensates the A1 pitched Livox IMU.

This is map localization with an initial estimate, not a guaranteed blind global
search. Supply XYZ and heading when starting away from the mapping origin or
on another floor. A failed or stale registration must not drive navigation.

Use the Ubuntu `libopen3d-dev` package; CUDA and pip Open3D are unnecessary.
