# jie_3d_nav core integration

- Upstream: https://github.com/6-robot/jie_3d_nav
- Commit: `995a3a544ce6e7bec6f205569339d5125843d727`
- Package manifests declare MIT; preserved original maintainers and declarations.
- Included: `jie_map_msgs`, PCD importer, occupied markers, `jie_path_node` A*,
  original Qt/VTK `pcd_map_import_gui` and `map_package_manager`.
- Omitted: Odin hardware, D1 controller, other map editors, web viewer, example maps.

Adaptations: optional GUI/headless ROS 2 import launch, 10 cm map resolution, A1 body height
and clearance, measured floor support, bounded stair steps, diagonal corner
checks, bounded goal snapping, empty path on failure, CPU preprocessing limits.
The GUI has separate manual planning and localized navigation modes. Navigation
goals go to `/navigation/goal`; the existing coordinator chooses the estimated
start and transforms the resulting jie path for EGO. GUI picking is bounded to
nearby same-floor body centres. Merged OctoMap leaves are expanded only in the
display copy, preserving the original CUBE_LIST interface for the GUI and saver.
Traversable display candidates come from measured surfaces, retaining all floors.
`quadruped_mode=false` retains the upstream traversability method for comparison.
