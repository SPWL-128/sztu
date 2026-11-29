# Maps

Save generated occupancy maps in this directory. For example:

```bash
ros2 run nav2_map_server map_saver_cli -f \
  "$PWD/src/go2_2d_nav/maps/indoor"
```

This creates `indoor.yaml` and `indoor.pgm`. Pass the YAML file to the
localization or navigation launch file with `map:=.../indoor.yaml`.
