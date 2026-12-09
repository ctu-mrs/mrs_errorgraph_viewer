# mrs_errorgraph_viewer

### Installing dependencies

```bash
rosdep install --from-paths . --ignore-src -y
```

Or manually:
```bash
sudo apt install graphviz libopencv-dev
```

### How to run

```bash
ros2 launch mrs_errorgraph_viewer errorgraph_viewer.launch.py
```

Needs DiagnosticsManager (mrs_uav_managers) running on the UAV; it draws the graph DiagnosticsManager publishes on `diagnostics_manager/errorgraph`.

Launch arguments: `uav_name` (default `$UAV_NAME`), `use_sim_time` (default `$USE_SIM_TIME`). Keys `+` / `-` zoom the image, `=` resets the zoom.

#### What it shows

- a cluster per node, nested by the `/`-separated parts of the component; a component that is a cluster (e.g. `gps_baro` with `gps_baro/lat_gps`) shows its status in the cluster label
- each element: its age (time since its last report) and its errors; a topic: who is expected to publish it
- red: errors or not reported yet, dashed: not reporting, box / thick border: waits for nothing (a cause), diamond: a topic, arrow: "waiting for"

#### Visualization example
![](.fig/visualization_example.png)
