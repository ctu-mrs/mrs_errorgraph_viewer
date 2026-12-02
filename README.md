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

#### Visualization example
![](.fig/visualization_example.png)
