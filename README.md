# mrs_errorgraph_viewer

### Installing dependencies

```bash
rosdep install --from-paths . --ignore-src -y
```

Or manually:
```bash
sudo apt install libgraphviz-dev libopencv-dev
```

### How to run

```bash
ros2 launch mrs_errorgraph_viewer errorgraph_viewer.launch.py
```

Note: MRS system needs to have errorgraph component integrated.

#### Visualization example
![](.fig/visualization_example.png)
