# ndt_matching

The NDT implementation uses the OpenMP-enabled `pclomp` library, included as a
workspace submodule. Initialize it after cloning:

```bash
git submodule update --init --recursive
```

Build `pclomp` and its dependent node in order:

```bash
colcon build --base-paths src --packages-up-to ndt_matching \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

The launch files default to the stable `DIRECT7` search method and eight
OpenMP threads. To try the faster, less stable `DIRECT1` method:

```bash
ros2 launch ndt_matching ndt_matching.launch.py ndt_search_method:=DIRECT1
```

Use `ndt_num_threads:=N` to change the number of OpenMP threads.
