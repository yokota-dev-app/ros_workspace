# traversability_detection specification

## Processing

1. Subscribe to `sensor_msgs/msg/PointCloud2` with SensorDataQoS and retain only finite XYZ points.
2. Optionally estimate a near-horizontal ground plane with PCL RANSAC. The plane normal is constrained around LiDAR +Z.
3. Assign points to XY cells using `floor(x / grid_size)` and `floor(y / grid_size)`.
4. Compute the cell's signed-height minimum and maximum. With a fitted ground plane, include zero (the ground baseline) in this range; without RANSAC, use the cell's raw z range.
5. Classify the full cell as unknown first when it has fewer than `min_points_per_cell` points, or when ground estimation failed while RANSAC is enabled.
6. For sufficiently populated cells with a valid ground reference, mark the full cell as obstacle when its height range is at least `obstacle_height_threshold`; otherwise mark it drivable.
7. Publish the three colored clouds with the input header and frame.

The plane is fitted from the complete finite scan using `SACMODEL_PERPENDICULAR_PLANE`, `SAC_RANSAC`, the configured distance threshold and angle tolerance, and a +Z reference axis. A model is accepted only with four coefficients and at least `ransac_min_inliers`. Failure is explicit in the node log and classifies the entire scan as unknown because traversability cannot be determined.

The default `min_points_per_cell` is 5. This is a configurable density heuristic; tune it together with grid size and the LiDAR's range/resolution.

## Interfaces

| Topic | Type |
|---|---|
| `input_topic` | `sensor_msgs/msg/PointCloud2` |
| `drivable_topic` | `sensor_msgs/msg/PointCloud2` (packed RGB green) |
| `obstacle_topic` | `sensor_msgs/msg/PointCloud2` (packed RGB red) |
| `unknown_topic` | `sensor_msgs/msg/PointCloud2` (packed RGB gray) |

The output includes the original finite point coordinates and uses `PointXYZRGB` fields for RViz's RGB8 color transformer. The algorithm does not infer a driving direction, vehicle footprint, semantic classes, or sensor-to-world transform.

## Failure behavior and constraints

- Invalid/non-positive grid, height, RANSAC thresholds, invalid angle range, or invalid RANSAC counts stop node construction with a fatal error.
- PointCloud2 conversion failure is logged and that scan is skipped.
- Scans with no finite XYZ points are warned and skipped.
- Cells below the point-count threshold are unknown, not automatically treated as obstacles or traversable.
- If RANSAC is enabled but no acceptable ground plane is found, the complete finite scan is published as unknown.
- Grid classification is a geometric heuristic only; green means the cell passed this rule, not that it is guaranteed safe for a vehicle.
