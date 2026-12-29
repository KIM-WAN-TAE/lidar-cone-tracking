[한국어](README.md) · **English**　 /　[All projects](https://github.com/KIM-WAN-TAE/KIM-WAN-TAE/blob/main/README.en.md)　 /　[CI](https://github.com/KIM-WAN-TAE/lidar-cone-tracking/actions/workflows/checks.yml)

# LiDAR cone tracking

Pairing left and right cones by index can produce a sudden kink when one boundary disappears. This MACARON experiment uses a single visible boundary to estimate a path through partial observations.

<img src="docs/portfolio/cone-observations.png" alt="Detected cones and RViz markers from the project" width="640">

The original project view pairs camera detections with RViz markers. The geometry code below starts with cone coordinates. The next figure isolates what happens when one boundary disappears.

![Synthetic track with a partial and a missing right side](track-example.png)

[Recreate the figure](plot_example.py) with Matplotlib. Both panels use the same longer boundary. The isolated point above it is rejected.

## System architecture

The ROS adapter publishes a path for inspection in RViz. Geometry can be tested with plain coordinate pairs, independently of the sensor driver.

[![Reconstructing a cone track](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TD
A["LiDAR clusters"] --> B["Cone centroids on /cone"]
B --> C["Forward filter and side split"]
C --> D["Fit each boundary with RANSAC"]
D --> E{"Any usable boundary?"}
E -->|Yes| F["Offset the longer edge inward"]
E -->|No| G["Delete stale markers"]
F --> H["/marker_array"]
G --> H
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Cluster extraction](z_lidar_cone_detection.py) | Labeled points | Reduce each eligible group to a centroid. Verify label layout before using a different driver. |
| [Geometry](track_geometry.py) | Left and right coordinate lists | Reject outliers and offset along the local normal. A missing side does not require synthetic cone pairs. |
| [ROS adapter](track_node.py) | PointCloud on `/cone` | Publish MarkerArray on `/marker_array`. Empty point sets produce DELETE markers. |

## A one-sided track

With a straight boundary 1.5 m from the center, all three lateral coordinates return to zero.

```bash
python3 - <<'PY'
from track_geometry import centerline
print(centerline([(1, 1.5), (2, 1.5), (3, 1.5)], []))
PY
```

```text
[[1.0, 0.0], [2.0, 0.0], [3.0, 0.0]]
```

## From points to a path

1. [Cluster extraction](z_lidar_cone_detection.py) reads the final label channel and computes centroids of clusters with less than 1 m of height variation.
2. The [ROS adapter](track_node.py) separates points 0.2–5 m ahead by lateral position. Marker colors encode the side of the track.
3. [Geometry](track_geometry.py) removes duplicates and uses a 0.3 m perpendicular RANSAC threshold. It offsets the longer observed edge 1.5 m along the inward normal to the local tangent.
4. If both fits disappear, the node clears its markers. [Bounded A*](path_planner.py) is a separate detour experiment.

## Evidence and limits

The team qualified for the 2024 student vehicle competition final in fifth place out of 42 teams. The synthetic tests cover missing boundaries, outliers, empty inputs and termination when a goal is unreachable. Replaying the event would require the sensor logs and vehicle controller.

With a ROS 1 `sensor_msgs/PointCloud` stream on `/cone`, run `python3 track_node.py` and inspect `/marker_array` in RViz. A single straight-line fit can miss tight curves. This node publishes visualization markers only.

## Local checks

```bash
python3 -m unittest discover -s tests -v
```
