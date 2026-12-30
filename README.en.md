[한국어](README.md) · **English**　 /　[All projects](https://github.com/KIM-WAN-TAE?tab=repositories)　 /　[CI](https://github.com/KIM-WAN-TAE/lidar-cone-tracking/actions/workflows/checks.yml)

# LiDAR cone tracking

## When to use it

When cones on one side of a track disappear, this node estimates the centerline from the visible side. It consumes labeled LiDAR points and publishes a path and target for RViz.

> **Example** · On a straight 3 m track, left cones at y = 1.5 m give a centerline at y = 0 after a 1.5 m inward shift. On a bend the shift is perpendicular to the local track direction.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Extract](z_lidar_cone_detection.py#L19-L33) | Find the centers of clusters shorter than 1 m and keep points 0.2–5 m ahead. |
| [Fit each side](track_geometry.py#L7-L24) | RANSAC tries candidate lines and rejects points too far from a line. Each side is fitted independently. |
| [Recover the path](track_geometry.py#L27-L46) | Offset the edge with the longer visible span. If both disappear, delete stale path and target markers. |

**My contribution** · I implemented single-boundary recovery so the planner can work without matched cone pairs. The node visualizes the result and sends no steering commands.

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.md#시스템-아키텍처) · **English**

The node takes the longer visible boundary and **offsets it 1.5 m inward**. This works with a single row of cones. If both rows disappear, the node clears the previous path and target from RViz.

[![LiDAR · Estimating a centerline from one cone boundary](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Extract candidates** · Group points by the last channel of `object3D`. Send centroids of clusters under 1 m tall to `/cone` and keep those 0.2–5 m ahead.
2. **Choose a boundary** · Split the cones by side. RANSAC retains points near a candidate line on each side. Compare the lengths traced through the retained points and use the longer edge.
3. **Compute the target** · Estimate local direction from neighboring points and shift inward by 1.5 m along the normal. Choose the first path point at or beyond the look-ahead distance, falling back to the last point.
4. **Refresh the display** · Publish markers on `/marker_array`. If neither boundary is usable, delete the previous path and target so stale guidance disappears. Steering belongs to a separate controller.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

```mermaid
flowchart TB
    A(["object3D · PointCloud · The last channel identifies each cluster"])
    B["ConeDetection · Keep centers of clusters under 1 m tall"]
    C["MissionTracking.point_callback · Keep cones 0.2 to 5 m ahead"]
    D["Fit left edge · RANSAC · 0.2 &lt; y &lt; 3 m"]
    E["Fit right edge · RANSAC · −3 &lt; y &lt; −0.2 m"]
    F{"centerline() · Which fitted edge spans farther?"}
    G["Shift toward the center · half_width = 1.5 m"]
    H(["No usable edge · Clear the old path and target"])
    I(["/marker_array · MarkerArray · ADD / DELETE"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class B,C,D,E,G operation
    classDef decision fill:#fff5dc,stroke:#b7761a,color:#7a4505,stroke-width:2px
    class F,H decision
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class I result
    A -->|"cluster labels"| B
    B -->|"/cone"| C
    C -->|"y &gt; 0"| D
    C -->|"y &lt; 0"| E
    D -->|"left inliers"| F
    E -->|"right inliers"| F
    F -->|"usable edge"| G
    F -->|"neither side"| H
    G -->|"path · target"| I
    H -->|"clear empty layers"| I
```

</details>

<details>
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Cluster extraction](z_lidar_cone_detection.py) | Labeled points | Reduce each eligible group to a centroid. Verify label layout before using a different driver. |
| [Geometry](track_geometry.py) | Left and right coordinate lists | Reject outliers and offset along the local normal. A missing side does not require synthetic cone pairs. |
| [ROS adapter](track_node.py) | PointCloud on `/cone` | Publish MarkerArray on `/marker_array`. Empty point sets produce DELETE markers. |

[`z_lidar_cone_detection.py`](z_lidar_cone_detection.py) · [`track_geometry.py`](track_geometry.py) · [`track_node.py`](track_node.py)

</details>

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch main --single-branch https://github.com/KIM-WAN-TAE/lidar-cone-tracking.git
cd lidar-cone-tracking
```

</details>

**Python 3.12** · From the repository root

```bash
python3 -m unittest discover -s tests -v
```

Expect `OK` after 5 tests. The one-sided example below produces zero lateral offset at all three points.

### Run the full workflow

Replay labeled `object3D` points under ROS 1. Run `python3 z_lidar_cone_detection.py` and `python3 track_node.py` in separate terminals, then inspect `/marker_array` in RViz.

## Reference image

<img src="docs/portfolio/cone-observations.png" alt="Detected cones and RViz markers from the project" width="640">

The original project view pairs camera detections with RViz markers. The geometry code below starts with cone coordinates. The next figure isolates what happens when one boundary disappears.

![Synthetic track with a partial and a missing right side](track-example.png)

[Recreate the figure](plot_example.py) with Matplotlib. Both panels use the same longer boundary. The isolated point above it is rejected.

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
