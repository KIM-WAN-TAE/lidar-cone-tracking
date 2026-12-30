**한국어** · [English](README.en.md)　 /　[전체 프로젝트](https://github.com/KIM-WAN-TAE?tab=repositories)　 /　[CI](https://github.com/KIM-WAN-TAE/lidar-cone-tracking/actions/workflows/checks.yml)

# LiDAR 콘 트랙 경로 추정

## 언제 사용하나요?

콘으로 만든 트랙에서 한쪽 경계가 가려져도 차량이 따라갈 중앙선을 추정합니다. 입력은 군집 라벨이 붙은 LiDAR 점이고, 출력은 RViz에 표시할 경로와 목표점입니다.

> **예시** · 폭 3 m인 직선 트랙에서 왼쪽 콘이 모두 y = 1.5 m에 있으면, 안쪽으로 1.5 m 이동한 중앙선은 y = 0입니다. 곡선에서는 각 지점의 진행 방향에 수직으로 이동합니다.

## 핵심 기능과 동작 원리

| 기능별 코드 | 처리 방식과 결과 |
| --- | --- |
| [콘 추출](z_lidar_cone_detection.py#L19-L33) | 높이 차가 1 m 미만인 군집의 중심을 구하고 차량 앞 0.2–5 m 구간만 사용합니다. |
| [경계 추정](track_geometry.py#L7-L24) | 좌우를 따로 처리합니다. RANSAC으로 직선 후보를 반복해서 만들고 선에서 멀리 떨어진 점을 걸러냅니다. |
| [경로 복원](track_geometry.py#L27-L46) | 관측 길이가 긴 경계를 안쪽으로 옮깁니다. 양쪽 모두 사라지면 이전 경로와 목표 표시를 지웁니다. |

**주요 기여** · 콘을 좌우 한 쌍씩 대응시키지 않아도 경로를 계산하도록 구현했습니다. 노드는 경로를 시각화하며 조향 명령은 보내지 않습니다.

[아키텍처](#시스템-아키텍처) · [빠른 실행](#빠른-실행)

<a name="system-architecture"></a>

## 시스템 아키텍처

**한국어** · [English](README.en.md#system-architecture)

좌우 콘을 짝지을 필요 없이 **관측 길이가 긴 경계를 안쪽으로 1.5 m** 옮겨 중앙선을 추정합니다. 양쪽 경계를 모두 잃으면 RViz에서 이전 경로와 목표점을 지워 오래된 정보가 남지 않게 합니다.

[![LiDAR · 한쪽 콘 경계에서 중앙선 추정](docs/architecture/system.ko.svg)](docs/architecture/system.ko.svg)

<details>
<summary>단계별 동작 설명</summary>

1. **콘 후보 추출** · `object3D`의 마지막 채널로 점들을 군집별로 묶습니다. 높이 차가 1 m 미만인 군집의 중심을 `/cone`으로 보내고 차량 앞 0.2–5 m 구간을 남깁니다.
2. **경계 선택** · 차량 기준 좌우로 나눈 뒤 각 쪽에서 RANSAC으로 직선 후보에 가까운 점을 남깁니다. 남은 점을 순서대로 이은 길이가 더 긴 쪽을 기준으로 삼습니다.
3. **중앙선과 목표점 계산** · 이웃한 점에서 진행 방향을 구해 안쪽으로 수직으로 1.5 m 이동합니다. 경로에서 설정한 전방 거리 이상인 첫 점을 목표로 고르고, 거기까지 닿지 않으면 마지막 점을 씁니다.
4. **화면 갱신** · 경로가 있으면 `/marker_array`로 표시를 추가합니다. 양쪽 경계를 모두 잃으면 기존 표시를 삭제해 지난 경로가 현재 결과처럼 남지 않게 합니다. 조향은 별도 제어기가 맡습니다.

</details>

<details>
<summary>세부 처리 흐름 보기 · Mermaid</summary>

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
<summary>관련 소스와 인터페이스</summary>

| 구성 요소 | 입력 | 처리와 출력 |
| --- | --- | --- |
| [군집 추출](z_lidar_cone_detection.py) | 군집 번호가 붙은 점 | 높이 기준을 통과한 군집을 중심점으로 줄입니다. |
| [경로 계산](track_geometry.py) | 좌우 경계점 | 이상점을 거르고 한쪽 경계의 수직 방향으로 이동합니다. |
| [ROS 노드](track_node.py) | ` | cone` 점군/경로가 비면 `/marker_array`로 삭제 표시를 보냅니다. |

[`z_lidar_cone_detection.py`](z_lidar_cone_detection.py) · [`track_geometry.py`](track_geometry.py) · [`track_node.py`](track_node.py)

</details>

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch main --single-branch https://github.com/KIM-WAN-TAE/lidar-cone-tracking.git
cd lidar-cone-tracking
```

</details>

**Python 3.12** · 저장소 루트에서 실행합니다.

```bash
python3 -m unittest discover -s tests -v
```

5개 테스트가 통과하면 `OK`가 표시됩니다. 아래 예시에서 왼쪽 경계만 주면 중앙선의 y 좌표가 모두 0이 됩니다.

### 실제 구동 조건과 순서

ROS 1에서 군집 라벨이 있는 `object3D`를 재생합니다. 별도 터미널에서 `python3 z_lidar_cone_detection.py`와 `python3 track_node.py`를 실행하고 RViz의 `/marker_array`를 확인합니다.

## 실험 화면

<img src="docs/portfolio/cone-observations.png" alt="Detected cones and RViz markers from the project" width="640">

프로젝트 당시 카메라 검출과 RViz 관측 화면입니다. 이 저장소의 경로 계산은 콘 좌표부터 시작합니다. 아래 합성 예시에서는 한쪽 경계만 가렸을 때 경로가 어떻게 달라지는지 비교합니다.

![오른쪽 경계의 일부 또는 전부가 사라진 두 조건을 비교한 합성 예시](track-example.png)

위 그림은 [합성 좌표로 생성한 예시](plot_example.py)입니다. 두 조건 모두 노란 경계가 더 길어 같은 중앙 경로를 선택합니다. 주황색으로 표시된 위쪽 점은 직선 모델에서 제외됩니다.

## 한쪽 경계만 남긴 최소 예시

직선 경계가 중심에서 1.5 m 떨어졌다고 두면 세 점 모두 횡방향 좌표가 0으로 돌아옵니다.

```bash
python3 - <<'PY'
from track_geometry import centerline
print(centerline([(1, 1.5), (2, 1.5), (3, 1.5)], []))
PY
```

```text
[[1.0, 0.0], [2.0, 0.0], [3.0, 0.0]]
```

## 경로를 만드는 과정

1. [클러스터 처리](z_lidar_cone_detection.py)에서 마지막 채널의 라벨별로 점을 모으고 높이 차가 1 m 미만인 군집의 중심을 구합니다.
2. [ROS 노드](track_node.py)는 전방 0.2–5 m에서 횡방향 좌표 부호로 좌우를 나눕니다. 표시에 사용하는 색상은 좌우를 뜻합니다.
3. [경계 추정](track_geometry.py)에서 중복 좌표를 제거하고 RANSAC으로 수직 거리 0.3 m 이내 점을 찾습니다. 두 경계 중 관측 길이가 긴 쪽을 선택해 국소 접선에 수직으로 1.5 m 이동합니다.
4. 양쪽 경계를 모두 잃으면 이전 경로 마커를 지웁니다. [A* 모듈](path_planner.py)은 별도의 제한 반경 우회 실험입니다.

## 실험 범위

2024년 국제 대학생 창작자동차 경진대회에서 팀이 예선 42팀 중 5위로 본선에 진출했습니다. 아래 테스트는 공개 코드의 한쪽 경계 복원, 이상점, 빈 입력, 경로 탐색 종료 조건을 검증합니다. 대회 주행을 재현하려면 원본 센서 기록과 차량 제어기가 필요합니다.

ROS 1에서 `/cone`에 `sensor_msgs/PointCloud`가 들어오면 `python3 track_node.py`로 시작합니다. RViz에서 `/marker_array`를 확인하세요. 급커브에서는 단일 직선 적합이 실제 경계를 놓칠 수 있습니다. 이 노드는 시각화만 수행합니다.
