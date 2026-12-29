**한국어** · [English](README.en.md)　 /　[전체 프로젝트](https://github.com/KIM-WAN-TAE)　 /　[CI](https://github.com/KIM-WAN-TAE/lidar-cone-tracking/actions/workflows/checks.yml)

# LiDAR 콘 트랙 경로 추정

곡선에서 한쪽 콘이 가려지면 좌우를 순서대로 짝지어 만든 중앙선이 갑자기 꺾입니다. MACARON 트랙 주행 프로젝트에서는 한쪽 경계만으로도 진행 경로를 추정하는 방법을 실험했습니다.

![오른쪽 경계의 일부 또는 전부가 사라진 두 조건을 비교한 합성 예시](track-example.png)

위 그림은 [합성 좌표로 생성한 예시](plot_example.py)입니다. 두 조건 모두 노란 경계가 더 길어 같은 중앙 경로를 선택합니다. 주황색으로 표시된 위쪽 점은 직선 모델에서 제외됩니다.

## 경로를 만드는 과정

1. [클러스터 처리](z_lidar_cone_detection.py)에서 마지막 채널의 라벨별로 점을 모으고 높이 차가 1 m 미만인 군집의 중심을 구합니다.
2. [ROS 노드](track_node.py)는 전방 0.2–5 m에서 횡방향 좌표 부호로 좌우를 나눕니다. 표시에 사용하는 색상은 좌우를 뜻합니다.
3. [경계 추정](track_geometry.py)에서 중복 좌표를 제거하고 RANSAC으로 수직 거리 0.3 m 이내 점을 찾습니다. 두 경계 중 관측 길이가 긴 쪽을 선택해 국소 접선에 수직으로 1.5 m 이동합니다.
4. 양쪽 경계를 모두 잃으면 이전 경로 마커를 지웁니다. [A* 모듈](path_planner.py)은 별도의 제한 반경 우회 실험입니다.

## 실험 범위

2024년 국제 대학생 창작자동차 경진대회에서 팀이 예선 5위로 본선에 진출했습니다. 아래 테스트는 공개 코드의 한쪽 경계 복원, 이상점, 빈 입력, 경로 탐색 종료 조건을 검증합니다. 대회 주행을 재현하려면 원본 센서 기록과 차량 제어기가 필요합니다.

ROS 1에서 `/cone`에 `sensor_msgs/PointCloud`가 들어오면 `python3 track_node.py`로 시작합니다. RViz에서 `/marker_array`를 확인하세요. 급커브에서는 단일 직선 적합이 실제 경계를 놓칠 수 있습니다. 이 노드는 시각화만 수행합니다.


## 로컬 검증

```bash
python3 -m unittest discover -s tests -v
```
