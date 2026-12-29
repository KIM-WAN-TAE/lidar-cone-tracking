"""Bounded A* search on the local cone map."""

import heapq
import math


class PathPlanner:
    def __init__(self, start, obstacles, safe_distance, search_radius, goal=None):
        self.start = start
        self.goal = goal  # 목표 지점은 이제 직접 입력받습니다.
        self.obstacles = obstacles  # 장애물 리스트는 2중 리스트로 변경
        self.safe_distance = safe_distance
        self.search_radius = search_radius

    def distance(self, p1, p2):
        if not isinstance(p1, list) or not isinstance(p2, list):
            raise TypeError(f"Expected lists, got {type(p1)} and {type(p2)}")
        return math.sqrt((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2)

    def is_safe(self, point):
        for obs in self.obstacles:
            if self.distance(point, obs) < self.safe_distance:
                return False
        return True

    def get_neighbors(self, point):
        x, y = point
        step_size = 0.5  # Smaller step size for more accurate pathfinding
        directions = [
            [step_size, 0],
            [-step_size, 0],
            [0, step_size],
            [0, -step_size],
            [step_size, step_size],
            [-step_size, -step_size],
            [step_size, -step_size],
            [-step_size, step_size],
        ]
        return [[x + dx, y + dy] for dx, dy in directions]

    def a_star(self):
        if self.goal is None:
            raise ValueError("목표 지점(goal)이 설정되지 않았습니다.")

        open_set = []
        heapq.heappush(open_set, (0, self.start))
        came_from = {}
        g_score = {tuple(self.start): 0}
        f_score = {tuple(self.start): self.distance(self.start, self.goal)}

        while open_set:
            _, current = heapq.heappop(open_set)
            current = list(current)

            if (
                self.distance(current, self.goal) < 0.5
            ):  # Add a distance threshold to check goal
                path = []
                while tuple(current) in came_from:
                    path.append(current)
                    current = came_from[tuple(current)]
                path.append(self.start)
                path.reverse()  # Correct the path order
                return path, self.goal

            for neighbor in self.get_neighbors(current):
                if self.distance(
                    self.start, neighbor
                ) > self.search_radius or not self.is_safe(neighbor):
                    continue

                tentative_g_score = g_score[tuple(current)] + self.distance(
                    current, neighbor
                )

                if (
                    tuple(neighbor) not in g_score
                    or tentative_g_score < g_score[tuple(neighbor)]
                ):
                    came_from[tuple(neighbor)] = current
                    g_score[tuple(neighbor)] = tentative_g_score
                    f_score[tuple(neighbor)] = tentative_g_score + self.distance(
                        neighbor, self.goal
                    )
                    heapq.heappush(open_set, (f_score[tuple(neighbor)], neighbor))

        return [], None

    def update_obstacles(self, new_obstacles):
        self.obstacles = [point for sublist in new_obstacles for point in sublist]
