"""A* path search on a grid covering the monitoring corridor."""
import heapq
import math


class PathPlanner:
    def __init__(self, config, zones):
        self.config, self.zones = config, zones

    def _blocked_cells(self, obstacle_points):
        res, reach = self.config.grid_resolution, self.config.plan_clearance
        n = math.ceil(reach / res)
        offsets = [(i, j) for i in range(-n, n + 1) for j in range(-n, n + 1)
                   if math.hypot(i, j) * res <= reach]
        return {(round(x / res) + i, round(y / res) + j) for x, y in obstacle_points for i, j in offsets}

    def is_free(self, x, y, blocked) -> bool:
        res = self.config.grid_resolution
        if (round(x / res), round(y / res)) in blocked or not self.zones.in_corridor(x, y, 0.3):
            return False
        return all(z.distance(x, y) > 0.5 for z in self.zones.zones)

    def may_escape(self, point, start, blocked) -> bool:
        """If the rover is already inside a safety margin, let it leave, never go deeper."""
        res = self.config.grid_resolution
        if not self.zones.in_corridor(*point) or math.dist(point, start) > 2.0:
            return False
        if (round(point[0] / res), round(point[1] / res)) in blocked and math.dist(point, start) > 0.7:
            return False
        return all(z.distance(*point) > 0.5 or z.distance(*point) >= z.distance(*start) - 0.15
                   for z in self.zones.zones)

    def plan(self, start, goal, obstacle_points):
        """List of (x, y) points from start to goal, or None if unreachable."""
        res = self.config.grid_resolution
        blocked = self._blocked_cells(obstacle_points)
        cell = lambda p: (round(p[0] / res), round(p[1] / res))
        first, last = cell(start), cell(goal)
        if not self.is_free(last[0] * res, last[1] * res, blocked):
            return None
        queue, cost, parent = [(0.0, first)], {first: 0.0}, {}
        while queue:
            _, node = heapq.heappop(queue)
            if node == last:
                path = [(goal[0], goal[1])]
                while node in parent:
                    node = parent[node]
                    path.append((node[0] * res, node[1] * res))
                return path[::-1]
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nxt = (node[0] + di, node[1] + dj)
                x, y = nxt[0] * res, nxt[1] * res
                free = self.is_free(x, y, blocked)
                if not (free or self.may_escape((x, y), start, blocked)):
                    continue
                penalty = 0 if free else 3.0
                new_cost = cost[node] + math.hypot(di, dj) + penalty
                if new_cost < cost.get(nxt, float("inf")):
                    cost[nxt], parent[nxt] = new_cost, node
                    heuristic = math.hypot(last[0] - nxt[0], last[1] - nxt[1])
                    heapq.heappush(queue, (new_cost + heuristic, nxt))
        return None
