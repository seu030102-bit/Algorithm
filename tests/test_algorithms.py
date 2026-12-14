"""구현과 독립적인 최단 비용 계산 및 물리 불변식 중심의 검증."""

import heapq
import math
import random
import unittest
from collections import deque

from vacuum.model import Grid, Robot, World, disk_segment_safe, make_map
from vacuum.search import astar, route_cost
from vacuum.decomposition import decompose, runs
from vacuum.planners import ALGORITHMS, Plan, lane_waypoints, measure, plan_route


def independent_shortest(world, start, goal, initial_heading):
    """A*와 부모 복원 코드를 공유하지 않는 방향 상태 다익스트라 기준값."""
    distances = {(start, initial_heading): 0.0}
    queue = [(0.0, start, initial_heading)]
    deltas = [(-1, 0), (0, 1), (1, 0), (0, -1)]
    while queue:
        cost, p, facing = heapq.heappop(queue)
        if cost != distances[(p, facing)]:
            continue
        if p == goal:
            return cost
        for v in world.adj[p]:
            new_dir = deltas.index((v[0] - p[0], v[1] - p[1]))
            diff = abs(facing - new_dir)
            turns = 0 if facing == -1 else min(diff, 4 - diff)
            value = cost + world.robot.resolution / world.robot.speed + turns * world.robot.turn_seconds
            state = (v, new_dir)
            if value < distances.get(state, math.inf):
                distances[state] = value
                heapq.heappush(queue, (value, v, new_dir))
    return math.inf


def small_world(text="#########\n#.......#\n#..#....#\n#..#....#\n#S......#\n#########", turn=1.0):
    return World(Grid.parse(text), Robot(.1, .04, .04, .2, turn))


class ModelTests(unittest.TestCase):
    def test_invalid_map(self):
        for text in ("", "##\n#S#", "S?", "..", "SS"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                Grid.parse(text)

    def test_invalid_robot(self):
        for kwargs in ({"radius": 0}, {"speed": -1}, {"turn_seconds": -1},
                       {"brush_radius": 3}, {"resolution": math.nan},
                       {"brush_radius": -.001}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                Robot(**kwargs)

    def test_body_blocks_narrow_door(self):
        text = "#############\n#.....#.....#\n#.....#.....#\n#..S........#\n#.....#.....#\n#.....#.....#\n#############"
        grid = Grid.parse(text)
        small = World(grid, Robot(.1, .04, .04, .2))
        large = World(grid, Robot(.1, .08, .08, .2))
        self.assertIn((3, 9), small.nodes)
        self.assertNotIn((3, 9), large.nodes)
        self.assertNotEqual(small.target, large.target)

    def test_start_collision(self):
        with self.assertRaises(ValueError):
            World(Grid.parse("#####\n#S..#\n#...#\n#####"), Robot(.1, .08, .08))

    def test_exact_clearance_contact(self):
        grid = Grid.parse("#####\n#S..#\n#...#\n#####")
        self.assertTrue(disk_segment_safe(grid, Robot(.1, .05, .05), (1, 1), (1, 1)))
        self.assertFalse(disk_segment_safe(grid, Robot(.1, .051, .05), (1, 1), (1, 1)))

    def test_disconnected_free_floor_reported(self):
        w = World(Grid.parse("#########\n#S..#...#\n#...#...#\n#########"), Robot(.1, .04, .04))
        self.assertEqual(len(w.nodes), 6)
        self.assertTrue(w.free_tiles - w.target)

    def test_brush_covers_without_visiting(self):
        w = World(make_map("rectangle"), Robot())
        self.assertGreater(len(w.target), len(w.nodes))
        p = w.grid.start
        self.assertIn((p[0] + 1, p[1]), w.footprint[p])

    def test_capsule_sampling_matches_endpoint_union(self):
        # 반경을 바꾸면서 선분부터 표본점까지의 거리를 독립적으로 직접 계산한다.
        for ratio in (.5, .9, 1.2, 1.8, 2.5):
            offsets = [(r, c) for r in range(-4, 5) for c in range(-4, 6)]
            capsule = {(r, c) for r, c in offsets
                       if r * r + max(-c, c - 1, 0) ** 2 <= ratio ** 2 + 1e-10}
            endpoints = {(r, c) for r, c in offsets
                         if min(r * r + c * c, r * r + (c - 1) ** 2) <= ratio ** 2 + 1e-10}
            self.assertEqual(capsule, endpoints)

    def test_path_validation_rejects_jump_and_wrong_start(self):
        w = small_world()
        with self.assertRaises(ValueError):
            w.validate_path([w.grid.start, (1, 7)])
        with self.assertRaises(ValueError):
            w.validate_path([(1, 7)])

    def test_edges_symmetric_and_collision_free(self):
        w = World(make_map("furnished"), Robot())
        for p in w.nodes:
            for v in w.adj[p]:
                self.assertIn(p, w.adj[v])
                self.assertTrue(disk_segment_safe(w.grid, w.robot, p, v))


class SearchTests(unittest.TestCase):
    def test_astar_matches_independent_dijkstra(self):
        w = small_world()
        for heading in (-1, 0, 1, 2, 3):
            for goal in sorted(w.nodes)[::3]:
                with self.subTest(heading=heading, goal=goal):
                    path, cost, end, _ = astar(w, w.grid.start, goal, heading)
                    self.assertAlmostEqual(cost, independent_shortest(w, w.grid.start, goal, heading))
                    self.assertEqual(path[-1], goal)
                    self.assertAlmostEqual(route_cost(w, path, heading)[0], cost)

    def test_random_obstacle_maps_against_oracle(self):
        rng = random.Random(503)
        for _ in range(8):
            board = [["#" if r in (0, 6) or c in (0, 8) or rng.random() < .17 else "."
                      for c in range(9)] for r in range(7)]
            board[3][3] = "S"
            w = World(Grid.parse("\n".join("".join(row) for row in board)),
                      Robot(.1, .04, .04, .2, .7))
            for goal in sorted(w.nodes)[::4]:
                _, cost, _, _ = astar(w, w.grid.start, goal, 1)
                self.assertAlmostEqual(cost, independent_shortest(w, w.grid.start, goal, 1))

    def test_reverse_is_two_quarter_turns(self):
        w = small_world()
        path = [w.grid.start, (4, 2), w.grid.start]
        cost, _ = route_cost(w, path)
        self.assertAlmostEqual(cost, 2 * .1 / .2 + 2)

    def test_zero_length_connector_keeps_heading(self):
        w = small_world()
        p, cost, heading, _ = astar(w, w.grid.start, w.grid.start, 2)
        self.assertEqual((p, cost, heading), ([w.grid.start], 0.0, 2))

    def test_astar_restricted_region(self):
        w = small_world()
        with self.assertRaises(ValueError):
            astar(w, w.grid.start, (1, 7), allowed=frozenset({w.grid.start}))
        for invalid in (-1, math.nan, math.inf):
            with self.subTest(turn=invalid), self.assertRaises(ValueError):
                plan_route(w, "decomposed_auto", invalid)


class DecompositionTests(unittest.TestCase):
    def check_partition(self, w, axis):
        d = decompose(w, axis)
        all_nodes = [p for cell in d.cells for p in cell]
        self.assertEqual(len(all_nodes), len(set(all_nodes)))
        self.assertEqual(set(all_nodes), w.nodes)
        for cell in d.cells:
            seen, q = {next(iter(cell))}, deque([next(iter(cell))])
            while q:
                for v in w.adj[q.popleft()]:
                    if v in cell and v not in seen:
                        seen.add(v)
                        q.append(v)
            self.assertEqual(seen, cell)
        for a, b in d.adjacency:
            self.assertTrue(any(v in d.cells[b] for p in d.cells[a] for v in w.adj[p]))
        return d

    def test_rectangle_is_one_cell(self):
        w = World(make_map("rectangle"), Robot())
        self.assertEqual(len(self.check_partition(w, "horizontal").cells), 1)

    def test_island_creates_split_and_merge(self):
        w = small_world()
        d = self.check_partition(w, "horizontal")
        self.assertIn("split", [e["kind"] for e in d.events])
        self.assertIn("merge", [e["kind"] for e in d.events])

    def test_partition_four_structures_two_axes(self):
        for kind in ("rectangle", "l_shape", "furnished", "multi_room"):
            w = World(make_map(kind), Robot())
            for axis in ("horizontal", "vertical"):
                with self.subTest(kind=kind, axis=axis):
                    self.check_partition(w, axis)

    def test_lane_includes_last_strip_and_stays_inside(self):
        points = frozenset((r, c) for r in range(6) for c in range(7))
        targets = lane_waypoints(points, 3, "horizontal")
        self.assertEqual({p[0] for p in targets}, {0, 3, 5})
        self.assertTrue(set(targets) <= points)

    def test_runs(self):
        self.assertEqual(runs({8, 3, 2, 6, 7}), [[2, 3], [6, 7, 8]])


class PlannerTests(unittest.TestCase):
    def test_all_strategies_clean_and_return(self):
        for kind in ("rectangle", "l_shape", "furnished", "multi_room"):
            w = World(make_map(kind), Robot())
            for algorithm in ALGORITHMS:
                with self.subTest(kind=kind, algorithm=algorithm):
                    p = plan_route(w, algorithm)
                    m, trace = measure(w, p)
                    w.validate_path(p.path)
                    self.assertEqual(p.path[-1], w.grid.start)
                    self.assertEqual(m["coverage"], 1)
                    self.assertEqual(len(p.phases), len(p.path))
                    self.assertEqual(m["primary_moves"] + m["repair_moves"] + m["return_moves"], len(p.path) - 1)
                    self.assertEqual(len(trace), len(p.path))
                    self.assertAlmostEqual(m["estimated_seconds"], route_cost(w, p.path)[0])
                    self.assertLessEqual(m["completion_seconds"], m["estimated_seconds"] + 1e-8)
                    self.assertEqual([t["coverage"] for t in trace], sorted(t["coverage"] for t in trace))

    def test_single_center_completes_without_motion(self):
        w = World(Grid.parse("###\n#S#\n###"), Robot(.1, .04, .04))
        for algorithm in ALGORITHMS:
            p = plan_route(w, algorithm)
            m, _ = measure(w, p)
            self.assertEqual(len(p.path), 1)
            self.assertEqual(m["estimated_seconds"], 0)
            self.assertEqual(m["coverage"], 1)

    def test_repeated_runs_identical(self):
        w = small_world()
        for algorithm in ALGORITHMS:
            a, b = plan_route(w, algorithm), plan_route(w, algorithm)
            self.assertEqual(a.path, b.path)
            self.assertEqual(a.chosen_axes, b.chosen_axes)

    def test_overlap_counts_reentry_not_persistent_contact(self):
        w = small_world()
        path = [w.grid.start, (4, 2), (4, 3), (4, 2), w.grid.start]
        p = Plan("test", path, ["start"] + ["primary"] * 4)
        m, _ = measure(w, p)
        # 반경 0.04m, 간격 0.1m이므로 이 설정에서는 각 위치가 자신만 청소한다.
        self.assertAlmostEqual(m["overlap_area_m2"], .02)

    def test_planning_ignores_turn_but_evaluation_includes_it(self):
        w = small_world(turn=2)
        p = plan_route(w, "decomposed_auto", planning_turn=0)
        m, _ = measure(w, p)
        expected = m["distance_m"] / w.robot.speed + m["quarter_turns"] * 2
        self.assertAlmostEqual(m["estimated_seconds"], expected)


if __name__ == "__main__":
    unittest.main()
