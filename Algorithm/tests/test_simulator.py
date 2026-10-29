import uuid
import unittest
from collections import deque
from pathlib import Path
from xml.etree import ElementTree

from coverage_sim import Grid, simulate, make_map, export_run


class SimulatorTests(unittest.TestCase):
    def assert_valid(self, grid, result):
        route = result['route']
        self.assertEqual(route[0], grid.start)
        for a, b in zip(route, route[1:]):
            self.assertIn(b, list(grid.neighbors(a)))
        self.assertEqual(result['moves'], len(route) - 1)
        self.assertEqual(result['cleaned'], len(set(route)))
        self.assertEqual(result['coverage'], len(set(route)) / len(grid.reachable()))
        self.assertLessEqual(result['moves'], result['budget'])
        self.assertEqual(result['coverage_trace'], sorted(result['coverage_trace']))

    def test_open_sweep(self):
        grid = make_map(5, 'open')
        for algorithm in ('greedy', 'zigzag'):
            result = simulate(grid, algorithm, budget=24)
            self.assert_valid(grid, result)
            self.assertTrue(result['complete'])
            self.assertEqual(result['moves'], 24)

    def test_random_reproducible_and_bounded(self):
        grid = make_map(5, 'open')
        a, b = [simulate(grid, 'random', budget=24, seed=17) for _ in range(2)]
        self.assertEqual(a['route'], b['route'])
        self.assert_valid(grid, a)
        self.assertEqual(simulate(grid, budget=0)['cleaned'], 1)

    def test_obstacles_disconnected_and_singleton(self):
        for grid in (Grid(('S.#.', '..#.', '###.')), Grid(('S',)), make_map(10, 'doorway'), make_map(10, 'furnished')):
            for algorithm in ('random', 'greedy', 'zigzag'):
                result = simulate(grid, algorithm)
                self.assert_valid(grid, result)
                if algorithm != 'random':
                    self.assertTrue(result['complete'])

    def test_exact_matches_independent_state_space_bfs(self):
        # Independent oracle searches (position, visited-mask), not visit orders.
        for grid in (Grid(('S..', '.#.')), Grid(('S..', '...')), Grid(('.S.', '#.#', '...'))):
            cells = sorted(grid.reachable())
            bits = {p: 1 << i for i, p in enumerate(cells)}
            start = (grid.start, bits[grid.start])
            queue, seen = deque([(start, 0)]), {start}
            while queue:
                (pos, mask), distance = queue.popleft()
                if mask == (1 << len(cells)) - 1:
                    break
                for nxt in grid.neighbors(pos):
                    state = (nxt, mask | bits[nxt])
                    if state not in seen:
                        seen.add(state)
                        queue.append((state, distance + 1))
            result = simulate(grid, 'exact')
            self.assert_valid(grid, result)
            self.assertTrue(result['optimal'])
            self.assertEqual(result['moves'], distance)

    def test_exact_limits_and_timeout(self):
        result = simulate(Grid(('S.', '..')), 'exact', timeout=0)
        self.assertTrue(result['timed_out'])
        self.assertFalse(result['optimal'])
        self.assertFalse(result['complete'])
        result = simulate(Grid(('S.', '..')), 'exact', budget=1)
        self.assertFalse(result['optimal'])
        self.assertFalse(result['complete'])
        with self.assertRaises(ValueError):
            simulate(make_map(4, 'open'), 'exact')

    def test_validation(self):
        for rows in ((), ('...',), ('SS',), ('Sx',), ('S.', '.')):
            with self.assertRaises(ValueError):
                Grid(rows)
        with self.assertRaises(ValueError):
            simulate(Grid(('S',)), budget=-1)

    def test_export(self):
        grid = make_map(3, 'open')
        folder = Path(__file__).resolve().parent / ('export_' + uuid.uuid4().hex)
        folder.mkdir()
        try:
            export_run(grid, simulate(grid), folder, 'sample')
            ElementTree.parse(folder / 'sample.svg')
            self.assertTrue((folder / 'sample.json').exists())
        finally:
            for filename in ('sample.svg', 'sample.json'):
                (folder / filename).unlink(missing_ok=True)
            folder.rmdir()


if __name__ == '__main__':
    unittest.main()
