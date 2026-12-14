"""센서 거리, 지도 갱신, 관측 기반 위치 보정의 독립 검사."""
import unittest
from vacuum.slam import LocalSLAM, scan
from vacuum.slam_cleaning import estimated_grid


class SLAMTests(unittest.TestCase):
    def test_single_wall_cannot_determine_tangent_motion(self):
        rows = ['#'*30] + ['#'+'.'*28+'#']*22 + ['#'*30]
        mapper = LocalSLAM(30, 24, (14.5, 7.5, 0))
        ranges = scan(rows, mapper.pose)
        mapper.integrate(ranges)
        prediction = (14.7, 7.5, 0)
        self.assertEqual(mapper.match(prediction, ranges), prediction)
        self.assertEqual(mapper.last_diagnostics['reason'], 'ambiguous_geometry')

    def test_unknown_is_not_free(self):
        odds = [[0.0]*5 for _ in range(5)]
        odds[2][2] = -1
        grid = estimated_grid(odds, (2, 2))
        self.assertEqual(grid.rows[2], '##S##')
        self.assertEqual(grid.rows[0], '#####')

    def test_unknown_dock_rejected(self):
        with self.assertRaises(ValueError):
            estimated_grid([[0.0]*5 for _ in range(5)], (2, 2))

    def test_max_range_does_not_make_wall(self):
        mapper = LocalSLAM(10, 10, (2.5, 2.5, 0), limit=4)
        mapper.integrate([4])
        self.assertEqual(len(mapper.surfaces), 0)
        self.assertLess(mapper.odds[2][6], 0)

    def test_first_update_uses_only_initial_pose_and_sensor(self):
        mapper = LocalSLAM(10, 10, (2.5, 2.5, 0))
        self.assertEqual(mapper.update((0, 0, 0), [2]*16), (2.5, 2.5, 0))
        self.assertGreater(len(mapper.surfaces), 0)

    def test_sensor_wall_distance(self):
        rows = ['#####', '#...#', '#...#', '#...#', '#####']
        ranges = scan(rows, (2.5, 2.5, 0), beams=4, limit=10)
        for distance in ranges:
            self.assertAlmostEqual(distance, 1.5, places=6)

    def test_free_and_occupied(self):
        mapper = LocalSLAM(8, 8, (2.5, 2.5, 0), limit=5)
        mapper.integrate([2.0])
        self.assertLess(mapper.odds[2][2], 0)
        self.assertGreater(mapper.odds[2][4], 0)
        self.assertEqual(mapper.odds[7][7], 0)

    def test_scan_correction_improves_score(self):
        rows = ['##########'] + ['#........#'] * 8 + ['##########']
        mapper = LocalSLAM(10, 10, (4.7, 4.7, 0))
        ranges = scan(rows, mapper.pose)
        mapper.integrate(ranges)
        prediction = (5.0, 4.7, 0)
        previous_score = mapper.score(prediction, ranges)
        estimate = mapper.update((0.3, 0, 0), ranges)
        self.assertLess(estimate[0], prediction[0])
        self.assertGreaterEqual(mapper.score(estimate, ranges), previous_score)


if __name__ == '__main__':
    unittest.main()
