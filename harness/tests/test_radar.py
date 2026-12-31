import copy
import unittest

from harness.radar import MAX_RETURNS, for_prompt, radar_returns


class RadarPromptTest(unittest.TestCase):
    def test_repeated_points_become_one_row_and_the_original_stays(self):
        radar = {'available': True, 'frame': 12, 'frames_merged': 3, 'count': 4,
                 'points_xyzd': [[0, 1.0, 0, 0], [0, 1.02, 0, 0], [1, 1, .3, .5], [0, 1.01, 0, 0]],
                 'point_frames': [10, 11, 11, 12], 'snr_db': [16.0, 20.0, 15.0, None]}
        observation = {'observation_id': 'o', 'radar': radar}
        before = copy.deepcopy(observation)
        shown = for_prompt(observation)['radar']
        self.assertEqual(observation, before)
        self.assertNotIn('points_xyzd', shown)
        near, side = shown['returns']
        self.assertEqual((near['range_m'], near['hits'], near['latest'], near['snr_db']), (1.01, 3, True, 20.0))
        self.assertEqual((side['azimuth_deg_right'], side['height_m'], side['hits'], side['latest']),
                         (45.0, .3, 1, False))

    def test_single_frame_runtime_and_missing_radar(self):
        rows, omitted = radar_returns({'frame': 3, 'points_xyzd': [[0, 2, 0, 0]], 'snr_db': [18]})
        self.assertEqual((rows[0]['hits'], rows[0]['latest'], omitted), (1, True, 0))
        for observation in ({}, {'radar': {'available': False, 'error': 'x'}}):
            self.assertEqual(for_prompt(observation), observation)

    def test_limit_keeps_the_nearest_and_reports_the_rest(self):
        rows, omitted = radar_returns({'frame': 1, 'points_xyzd': [[0, 200 - i, 0, 0] for i in range(MAX_RETURNS)]
                                       + [[5, i, 0, 0] for i in range(10)]})
        self.assertEqual((len(rows), omitted), (MAX_RETURNS, 10))
        self.assertEqual(rows[0]['range_m'], 5.0)


if __name__ == '__main__':
    unittest.main()
