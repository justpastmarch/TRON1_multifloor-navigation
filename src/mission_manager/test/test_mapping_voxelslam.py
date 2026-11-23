import json, math, tempfile, unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from mission_manager import mapping_voxelslam as vs


def yaw_R(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.]])


def write_pcd(path, xyz):
    head = ('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
            'COUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n' % (len(xyz), len(xyz)))
    rows = np.zeros((len(xyz), 4), '<f4'); rows[:, :3] = xyz
    Path(path).write_bytes(head.encode() + rows.tobytes())


class FrameTest(unittest.TestCase):
    def test_gravity_levelling_and_2d_fit_recover_the_map_frame(self):
        # 2D map path: a 6 m L-shape at base height; Voxel-SLAM world = map rotated 30 deg in yaw,
        # shifted, and tilted 3 deg (gravity not along -z).
        t = np.linspace(0, 20, 200)
        xy = np.stack([np.minimum(t, 10) * 0.6, np.maximum(t - 10, 0) * 0.4], 1)
        track = np.c_[t, xy, np.zeros(len(t))]
        tilt = np.array([[1, 0, 0], [0, math.cos(0.05), -math.sin(0.05)], [0, math.sin(0.05), math.cos(0.05)]])
        W = np.eye(4); W[:3, :3] = tilt @ yaw_R(0.52); W[:3, 3] = [3., -2., 0.7]       # map -> slam world
        poses = np.repeat(np.eye(4)[None], len(t), 0)
        poses[:, :2, 3] = xy
        world = np.einsum('ij,njk->nik', W, poses)
        gravity = np.tile(W[:3, :3] @ np.array([0, 0, -9.81]), (len(t), 1))
        M, rmse = vs.map_frame(t, world, gravity, track)
        back = np.einsum('ij,njk->nik', M, world)
        self.assertLess(rmse, 1e-6)
        np.testing.assert_allclose(back[:, :2, 3], xy, atol=1e-6)
        np.testing.assert_allclose(back[:, 2, 3], 0, atol=1e-6)               # base height -> 0
        np.testing.assert_allclose(M[:3, :3] @ W[:3, :3] @ [0, 0, 1], [0, 0, 1], atol=1e-6)   # level

    def test_reads_voxelslam_states_and_pcd(self):
        with tempfile.TemporaryDirectory() as d:
            row = [100.5, 1, 2, 3, 0, 0, math.sin(0.25), math.cos(0.25)] + [0] * 9 + [0, 0, -9.8] + [0] * 6
            Path(d, 'alidarState.txt').write_text(' '.join(map(str, row)) + '\n')
            times, T, g = vs.read_states(Path(d, 'alidarState.txt'))
            self.assertEqual(times.tolist(), [100.5])
            np.testing.assert_allclose(T[0, :3, :3], yaw_R(0.5), atol=1e-9)
            np.testing.assert_allclose(T[0, :3, 3], [1, 2, 3])
            np.testing.assert_allclose(g[0], [0, 0, -9.8])
            pts = np.array([[1, 2, 3], [4, 5, 6.]])
            write_pcd(Path(d, '0.pcd'), pts)
            np.testing.assert_allclose(vs.read_pcd_xyz(Path(d, '0.pcd')), pts, atol=1e-6)

    def test_settings_carry_the_robot_extrinsic(self):
        import yaml
        doc = yaml.safe_load(vs.settings_yaml(Path('/tmp/x'), dict(R=list(range(9)), T=[0.1, 0.2, 0.3])))
        self.assertEqual(doc['General']['extrinsic_rota'], list(range(9)))
        self.assertEqual(doc['General']['extrinsic_tran'], [0.1, 0.2, 0.3])
        self.assertEqual(doc['General']['save_path'], '/tmp/x/')
        self.assertEqual(doc['General']['lid_topic'], '/livox/lidar')


class FallbackTest(unittest.TestCase):
    def test_missing_voxelslam_falls_back_to_point_stacking_and_says_why(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d, 'out')

            def stack(raw, trajectory, params, output, progress):
                Path(output).mkdir()
                result = dict(method='3d', points=1)
                Path(output, 'result.json').write_text(json.dumps(result))
                return result
            with patch.object(vs, 'installed', return_value=None), patch.object(vs, 'stack_build', side_effect=stack):
                result = vs.build('raw.bag', [[0, 0, 0, 0], [1, 1, 0, 0]], dict(imu_from_lidar={}), out)
            self.assertIn('설치', result['fallback'])
            self.assertEqual(json.loads(Path(out, 'result.json').read_text())['fallback'], result['fallback'])

    def test_voxelslam_failure_falls_back_and_cleans_up(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d, 'out')

            def stack(raw, trajectory, params, output, progress):
                Path(output).mkdir()
                return dict(method='3d', points=1)
            with patch.object(vs, 'installed', return_value=Path('/bin/true')), \
                    patch.object(vs, 'run_voxelslam', side_effect=RuntimeError('boom')), \
                    patch.object(vs, 'stack_build', side_effect=stack):
                result = vs.build('raw.bag', [[0, 0, 0, 0], [1, 1, 0, 0]], dict(imu_from_lidar={}, base_from_lidar=np.eye(4).tolist()), out)
            self.assertIn('boom', result['fallback'])
            self.assertEqual(sorted(p.name for p in Path(d).iterdir()), ['out'])   # work dir removed


if __name__ == '__main__':
    unittest.main()
