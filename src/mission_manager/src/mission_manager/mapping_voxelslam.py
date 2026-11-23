#!/usr/bin/env python3
"""Build the 3D map of a raw Livox BAG with Voxel-SLAM (hku-mars), offline.

Same interface and outputs as mapping_cloud.py, which stays as the fallback:
    mapping_voxelslam.py RAW_BAG TRAJECTORY_JSON PARAMS_JSON OUTPUT_DIR
prints "PROGRESS <0..1>" lines and writes cloud.ply + cloud.bin (or cloud.npz with
params["transport"]) and result.json.

Voxel-SLAM estimates the full 6-DoF LiDAR-inertial path itself (voxel map odometry,
local bundle adjustment, loop closure, final global optimisation). It runs on a private
ROS master on a free port with only the BAG replayed into it: no robot transport.
Its world frame is levelled with its own gravity estimate and then fitted (rotation +
translation in the floor plane) to the 2D SLAM trajectory, so the 3D map overlays the
2D map. If Voxel-SLAM is not installed, fails, or keeps too few scans, the point-stacking
builder (mapping_cloud.build) is used and result.json says why.

Install: deploy/voxelslam/install_voxelslam.sh (user space, pinned upstream commit).
"""
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import time

import numpy as np

try:
    from mission_manager.mapping_cloud import (DEFAULTS, VoxelGrid, build as stack_build,
                                               write_ply, write_preview, write_transport)
except ImportError:   # copied next to mapping_cloud.py on the mini PC (remote_mapping_cloud.sh build)
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from mapping_cloud import (DEFAULTS, VoxelGrid, build as stack_build,  # noqa: E402
                               write_ply, write_preview, write_transport)

HOME = Path(os.environ.get('VOXELSLAM_HOME', str(Path.home() / '.local/share/tron1-voxelslam')))
MIN_SCAN_RATIO = 0.9
POSE_MODEL = 'Voxel-SLAM: LiDAR+IMU 6자유도, 지역 번들 조정·루프 클로저·전역 최적화, 2D 지도에 맞춤'

# Upstream config/mid360.yaml (pinned commit) with the robot's LiDAR->IMU extrinsic filled in.
SETTINGS = {
    'General': dict(lid_topic='/livox/lidar', imu_topic='/livox/imu', previous_map='', bagname='scans',
                    lidar_type=0, blind=0.5, point_filter_num=3, is_save_map=1),
    'Odometry': dict(max_init=30, cov_gyr=0.1, cov_acc=1, rdw_gyr=0.0001, rdw_acc=0.0001, down_size=0.1,
                     dept_err=0.02, beam_err=0.05, voxel_size=1, min_eigen_value=0.0025, degrade_bound=10,
                     point_notime=0),
    'LocalBA': dict(win_size=10, max_layer=2, cov_gyr=0.01, cov_acc=2, rdw_gyr=0.0001, rdw_acc=0.0001,
                    min_ba_point=1, plane_eigen_value_thre=[4.0, 4.0, 4.0, 4.0], imu_coef=0.0002, thread_num=5),
    'Loop': dict(jud_default=0.45, icp_eigval=9, ratio_drift=0.01),
    'GBA': dict(voxel_size=2, min_eigen_value=0.01, eigen_value_array=[4.0, 4.0, 4.0, 4.0], total_max_iter=6),
}


def installed():
    binary = HOME / 'ws/devel/lib/voxel_slam/voxelslam'
    return binary if binary.is_file() else None


def gtsam_lib():
    env = HOME / 'env'
    if env.is_file():
        for line in env.read_text().splitlines():
            if line.startswith('GTSAM_LIB='):
                return line.split('=', 1)[1]
    return ''


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rotation_between(a, b):
    """Smallest rotation taking unit vector a onto unit vector b."""
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v, c = np.cross(a, b), float(a @ b)
    s = np.linalg.norm(v)
    if s < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1., -1., -1.])
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * ((1 - c) / s ** 2)


def read_states(path):
    """alidarState.txt rows: t, p(3), q(xyzw), v(3), bg(3), ba(3), g(3), ... -> (t, T_world_imu, g)."""
    rows = np.atleast_2d(np.loadtxt(str(path)))
    T = np.repeat(np.eye(4)[None], len(rows), 0)
    for i, r in enumerate(rows):
        T[i, :3, :3] = quat_to_R(*r[4:8])
        T[i, :3, 3] = r[1:4]
    return rows[:, 0], T, rows[:, 17:20]


def read_pcd_xyz(path):
    """Binary PCD written by Voxel-SLAM (pcl::PointXYZI)."""
    data = Path(path).read_bytes()
    end = data.index(b'DATA binary\n') + len(b'DATA binary\n')
    head = data[:end].decode('ascii', 'replace').split('\n')
    fields = next(l for l in head if l.startswith('FIELDS')).split()[1:]
    sizes = [int(v) for v in next(l for l in head if l.startswith('SIZE')).split()[1:]]
    count = int(next(l for l in head if l.startswith('POINTS')).split()[1])
    dtype = np.dtype([(f, '<f4') if s == 4 else (f, 'V%d' % s) for f, s in zip(fields, sizes)])
    rows = np.frombuffer(data, dtype, count, end)
    return np.stack([rows['x'], rows['y'], rows['z']], 1).astype(np.float64)


def fit_plane_2d(a, b):
    """Rotation R (2x2) and translation t minimising |R a + t - b| (Kabsch, no scale)."""
    ca, cb = a.mean(0), b.mean(0)
    U, _, Vt = np.linalg.svd((a - ca).T @ (b - cb))
    D = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, cb - R @ ca


def map_frame(times, T_world_base, gravity, track):
    """4x4 transform from the Voxel-SLAM world into the 2D map frame:
    level with the estimated gravity, fit x/y/yaw to the 2D trajectory, base height -> 0."""
    g = np.median(gravity, axis=0)
    L = np.eye(4)
    L[:3, :3] = rotation_between(-g, np.array([0., 0., 1.]))
    pos = (L[:3, :3] @ T_world_base[:, :3, 3].T).T
    inside = (times >= track[0, 0]) & (times <= track[-1, 0])
    if inside.sum() < 10:
        raise ValueError('2D 궤적과 겹치는 Voxel-SLAM 자세가 부족합니다.')
    ref = np.stack([np.interp(times[inside], track[:, 0], track[:, 1]),
                    np.interp(times[inside], track[:, 0], track[:, 2])], 1)
    R2, t2 = fit_plane_2d(pos[inside, :2], ref)
    A = np.eye(4)
    A[:2, :2], A[:2, 3] = R2, t2
    A[2, 3] = -float(np.median(pos[:, 2]))
    M = A @ L
    moved = np.einsum('ij,nj->ni', M[:3, :3], T_world_base[inside, :3, 3])[:, :2] + M[:2, 3]
    rmse = float(np.sqrt(((moved - ref) ** 2).sum(1).mean()))
    return M, rmse


def settings_yaml(save_dir, imu_from_lidar):
    import yaml
    doc = json.loads(json.dumps(SETTINGS))
    doc['General'].update(save_path=str(save_dir) + '/',
                          extrinsic_tran=[float(v) for v in imu_from_lidar['T']],
                          extrinsic_rota=[float(v) for v in imu_from_lidar['R']])
    return yaml.safe_dump(doc, default_flow_style=None)


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def run_voxelslam(raw_bag, work, imu_from_lidar, progress):
    """Replay the BAG into Voxel-SLAM on a private master. Returns the save directory."""
    import rosbag
    with rosbag.Bag(str(raw_bag)) as bag:
        info = bag.get_type_and_topic_info().topics
        if '/livox/lidar' not in info or '/livox/imu' not in info:
            raise ValueError('원본 BAG에 /livox/lidar 또는 /livox/imu가 없습니다.')
        total = info['/livox/lidar'].message_count
        duration = bag.get_end_time() - bag.get_start_time()
    save = work / 'save'
    save.mkdir()
    (work / 'voxelslam.yaml').write_text(settings_yaml(save, imu_from_lidar))
    port = free_port()
    env = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:%d' % port, ROS_IP='127.0.0.1', ROS_HOME=str(work / 'ros'))
    env.pop('ROS_HOSTNAME', None)
    lib = gtsam_lib()
    if lib:
        env['LD_LIBRARY_PATH'] = lib + ':' + env.get('LD_LIBRARY_PATH', '')
    procs = []

    def start(cmd, name):
        log = open(str(work / (name + '.log')), 'w')
        p = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append((p, log))
        return p

    def ros(*cmd):
        subprocess.run(list(cmd), env=env, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=20)
    try:
        start(['roscore', '-p', str(port)], 'roscore')
        for _ in range(60):
            if subprocess.run(['rosparam', 'list'], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0:
                break
            time.sleep(0.5)
        else:
            raise RuntimeError('Voxel-SLAM용 ROS master가 시작되지 않았습니다.')
        ros('rosparam', 'load', str(work / 'voxelslam.yaml'))
        ros('rosparam', 'set', '/finish', 'false')
        node = start([str(installed())], 'voxelslam')
        time.sleep(3)
        # The node queues every scan (install patch), so the BAG can play faster than the node runs.
        player = start(['rosbag', 'play', '-q', '-r', os.environ.get('VOXELSLAM_PLAY_RATE', '3'), '--topics',
                        '/livox/lidar', '/livox/imu', '--', str(raw_bag)], 'play')
        scans = save / 'scans'
        started, last_count, last_change = time.monotonic(), -1, time.monotonic()
        deadline = started + duration * 4 + 600
        while True:
            if node.poll() is not None:
                raise RuntimeError('Voxel-SLAM이 중간에 종료됐습니다: %s' % (work / 'voxelslam.log'))
            if time.monotonic() > deadline:
                raise RuntimeError('Voxel-SLAM 처리 시간 초과')
            count = sum(1 for _ in scans.glob('*.pcd')) if scans.is_dir() else 0
            if count != last_count:
                last_count, last_change = count, time.monotonic()
            progress(min(0.85, 0.85 * count / max(total, 1)))
            # Done when the BAG has finished and the node has stopped writing scans.
            if player.poll() is not None and time.monotonic() - last_change > 8:
                break
            time.sleep(1)
        ros('rosparam', 'set', '/finish', 'true')
        state = scans / 'alidarState.txt'
        while not (state.is_file() and state.stat().st_size > 0):
            if node.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('Voxel-SLAM 전역 최적화 결과가 저장되지 않았습니다.')
            progress(0.88)
            time.sleep(1)
        size = -1
        while state.stat().st_size != size:       # wait for the file to be complete
            size = state.stat().st_size
            time.sleep(1)
        return scans, total
    finally:
        for p, log in reversed(procs):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, 2)
                    p.wait(timeout=10)
                except Exception:
                    try:
                        os.killpg(p.pid, 9)
                    except Exception:
                        pass
            log.close()


def build(raw_bag, trajectory, params, output, progress=None):
    progress = progress or (lambda value: None)
    started = time.monotonic()
    output = Path(output)
    reason = None
    if not installed():
        reason = 'Voxel-SLAM이 설치되어 있지 않습니다 (deploy/voxelslam/install_voxelslam.sh).'
    elif 'imu_from_lidar' not in params:
        reason = 'LiDAR-IMU 외부 보정값이 없습니다.'
    if reason is None:
        work = Path(tempfile.mkdtemp(prefix='voxelslam_', dir=str(output.parent)))
        try:
            return _build_voxelslam(raw_bag, trajectory, params, output, progress, work, started)
        except Exception as error:   # never lose the 3D map: fall back to point stacking
            reason = 'Voxel-SLAM 실패: %s' % error
            if output.exists():
                shutil.rmtree(str(output))
        finally:
            shutil.rmtree(str(work), ignore_errors=True)
    result = stack_build(raw_bag, trajectory, params, output, progress)
    result['fallback'] = reason
    (output / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    return result


def _build_voxelslam(raw_bag, trajectory, params, output, progress, work, started):
    settings = dict(DEFAULTS, **{k: v for k, v in params.items() if k in DEFAULTS})
    track = np.asarray(trajectory, float)
    if track.ndim != 2 or track.shape[1] != 4 or len(track) < 2:
        raise ValueError('2D 궤적이 부족합니다.')
    track = track[np.argsort(track[:, 0])]
    scans, total = run_voxelslam(raw_bag, work, params['imu_from_lidar'], progress)
    times, T_world_imu, gravity = read_states(scans / 'alidarState.txt')
    if len(times) < MIN_SCAN_RATIO * total:
        raise RuntimeError('처리된 스캔이 %d/%d로 부족합니다.' % (len(times), total))
    imu_from_lidar = np.eye(4)
    imu_from_lidar[:3, :3] = np.asarray(params['imu_from_lidar']['R'], float).reshape(3, 3)
    imu_from_lidar[:3, 3] = params['imu_from_lidar']['T']
    base_from_lidar = np.asarray(params['base_from_lidar'], float).reshape(4, 4)
    imu_to_base = imu_from_lidar @ np.linalg.inv(base_from_lidar)     # T_world_base = T_world_imu @ this
    M, rmse = map_frame(times, T_world_imu @ imu_to_base, gravity, track)
    grid = VoxelGrid(settings['voxel_m'])
    batch, used = [], 0
    for i in range(len(times)):
        pcd = scans / ('%d.pcd' % i)
        if not pcd.is_file():
            continue
        body = read_pcd_xyz(pcd)                       # IMU body frame, de-skewed by Voxel-SLAM
        T = M @ T_world_imu[i]
        rng = np.linalg.norm(body, axis=1)
        body = body[(rng >= settings['min_range_m']) & (rng <= settings['max_range_m'])]
        batch.append(body @ T[:3, :3].T + T[:3, 3])
        used += 1
        if sum(len(b) for b in batch) > 1500000:
            pts = np.concatenate(batch)
            grid.add(pts, np.full(len(pts), 100.))
            batch = []
        if i % 50 == 0:
            progress(0.9 + 0.08 * i / len(times))
    if batch:
        pts = np.concatenate(batch)
        grid.add(pts, np.full(len(pts), 100.))
    xyz, intensity, _ = grid.result(settings['min_hits'])
    if not len(xyz):
        raise ValueError('3D 점이 남지 않았습니다.')
    output.mkdir(parents=True, exist_ok=False)
    if params.get('transport'):
        write_transport(output / 'cloud.npz', xyz, intensity)
        shown = min(len(xyz), settings['preview_points'])
    else:
        write_ply(output / 'cloud.ply', xyz, intensity)
        shown = write_preview(output / 'cloud.bin', xyz, intensity, settings['preview_points'])
    low, high = xyz.min(axis=0), xyz.max(axis=0)
    result = dict(method='3d', engine='voxelslam', points=int(len(xyz)), preview_points=int(shown),
                  scans_used=used, scans_total=int(total), voxel_m=settings['voxel_m'], min_hits=settings['min_hits'],
                  fit_to_2d_rmse_m=round(rmse, 3), bounds=[low.round(3).tolist(), high.round(3).tolist()],
                  wall_seconds=time.monotonic() - started, saved=time.time(), pose_model=POSE_MODEL)
    (output / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    progress(1.0)
    return result


def main(argv):
    if len(argv) != 5:
        print(__doc__, file=sys.stderr)
        return 2
    trajectory = json.loads(Path(argv[2]).read_text())
    params = json.loads(Path(argv[3]).read_text())

    def progress(value):
        print('PROGRESS %.3f' % value, flush=True)
    result = build(argv[1], trajectory, params, argv[4], progress)
    print('RESULT ' + json.dumps(result, ensure_ascii=False), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
