"""Read-only residual check of the calibrated PX4 FRD IMU stream."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

from analyze_static_imu import DTYPE, HZ, seconds


# Specific force points up. Repeat upright as a held-out check.
FACES = [('正常平放，机顶朝上', -3), ('倒放，机底朝上', 3),
         ('机头朝上', 1), ('机头朝下', -1), ('机身右侧朝上', 2),
         ('机身左侧朝上', -2), ('再次正常平放，机顶朝上', -3)]


def check_face(path, direction):
    raw = np.fromfile(path, DTYPE)
    if not 11.9*HZ <= len(raw) <= 12.1*HZ:
        raise ValueError('采样数量异常')
    means, good, quality = seconds(path, len(raw)//HZ)
    if not good.all() or quality['timing_breaks'] or np.any(raw['cal'] != raw['cal'][0]):
        raise ValueError('有移动、丢样或校准变化，请放稳后重试')
    avg = means.mean(axis=0)
    axis = abs(direction)-1
    if np.sign(direction)*avg[3+axis] < 9.3 or np.linalg.norm(np.delete(avg[3:], axis)) > 1.0:
        raise ValueError('朝向不对或倾斜太大，请检查机头和机身方向')
    return dict(gyro_rad_s=avg[:3].tolist(), accel_m_s2=avg[3:].tolist(),
                cal=raw['cal'][0].tolist(), timestamp_us=int(raw['stamp'][0]), quality=quality)


def solve(poses, gravity=9.81):
    if len(poses) != len(FACES) or any(p['cal'] != poses[0]['cal'] for p in poses):
        raise ValueError('数据不全或采集期间校准发生变化，需重新采集')
    a = np.array([p['accel_m_s2'] for p in poses])
    if np.linalg.norm(a[0]-a[-1]) > .10:
        raise ValueError('前后平放不一致，请检查支撑面和振动')
    # Fit a diagonal ellipsoid to six measured gravity vectors. This allows
    # small face tilts. A common error in g affects scale, not the center.
    v = a[:6]/gravity
    design = np.column_stack((v*v, v))
    if np.linalg.cond(design) > 5:
        raise ValueError('六面数据几何条件不足')
    diag, linear = np.split(np.linalg.solve(design, np.ones(6)), 2)
    if np.any(diag <= 0):
        raise ValueError('六面数据不能拟合有效椭球')
    center = -.5*linear/diag
    scale = np.sqrt(diag/(1+diag@(center**2)))
    bias = center*gravity
    closure = float(np.linalg.norm((a[-1]-bias)*scale)-gravity)
    if np.max(abs(scale-1)) > .05 or np.max(abs(bias)) > .5 or abs(closure) > .03:
        raise ValueError('残差或尺度超出复核范围，请复查原始数据')
    return dict(accel_bias_m_s2=bias.tolist(), accel_scale_correction=scale.tolist(),
                gravity_reference_m_s2=gravity, upright_check_error_m_s2=closure,
                gyro_mean_rad_s=np.mean([p['gyro_rad_s'] for p in poses], axis=0).tolist(),
                scope='Residual check only. FRD. No PX4 or estimator parameter writes.')


def check_recording(parent):
    service = subprocess.run(['systemctl', '--user', 'is-active', 'x5-imu-static'],
                             capture_output=True, text=True)
    if service.stdout.strip() in ('active', 'activating', 'deactivating', 'reloading'):
        sys.exit('静置采集或分析仍在进行，请保持飞机静止，稍后再运行。')
    if service.stdout.strip() not in ('inactive', 'unknown'):
        sys.exit('无法确认静置任务已正常结束，请先检查 x5-imu-static 服务。')
    latest = max(parent.parent.glob('static-*/status.json'), key=lambda p: p.stat().st_mtime, default=None)
    if latest and json.loads(latest.read_text()).get('state') != 'recorded':
        # A checkpoint from before this boot cannot describe a live recorder.
        boot = int(next(line.split()[1] for line in Path('/proc/stat').read_text().splitlines()
                        if line.startswith('btime ')))
        if max(latest.stat().st_mtime, (latest.parent/'imu.bin').stat().st_mtime) >= boot:
            sys.exit(f'静置录制尚未正常完成，请先检查 {latest}。')
        print('上次长录在本次开机前中断，原文件保留。')


def resume_poses(out, boot_id):
    if (out/'boot_id').read_text().strip() != boot_id:
        sys.exit('板端已重启，请重新进行六面复核。')
    if (out/'residuals.json').exists():
        sys.exit('本组已完成，请查看 residuals.json。')
    saved = json.loads((out/'poses.json').read_text()) if (out/'poses.json').exists() else []
    if len(saved) > len(FACES):
        sys.exit('已保存的姿态数量异常。')
    for i, pose in enumerate(saved):
        folder = out/pose['folder']
        if folder.resolve().parent != out or pose['direction'] != FACES[i][1]:
            sys.exit('姿态目录或顺序异常。')
        entry = check_face(folder/'imu.bin', pose['direction'])
        if any(pose[key] != entry[key] for key in ('timestamp_us', 'cal', 'gyro_rad_s', 'accel_m_s2')):
            sys.exit('复核记录与原始数据不一致。')
    return saved


def main():
    parent = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--resume', help='继续同一次开机下的 faces-... 目录')
    args = parser.parse_args()
    check_recording(parent)
    boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    if args.resume:
        out = (parent/args.resume).resolve()
        if out.parent != parent or not out.name.startswith('faces-') or not out.is_dir():
            sys.exit('找不到指定的六面复核目录。')
        poses = resume_poses(out, boot_id)
    else:
        out = Path(tempfile.mkdtemp(prefix=datetime.now().strftime('faces-%Y%m%d-%H%M%S-'), dir=parent))
        (out/'boot_id').write_text(boot_id+'\n')
        poses = []
    print('仅复核传感器输出。保持电机停止，用稳定支撑固定机身。数据保存到', out)
    for i, (text, direction) in enumerate(FACES[len(poses):], len(poses)+1):
        while True:
            try:
                input(f'{i}/7 {text}。放稳后按回车，保持静止约 12 秒，等待下一条提示。')
            except EOFError:
                print(f'\n已保存 {len(poses)} 组，可用 start-check --resume {out.name} 继续。')
                return
            folder = Path(tempfile.mkdtemp(prefix=f'pose-{i}-', dir=out))
            subprocess.run([sys.executable, str(parent/'record_static_imu.py'), str(folder), '--seconds', '12'],
                           check=True, stdout=subprocess.DEVNULL)
            try:
                entry = check_face(folder/'imu.bin', direction)
            except ValueError as error:
                print(error)
                continue
            if poses and (entry['cal'] != poses[0]['cal'] or entry['timestamp_us'] <= poses[-1]['timestamp_us']):
                sys.exit('校准计数或时间戳发生变化，请重新进行六面复核。')
            entry.update(direction=direction, folder=folder.name)
            poses.append(entry)
            tmp = out/'poses.tmp'
            tmp.write_text(json.dumps(poses, indent=2)+'\n')
            tmp.replace(out/'poses.json')
            print(f'第 {i} 组通过，已保存。', flush=True)
            break
    result = solve(poses)
    (out/'residuals.json').write_text(json.dumps(result, indent=2)+'\n')
    print('复核完成，未修改任何参数。加速度计三轴残余零偏估计 (m/s²)', result['accel_bias_m_s2'])


if __name__ == '__main__':
    main()
