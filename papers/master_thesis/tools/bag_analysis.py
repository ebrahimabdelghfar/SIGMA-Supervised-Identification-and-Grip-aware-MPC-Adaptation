"""Plant-side measurements from the rosbags of the revision runs (graphs/control/<run>/raw/bag).

Per run it reports:
  axle_slope    initial slope d(F_y/F_z)/d alpha of each axle, from ground-truth
                wheel forces at small slip and negligible longitudinal slip;
  physx_r2      R^2 of the PhysX closed form (Eq. 3.1-3.2) against each wheel's
                measured lateral force, pure-slip samples and all samples;
  cog_height    h from the measured longitudinal and lateral load transfer;
  rear_usage    rear friction usage sqrt(F_x^2 + F_y^2)/(mu F_z) with F_x from
                m a_x plus drag (independent of the tire_forces F_x channel),
                and the same with the tire_forces F_x channel for comparison;
  grip_use      realised |a_y|/(mu g) from the IMU, under the MPC only;
  motor_vs_tire correlation of the motors topic torque with the tire channel.
Requires ROS 2 sourced. Usage: python3 bag_analysis.py <run> [<run> ...]
"""
import json
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

R = Path(__file__).resolve().parents[3]
G, M, LF, LR, TRACK, RW = 9.81, 255.0, 0.738142, 0.795262, 1.203, 0.258
L = LF + LR
K_Y, K_X = 17.0, 2.0


def read(bag, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    while reader.has_next():
        name, data, t_ns = reader.read_next()
        out[name].append((t_ns * 1e-9, deserialize_message(data, get_message(types[name]))))
    return out


def s1(k):
    return np.minimum(1.0, k - k**2 / 3 + k**3 / 27)


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def analyse(run):
    bag = R / 'graphs' / 'control' / run / 'raw' / 'bag'
    d = read(bag, ['/sim/feedback/tire_forces', '/sim/feedback/imu', '/odom', '/mpc/status',
                   '/drive', '/sim/feedback/motors'])
    tf = d['/sim/feedback/tire_forces']
    t = np.array([m.stamp.sec + m.stamp.nanosec * 1e-9 for _, m in tf])
    wall = np.array([w for w, _ in tf])
    a = np.array([m.slip_angle for _, m in tf])
    fz = np.array([m.normal_load for _, m in tf])
    fy = np.array([m.lateral_force for _, m in tf])
    fx = np.array([m.longitudinal_force for _, m in tf])
    sr = np.array([m.slip_ratio for _, m in tf])
    mu = np.array([m.tire_friction for _, m in tf])[:, 0]
    out = {'n_tire_samples': int(len(t))}

    # Static wheel loads: first samples, car at rest on the spawn point.
    rest = fz[:5].mean(axis=0)
    out['static_wheel_loads_N'] = [round(float(x), 1) for x in rest]
    out['static_front_share'] = float(rest[:2].sum() / rest.sum())
    out['static_total_kg'] = float(rest.sum() / G)
    moving = (np.abs(fy).sum(axis=1) > 1.0) & (mu > 0.05)

    slopes = {}
    for axle, idx in (('front', [0, 1]), ('rear', [2, 3])):
        aa = a[:, idx].mean(axis=1)
        ratio = fy[:, idx].sum(axis=1) / fz[:, idx].sum(axis=1)
        sel = moving & (np.abs(aa) < 0.015) & (np.abs(aa) > 0.002) & np.all(np.abs(sr[:, idx]) < 0.02, axis=1)
        slopes[axle] = dict(slope=float(np.sum(aa[sel] * ratio[sel]) / np.sum(aa[sel]**2)), n=int(sel.sum()))
    out['axle_slope'] = slopes

    # PhysX closed form per wheel; rest load per wheel from the static samples.
    clat = rest * K_Y * s1(3 * (fz / rest) / K_X)
    k = clat * np.abs(np.tan(a)) / (mu[:, None] * fz)
    pred = np.sign(a) * mu[:, None] * fz * s1(k)
    def r2(sel):
        sel = sel & np.isfinite(pred)
        y, p = fy[sel], pred[sel]
        return float(1 - np.sum((y - p)**2) / np.sum((y - y.mean())**2)), int(sel.sum())
    pure = moving[:, None] & (np.abs(sr) < 0.02) & (fz > 50)
    every = moving[:, None] & (fz > 50)
    out['physx_r2'] = dict(pure_slip=r2(pure), all=r2(every))

    # IMU accelerations on the tire-force clock (nearest sample by bag receive time).
    imu = d['/sim/feedback/imu']
    iw = np.array([w for w, _ in imu])
    ax = np.array([m.linear_acceleration.x for _, m in imu])
    ay = np.array([m.linear_acceleration.y for _, m in imu])
    j = np.clip(np.searchsorted(iw, wall), 0, len(iw) - 1)
    ax_t, ay_t = ax[j], ay[j]

    # Load transfer: front axle load change against a_x, left-right against a_y.
    dfront = fz[:, :2].sum(axis=1) - rest[:2].sum()
    sel = moving & (np.abs(ay_t) < 1.0)
    h_lon = -np.polyfit(ax_t[sel], dfront[sel], 1)[0] * L / M
    dlr = (fz[:, 0] + fz[:, 2]) - (fz[:, 1] + fz[:, 3])
    sel = moving & (np.abs(ax_t) < 1.0)
    h_lat = np.polyfit(ay_t[sel], dlr[sel], 1)[0] * TRACK / (2 * M)
    # The published loads turned out not to carry the transfer, so report the
    # correlations alongside the implied heights.
    out['cog_height'] = dict(from_longitudinal_m=float(h_lon), from_lateral_m=float(h_lat),
                             corr_front_load_ax=float(np.corrcoef(ax_t[moving], dfront[moving])[0, 1]),
                             corr_lr_load_ay=float(np.corrcoef(ay_t[moving], dlr[moving])[0, 1]),
                             wheel_load_p1_p99=[[round(float(x)) for x in np.percentile(fz[moving], q, axis=0)]
                                                for q in (1, 99)])

    # MPC phase on the tire clock, from the manager's /drive writer state is not
    # in the bag; use the MPC status stream's span as the MPC window.
    st = d['/mpc/status']
    if st:
        mpc = (wall >= st[0][0]) & (wall <= st[-1][0])
    else:
        mpc = moving
    od = d['/odom']
    ow = np.array([w for w, _ in od])
    vx = np.array([m.twist.twist.linear.x for _, m in od])
    v_t = vx[np.clip(np.searchsorted(ow, wall), 0, len(ow) - 1)]

    # A departure ends in a spin or a stop off the track: cut the samples at the
    # first stop below 3 m/s after the car has been above 10 m/s.
    fast = np.where(v_t > 10.0)[0]
    stop = np.where((v_t < 3.0) & (np.arange(len(v_t)) > (fast[0] if len(fast) else len(v_t))))[0]
    if len(stop):
        mpc = mpc & (wall < wall[stop[0]] - 2.0)
        out['cut_at_departure_wall'] = float(wall[stop[0]] - wall[0])
    fzr = fz[:, 2:].sum(axis=1)
    fyr = fy[:, 2:].sum(axis=1)
    for name, cd in (('cd_0.31', 0.31), ('cd_0.50', 0.50)):
        # Drive force on the rear from Newton: m a_x + drag (front wheels roll free).
        fxr = M * ax_t + cd * v_t**2
        use = np.sqrt(fxr**2 + fyr**2) / (mu * fzr)
        drive = mpc & moving & (ax_t > 0.2)
        out.setdefault('rear_usage', {})[name] = dict(
            p50=float(np.percentile(use[mpc & moving], 50)), p99=float(np.percentile(use[mpc & moving], 99)),
            p99_drive=float(np.percentile(use[drive], 99)) if drive.any() else None)
    tele = np.sqrt(fx[:, 2:].sum(axis=1)**2 + fyr**2) / (mu * fzr)
    out['rear_usage']['tire_forces_fx'] = dict(p50=float(np.percentile(tele[mpc & moving], 50)),
                                               p99=float(np.percentile(tele[mpc & moving], 99)))
    out['fx_channel_corr_with_m_ax'] = float(np.corrcoef(fx[mpc & moving].sum(axis=1),
                                                          (M * ax_t)[mpc & moving])[0, 1])
    util = np.abs(ay_t) / (mu * G)
    out['grip_use_imu'] = dict(p50=float(np.percentile(util[mpc & moving], 50)),
                               p95=float(np.percentile(util[mpc & moving], 95)),
                               p99=float(np.percentile(util[mpc & moving], 99)),
                               max=float(util[mpc & moving].max()))

    mot = d['/sim/feedback/motors']
    if mot:
        mw = np.array([w for w, _ in mot])
        tq = np.array([[json.loads(m.data)[k]['torque'] for k in ('back_left', 'back_right')]
                       for _, m in mot]).sum(axis=1)
        tq_t = tq[np.clip(np.searchsorted(mw, wall), 0, len(mw) - 1)]
        sel = mpc & moving
        out['motor_torque_vs'] = dict(
            corr_with_tire_fx=float(np.corrcoef(tq_t[sel], fx[sel, 2:].sum(axis=1))[0, 1]),
            corr_with_m_ax=float(np.corrcoef(tq_t[sel], (M * ax_t)[sel])[0, 1]))
    return out


def main():
    print(json.dumps({run: analyse(run) for run in sys.argv[1:]}, indent=1))


if __name__ == '__main__':
    main()
