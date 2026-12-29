"""Offline diagnostics for imu_capture.py recordings, independent of ROS."""
import sys
import argparse
import operator
import struct
from collections import Counter
from functools import reduce
from pathlib import Path

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))


from tools.imu_capture import HEADER

PAYLOAD = {0x55: struct.Struct("<I9f"), 0x56: struct.Struct("<I6B"),
           0x57: struct.Struct("<I8B2H")}


def decode(stream, probes=None):
    """Use receipt time of the final chunk of a packet, including batched reads."""
    samples, events = [], []
    destinations = {0x55: samples, 0x56: events, 0x57: probes}
    bad = skipped = 0
    stop_ns = None
    buf = bytearray()
    while header := stream.read(HEADER.size):
        if len(header) != HEADER.size:
            break
        ns, size = HEADER.unpack(header)
        if not size:
            stop_ns = ns
            continue
        chunk = stream.read(size)
        if len(chunk) < size:
            break
        buf.extend(chunk)
        while len(buf) >= 2:
            fmt = PAYLOAD.get(buf[1]) if buf[0] == 0xaa else None
            if fmt:
                length = fmt.size + 3
                if len(buf) < length:
                    break
                if reduce(operator.xor, buf[2:length]) == 0:
                    rows = destinations[buf[1]]
                    if rows is not None:
                        rows.append((ns, *fmt.unpack_from(buf, 2)))
                    del buf[:length]
                    continue
                bad += 1
            del buf[0]
            skipped += 1
    totals = dict(bad_xor=bad, discarded=skipped, tail=len(buf), partial_chunk=bool(header))
    if stop_ns is not None and samples:
        totals['final_sample_age_s'] = (stop_ns-samples[-1][0])/1e9
    return np.array(samples, float), events, totals


def address_stats(probes):
    """Count sequential WHO_AM_I probes without treating unread FF as an ID."""
    modes, status, ids = Counter(), Counter(), Counter()
    discontinuities = reads69 = match69 = alternate_only = both_low = 0
    last = None
    for _, _, phase, expected, s69, id69, s68, id68, before, after, _, seq in probes:
        if last is not None and seq != (last + 1) % 65536:
            discontinuities += 1
        last = seq
        modes[phase] += 1
        status[s69, s68] += 1
        if s69 == s68 == 5 and before == after == 0:
            both_low += 1
        if s68 == 0:
            ids[id68] += 1
        if s69 == 0:
            reads69 += 1
            if expected not in (0, 255) and id69 == expected:
                match69 += 1
                if s68 == 2:
                    alternate_only += 1
    return dict(pairs=sum(modes.values()), phase=dict(modes), status_69_68=dict(status),
                dual_timeouts_lines_low_before_after=both_low,
                who68=dict(ids), reads69=reads69, matching69=match69,
                matching69_with_68_nack=alternate_only, sequence_breaks=discontinuities)


def fault_context(s, events):
    """Bracket each firmware fault by serial order, including an open-ended loss."""
    for ns, tick, first, retry, who, power, gyro, accel in events:
        i = np.searchsorted(s[:, 0], ns)
        row = dict(tick=tick, first=first, retry=retry, registers=bytes(
            (who, power, gyro, accel)).hex(' '), gap_ms=None)
        if i and (i == len(s) or s[i, 0] > ns):
            row['previous_dps'] = round(float(np.rad2deg(np.linalg.norm(s[i-1, 2:5]))), 2)
            if i < len(s):
                row['gap_ms'] = int(intervals(s[i-1:i+1, 1])[0])
        yield row


def intervals(ticks):
    return np.diff(ticks.astype(np.int64)) % (1 << 32)


def window_stats(s, events, start, end):
    """Select by receipt time. Count firmware faults even after the last sample."""
    if not len(s) or not 0 <= start < end:
        raise ValueError("Need samples and a nonempty time window")
    origin = s[0, 0]
    begin = origin + start * 1e9
    stop = origin + end * 1e9
    i, j = np.searchsorted(s[:, 0], [begin, stop])
    window = s[i:j]
    faults = [row for row in events if begin <= row[0] < stop]
    stats = dict(window_faults=len(faults), window_failed_retries=sum(
        row[3] != 0 for row in faults))
    if np.isfinite(stop):
        # Do not mistake a silent end of a requested interval for healthy delivery.
        # This may also include time outside the recording.
        stats['uncovered_end_s'] = (stop - (window[-1, 0] if len(window) else begin)) / 1e9
    if len(window) and i:
        stats['entry_dt_ms'] = int(intervals(s[i-1:i+1, 1])[0])
    if len(window) >= 2:
        stats.update(summarize(window))
    else:
        stats['samples'] = len(window)
    return window, stats


def summarize(s):
    """Gyro units are degrees/s, acceleration is firmware m/s² except where labelled."""
    if len(s) < 2 or not np.isfinite(s[:, :8]).all():
        raise ValueError("Need at least two finite IMU samples")
    dt = intervals(s[:, 1])
    arrivals = np.diff(s[:, 0]) * 1e-6
    g = np.rad2deg(s[:, 2:5])
    a = s[:, 5:8]
    norm = np.linalg.norm
    speed = norm(g, axis=1)
    summary = dict(
        samples=len(s), arrival_span_s=(s[-1, 0]-s[0, 0])*1e-9,
        dt_ms_max=int(dt.max()), zero_dt=int(sum(dt == 0)),
        gaps_over_15ms=int(sum(dt > 15)), gaps_over_50ms=int(sum(dt > 50)),
        receipt_ms_p99_max=np.percentile(arrivals, [99, 100]),
        receipt_over_15ms=int(sum(arrivals > 15)),
        repeated_six_axis=int(np.all(np.diff(s[:, 2:8], axis=0) == 0, axis=1).sum()),
        gyro_mean=g.mean(0), gyro_sd=g.std(0, ddof=1),
        gyro_peak_xyz=abs(g).max(0), gyro_norm_max=speed.max(),
        gyro_norm_p95=np.percentile(speed, 95),
        samples_above_10dps=int((speed > 10).sum()),
        accel_mean=a.mean(0), accel_sd=a.std(0, ddof=1),
        accel_peak_xyz_g=abs(a).max(0)/9.80665,
        accel_norm_min_max_g=np.percentile(norm(a, axis=1)/9.80665, [0, 100]),
        near_rail=int(np.any(np.c_[abs(g)/2000, abs(a)/(8*9.80665)] >= .98, axis=1).sum()),
    )
    if np.all((dt > 0) & (dt <= 15)):
        summary.update(hz=1000/dt.mean(), gyro_path_deg=dt @ speed[1:]/1000)
    return summary


def stationary(s, gain, offset, publisher_gain):
    """Only apply to known holds. Use the mean force as an approximate up axis."""
    dt = intervals(s[:, 1])
    if not len(dt) or not np.all((dt > 0) & (dt <= 15)):
        raise ValueError("Discontinuous hold")
    a = s[:, 5:8].mean(0)
    published = a * publisher_gain
    local = (published-offset)*gain
    g = np.rad2deg(s[:, 2:5])
    up = local / np.linalg.norm(local)
    mean_angle = dt @ g[1:]/1000
    return dict(force_norm_unscaled_published_local=np.linalg.norm(
        [a, published, local], axis=1),
        gyro_vertical_dps=g.mean(0) @ up, integrated_vertical_deg=mean_angle @ up)


def tilt_check(s, gain, offset, publisher_gain, hold_s=3):
    """Compare gyro-integrated up with the independent final mean force direction."""
    from scipy.spatial.transform import Rotation

    dt = intervals(s[:, 1])
    t = np.r_[0., dt.cumsum()/1000]
    if hold_s <= 0 or t[-1] < 2*hold_s or not np.all((dt > 0) & (dt <= 15)):
        raise ValueError("Need continuous motion bracketed by two stationary holds")
    start, end = s[t < hold_s], s[t > t[-1]-hold_s]
    for hold in (start, end):
        if (np.linalg.norm(hold[:, 2:5], axis=1).max() > .02 or
                np.linalg.norm(hold[:, 5:8].std(0)) > .1):
            raise ValueError("Motion in endpoint hold")

    def up(hold):
        f = (hold[:, 5:8].mean(0)*publisher_gain-offset)*gain
        return f/np.linalg.norm(f)

    def error(bias):
        rate = (s[1:, 2:5]+s[:-1, 2:5])*.5 - bias
        # R maps current body to initial body. Apply the increments in order.
        R = np.eye(3)
        for step in Rotation.from_rotvec(rate * (dt[:, None]/1000)).as_matrix():
            R = R @ step
        return np.rad2deg(np.arccos(np.clip(up(start) @ R @ up(end), -1., 1.)))

    return dict(tilt_error_deg=error(0),
                tilt_error_pre_hold_bias_deg=error(start[:, 2:5].mean(0)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture', type=Path)
    p.add_argument('--start', type=float, default=0, help='receipt seconds from first packet')
    p.add_argument('--end', type=float, default=float('inf'), help='exclusive receipt seconds')
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--hold', type=Path, help='Indoor15 profile for a known stationary window')
    mode.add_argument('--tilt', type=Path, help='Indoor15 profile for motion with 3 s still ends')
    p.add_argument('--publisher-gain', type=float, default=.9405)
    args = p.parse_args()
    probes = []
    with args.capture.open('rb') as stream:
        s, events, totals = decode(stream, probes)
    print("Whole file", totals)
    if probes:
        print("Whole file probes", address_stats(probes))
    if len(s):
        for event in fault_context(s, events):
            print("Whole file fault", event)
    if not len(s):
        p.error("No complete sample")
    window, report = window_stats(s, events, args.start, args.end)
    if probes:
        print("Window probes", address_stats(
            p for p in probes if args.start <= (p[0]-s[0, 0])/1e9 < args.end))
    if args.hold or args.tilt:
        import yaml
        config = yaml.safe_load((args.hold or args.tilt).read_text())
        profile = config['estimator']['visual_velocity_accel_calibration']
        check = stationary if args.hold else tilt_check
        report.update(check(window, profile['gain'], profile['offset_mps2'], args.publisher_gain))
    for name, value in report.items():
        print(name, np.round(value, 6))


if __name__ == '__main__':
    main()
