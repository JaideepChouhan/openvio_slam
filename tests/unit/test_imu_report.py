from io import BytesIO
from functools import reduce
import operator

import numpy as np
import pytest

from tools.imu_report import HEADER, PAYLOAD, decode, stationary, summarize, tilt_check


def packet(kind, tick, *values):
    payload = PAYLOAD[kind].pack(tick, *values)
    return bytes([0xaa, kind]) + payload + bytes([reduce(operator.xor, payload)])


def test_decode_partial_corrupt_and_batched():
    sample = packet(0x55, 10, *range(9))
    fault = packet(0x56, 20, 5, 5, 255, 255, 255, 255)
    bad = sample[:-1] + bytes([sample[-1] ^ 1])
    parts = [b'\xfc' + bad + sample[:1], sample[1:] + fault + sample[:8]]
    chunks = b''.join(HEADER.pack(i, len(x)) + x for i, x in enumerate(parts))
    samples, events, totals = decode(BytesIO(chunks))
    np.testing.assert_equal(samples, [[1, 10, *range(9)]])
    assert events == [(1, 20, 5, 5, 255, 255, 255, 255)]
    assert totals == dict(bad_xor=1, discarded=44, tail=8, partial_chunk=False)
    assert decode(BytesIO(chunks[:-1]))[2]['partial_chunk']


def fixture():
    s = np.zeros((1001, 11))
    s[:, 0] = np.arange(len(s))*1e7
    s[:, 1] = (np.arange(len(s))*10-100) % (1 << 32)
    s[:, 7] = 9.81
    return s


def test_clock_wrap_resets_and_batched_delivery():
    s = fixture()
    s[2, 0] = s[1, 0]
    assert summarize(s)['hz'] == 100
    assert summarize(s)['receipt_over_15ms'] == 1
    s[500:, 1] -= s[500, 1]
    report = summarize(s)
    assert report['gaps_over_50ms'] == 1 and 'hz' not in report
    for check in stationary, tilt_check:
        with pytest.raises(ValueError):
            check(s, 1, 0, 1)


def test_rest_units_and_per_axis_limits():
    s = fixture()
    s[:, 4] = np.deg2rad(.1)
    report = stationary(s, 2, [0, 0, .19], 1)
    assert report['integrated_vertical_deg'] == pytest.approx(1)
    assert report['force_norm_unscaled_published_local'][2] == pytest.approx(19.24)
    s[1, 3] = np.deg2rad(1999)
    s[2, 5] = -8*9.80665
    assert summarize(s)['near_rail'] == 2


def test_integrated_roll_and_independent_end_hold():
    s = fixture()
    s[:, 2] = np.deg2rad(.1)
    s[400:600, 2] += np.deg2rad(45)
    s[600:, 6:8] = [9.81, 0]
    report = tilt_check(s, 1, 0, 1)
    assert report['tilt_error_deg'] == pytest.approx(1)
    assert report['tilt_error_pre_hold_bias_deg'] < .0001
    s[-1, 2] = .5
    with pytest.raises(ValueError, match="Motion"):
        tilt_check(s, 1, 0, 1)


def test_fault_and_unfinished_recovery_are_separate_from_valid_data():
    from tools.imu_report import fault_context

    data = [packet(0x55, 1, *range(9)), packet(0x56, 11, 5, 32, 112, 1, 0, 0),
            packet(0x55, 287, *range(9)), packet(0x56, 297, 6, 5, 255, 255, 255, 255)]
    buf = b''.join(HEADER.pack(i*10**9, len(x)) + x for i, x in enumerate(data))
    s, faults, totals = decode(BytesIO(buf + HEADER.pack(9*10**9, 0)))
    assert len(s) == 2 and len(faults) == 2
    assert totals['final_sample_age_s'] == 7
    recovered, failed = fault_context(s, faults)
    assert recovered['gap_ms'] == 286 and recovered['registers'] == '70 01 00 00'
    assert failed['gap_ms'] is None


def test_window_retains_fault_after_last_sample_and_reports_missing_tail():
    from tools.imu_report import window_stats

    s = fixture()
    events = [(10_010_000_000, 10_010, 6, 5, 255, 255, 255, 255)]
    _, stats = window_stats(s, events, 8, 12)
    assert stats['window_faults'] == stats['window_failed_retries'] == 1
    assert stats['uncovered_end_s'] == 2
    assert stats['samples'] == 201 and stats['dt_ms_max'] == 10
    _, silent = window_stats(s, events, 10.005, 12)
    assert silent['window_faults'] == 1 and silent['samples'] == 0
    assert silent['uncovered_end_s'] == pytest.approx(1.995)


def test_window_shows_interval_crossing_boundary_and_excludes_end():
    from tools.imu_report import window_stats

    s = fixture()
    s[500:, 1] += 500
    s[500:, 0] += 500e6
    s[501, 2] = np.deg2rad(100.)
    events = [(5_020_000_000, 5020, 5, 0, 112, 1, 24, 16)]
    _, stats = window_stats(s, events, 5.02, 6)
    assert stats['window_faults'] == 1 and stats['window_failed_retries'] == 0
    assert stats['entry_dt_ms'] == 510
    assert stats['samples_above_10dps'] == 1 and stats['samples'] == 50
    assert window_stats(s, events, 0, 5.02)[1]['window_faults'] == 0


def test_address_probes_including_unread_ids_wrap_and_wrong_identity():
    from tools.imu_report import address_stats

    rows = [(0, 112, 2, 255, 0, 112), (1, 112, 0, 112, 2, 255),
            (2, 112, 5, 255, 5, 255), (2, 112, 0, 113, 0, 112),
            (3, 0, 0, 0, 2, 255)]
    parts = [packet(0x57, i, *row, *((0, 0) if i == 2 else (3, 3)), 256, (65535+i) % 65536)
             for i, row in enumerate(rows)]
    parts.insert(2, packet(0x56, 1, 2, 2, 255, 255, 255, 255))
    parts.insert(0, packet(0x55, 0, *range(9)))
    data = b''.join(parts)
    chunks = HEADER.pack(1, len(data)) + data
    probes = []
    samples, events, totals = decode(BytesIO(chunks), probes)
    assert len(samples) == len(events) == 1 and totals['discarded'] == 0
    stats = address_stats(iter(probes))
    assert stats['pairs'] == 5 and stats['sequence_breaks'] == 0
    assert stats['dual_timeouts_lines_low_before_after'] == 1
    assert stats['reads69'] == 3
    assert stats['matching69'] == stats['matching69_with_68_nack'] == 1
    assert stats['who68'] == {112: 2}
    assert address_stats(probes[::2])['sequence_breaks'] == 2
