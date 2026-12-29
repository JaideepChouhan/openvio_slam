"""Exercise the relocated CSV extractor on the checked-in IMU-only bag."""
import csv
import math
from pathlib import Path
import subprocess
import sys

import yaml


def test_recorded_imu_export(tmp_path):
    root = Path(__file__).resolve().parents[2]
    calibration = root / 'tools/calibration/imu_noise_calibration'
    bag = calibration / 'imu_static_new'
    info = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    expected = next(topic['message_count'] for topic in info['topics_with_message_count']
                    if topic['topic_metadata']['name'] == '/imu')
    output = tmp_path / 'imu.csv'
    subprocess.run([sys.executable, calibration / 'extract_imu.py', bag, output], check=True)
    with output.open(newline='') as stream:
        rows = csv.reader(stream)
        assert next(rows) == ['timestamp', 'gx', 'gy', 'gz', 'ax', 'ay', 'az']
        samples = list(rows)
    assert len(samples) == expected == 5259
    assert all(len(row) == 7 and all(math.isfinite(float(v)) for v in row) for row in samples)
    assert float(samples[-1][0]) > float(samples[0][0])
