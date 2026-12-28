"""Camera geometry contracts across the phone, launch and estimator."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from openvio_slam.utils.rig import launch_parameters, load_profile
from tools.phone_relay import camera_page, Clock


def write_profile(tmp_path, size):
    profile = dict(camera_time_offset_ms=0.,
                   camera=dict(size=size, d=[0.] * 5,
                               k=[[700, 0, 400], [0, 700, 300], [0, 0, 1]]),
                   extrinsic=dict(p_IC=[0., 0., 0.],
                                  R_IC=[[1, 0, 0], [0, 1, 0], [0, 0, 1]]))
    path = tmp_path / "rig.yaml"
    path.write_text(yaml.safe_dump(profile))
    return path


def test_calibrated_raster_propagates(tmp_path):
    path = write_profile(tmp_path, [800, 600])
    params = launch_parameters(path)
    size = load_profile(path)[-1]
    assert tuple(int(params['calib_' + axis]) for axis in ('width', 'height')) == size
    assert '<canvas id="canvas" width="800" height="600">' in camera_page(size)
    assert '<canvas id="canvas" width="640" height="480">' in camera_page()


@pytest.mark.parametrize("size", [[480, 640], [640, 0], [640, 480.5], [], None])
def test_reject_invalid_raster(tmp_path, size):
    with pytest.raises(ValueError, match="dimensions"):
        load_profile(write_profile(tmp_path, size))


def test_geometry_never_counts_as_clock_reply(capsys):
    socket = Mock()
    Clock.on_message(socket, '{"geometry":{"display":[800,600],"secret":"omit"}}')
    Clock.on_message(socket, 'invalid')
    output = capsys.readouterr().out
    assert '800' in output and 'secret' not in output
    socket.write_message.assert_not_called()
    Clock.on_message(socket, 'time')
    assert socket.write_message.call_args.args[0]['host'] > 0


def test_vio_drops_incompatible_frames_before_imu_consumption(monkeypatch):
    pytest.importorskip('rclpy')
    # Match the executable entry point used by CMake and benchmark_vio.
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "openvio_slam/ros"))
    from vio_node import OpenVIOSLAMNode
    node = Mock(_pacer=None, _camera_ready=False, _calib_size=(800, 600))
    OpenVIOSLAMNode._camera_info_callback(node, SimpleNamespace(width=600, height=800))
    assert not node._camera_ready
    node._camera_ready = True
    node._camera_model = SimpleNamespace(width=800, height=600)
    image = SimpleNamespace(width=600, height=800, encoding='bgr8', step=1800,
                            data=bytes(800 * 600 * 3))
    OpenVIOSLAMNode._image_callback(node, image)
    image.width, image.height = 800, 600
    OpenVIOSLAMNode._image_callback(node, image)  # still the wrong stride
    node._img_queue.put.assert_not_called()
    image.step = 2400
    OpenVIOSLAMNode._image_callback(node, image)
    node._img_queue.put.assert_called_once_with(image)
