from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

pytest.importorskip("rclpy")
from openvio_slam.utils.local_transport import configure_local_transport

PROFILE = Path(__file__).resolve().parents[1] / 'config' / 'imu_loopback.xml'
RMW = 'rmw_fastrtps_cpp'


def test_imu_profile_only_uses_local_unicast():
    tree = ET.parse(PROFILE)
    for element in tree.iter():
        element.tag = element.tag.split('}')[-1]
    assert tree.findtext('.//type') == 'UDPv4'
    assert tree.findtext('.//useBuiltinTransports') == 'false'
    assert tree.findtext('.//transport_id') == tree.findtext('.//userTransports/transport_id')
    assert tree.findtext('.//interfaceWhiteList/address') == '127.0.0.1'
    assert tree.findtext('.//initialPeersList/locator/udpv4/address') == '127.0.0.1'
    assert tree.findtext('.//metatrafficUnicastLocatorList/locator/udpv4/address') == '127.0.0.1'
    assert [a.text for a in tree.findall('.//address')] == ['127.0.0.1'] * 3


@pytest.mark.parametrize('local', [{'ROS_LOCALHOST_ONLY': '1'},
                                  {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}])
def test_local_jazzy_driver_keeps_domain(local, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    env = dict(local, ROS_DISTRO='jazzy', ROS_DOMAIN_ID='19')
    assert configure_local_transport(env, RMW, PROFILE)
    assert 'ROS_LOCALHOST_ONLY' not in env
    assert env['ROS_DOMAIN_ID'] == '19'
    assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SYSTEM_DEFAULT'
    assert env['FASTRTPS_DEFAULT_PROFILES_FILE'] == str(PROFILE)


@pytest.mark.parametrize('change', [
    {'ROS_LOCALHOST_ONLY': '0'}, {'ROS_DISTRO': 'humble'},
    {'OPENVIO_LOCAL_TRANSPORT': '0'}, {'FASTDDS_BUILTIN_TRANSPORTS': 'SHM'},
    {'ROS_DISCOVERY_SERVER': 'custom'}, {'ROS_STATIC_PEERS': 'custom'},
    {'FASTRTPS_DEFAULT_PROFILES_FILE': 'custom.xml'}])
def test_leave_configured_nodes_alone(change):
    env = dict(ROS_DISTRO='jazzy', ROS_LOCALHOST_ONLY='1')
    env.update(change)
    original = env.copy()
    assert not configure_local_transport(env, RMW, PROFILE)
    assert env == original


def test_missing_xml_custom_default_and_other_rmw(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    env = dict(ROS_DISTRO='jazzy', ROS_LOCALHOST_ONLY='1')
    assert not configure_local_transport(env, RMW, tmp_path / 'absent')
    assert not configure_local_transport(env, 'rmw_cyclonedds_cpp', PROFILE)
    (tmp_path / 'DEFAULT_FASTRTPS_PROFILES.xml').touch()
    assert not configure_local_transport(env, RMW, PROFILE)


def test_camera_path_keeps_shared_memory():
    tree = ET.parse(PROFILE.with_name('vio_loopback.xml'))
    for element in tree.iter():
        element.tag = element.tag.split('}')[-1]
    transports = {d.findtext('type'): d for d in tree.findall('.//transport_descriptor')}
    assert set(transports) == {'SHM', 'UDPv4'}
    assert transports['SHM'].findtext('healthy_check_timeout_ms') == '90'
    assert tree.findtext('.//useBuiltinTransports') == 'false'
    assert [a.text for a in tree.findall('.//address')] == ['127.0.0.1'] * 3


def test_trace_splits_wait_from_dispatch():
    from tools.trace_sensor_gaps import summary
    stats = summary([(1, 1000001, 1, 1000001, 1000001, 1),
                     (10000001, 344000001, 343000001, 11000001, 343000001, 2)])
    assert stats['max_stamp_ms'] == 10.
    assert stats['max_receipt_ms'] == 343.
    assert stats['dds_max_ms'] == 332.
    assert stats['dispatch_max_ms'] == 1.
    assert stats['sequence_breaks'] == 0
