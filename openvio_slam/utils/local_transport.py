"""Keep local DDS settings scoped to individual OpenVIO executables."""
import os
from pathlib import Path


def configure_local_transport(env, rmw, profile):
    """Select loopback only for an otherwise unconfigured local Fast DDS node."""
    local = (env.get('ROS_LOCALHOST_ONLY') == '1' or
             env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST')
    if (env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'OFF'
            or not local or env.get('ROS_DISTRO') != 'jazzy' or rmw != 'rmw_fastrtps_cpp'
            or env.get('OPENVIO_LOCAL_TRANSPORT', '1') != '1'
            or any(env.get(key) for key in (
                'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                'FASTDDS_BUILTIN_TRANSPORTS', 'ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS',
                'SKIP_DEFAULT_XML', 'FASTDDS_ENVIRONMENT_FILE'))
            or Path('DEFAULT_FASTRTPS_PROFILES.xml').exists()
            or Path('DEFAULT_FASTDDS_PROFILES.xml').exists()
            or not profile.is_file()):
        return False
    # Jazzy LOCALHOST adds a shared-memory transport. The XML instead
    # restricts IP traffic to loopback and selects SHM per process.
    env.pop('ROS_LOCALHOST_ONLY', None)
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SYSTEM_DEFAULT'
    env['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(profile.resolve())
    return True


def prepare_local_transport(camera=False):
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    from rclpy.utilities import get_rmw_implementation_identifier

    try:
        root = Path(get_package_share_directory('openvio_slam'))
    except PackageNotFoundError:
        root = Path(__file__).resolve().parents[2]  # running from source
    profile = root / 'config' / ('vio_loopback.xml' if camera else 'imu_loopback.xml')
    return configure_local_transport(os.environ, get_rmw_implementation_identifier(), profile)
