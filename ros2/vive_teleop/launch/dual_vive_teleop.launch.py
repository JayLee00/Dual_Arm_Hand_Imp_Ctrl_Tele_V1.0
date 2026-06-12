"""
dual_vive_teleop.launch.py
──────────────────────────────────────────────────────────────────────────────
Vive Tracker delta → SHM Arm_q_tar for R/L arms.

튜닝: ../teleop_settings.py 만 수정 (C++ 재빌드 불필요)

Prerequisites:
  1) sudo ./build/test/Dual_Arm_Hand_Imp_Ctrl_V1_0   (C++ main, SHM owner)
  2) vive_teleop_delta publishing /teleop/delta/right and /teleop/delta/left

Do NOT run trajectory_receiver at the same time (both write Arm_q_tar).
"""

import importlib.util
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _settings_path() -> Path:
    """소스 트리 teleop_settings.py 우선 (수정 즉시 반영)."""
    try:
        from ament_index_python.packages import get_package_share_directory

        install_share = Path(get_package_share_directory('vive_teleop'))
        source_settings = (
            install_share.parent.parent.parent.parent / 'vive_teleop' / 'teleop_settings.py'
        )
        if source_settings.is_file():
            return source_settings
        installed = install_share / 'teleop_settings.py'
        if installed.is_file():
            return installed
    except Exception:
        pass
    return Path(__file__).resolve().parent.parent / 'teleop_settings.py'


def _load_settings():
    path = _settings_path()
    spec = importlib.util.spec_from_file_location('teleop_settings', path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Cannot load teleop settings: {path}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module, path


def _launch_setup(context, *args, **kwargs):
    settings, settings_path = _load_settings()
    print(f'[vive_teleop] teleop_settings: {settings_path}')
    print(
        f'[vive_teleop] teleop_scale={settings.TELEOP_SCALE} '
        f'delta_mode={settings.DELTA_MODE} control_hz={settings.CONTROL_HZ}'
    )

    teleop_scale = LaunchConfiguration('teleop_scale').perform(context)
    if teleop_scale == '__from_settings__':
        teleop_scale = str(settings.TELEOP_SCALE)

    control_hz = LaunchConfiguration('control_hz').perform(context)
    if control_hz == '__from_settings__':
        control_hz = str(settings.CONTROL_HZ)

    pos_scale = LaunchConfiguration('pos_scale').perform(context)
    if pos_scale == '__from_settings__':
        pos_scale = str(settings.POS_SCALE)

    rot_scale = LaunchConfiguration('rot_scale').perform(context)
    if rot_scale == '__from_settings__':
        rot_scale = str(settings.ROT_SCALE)

    r_delta_topic = LaunchConfiguration('r_delta_topic').perform(context)
    if r_delta_topic == '__from_settings__':
        r_delta_topic = settings.R_DELTA_TOPIC

    l_delta_topic = LaunchConfiguration('l_delta_topic').perform(context)
    if l_delta_topic == '__from_settings__':
        l_delta_topic = settings.L_DELTA_TOPIC

    delta_mode = LaunchConfiguration('delta_mode').perform(context)
    if delta_mode == '__from_settings__':
        delta_mode = settings.DELTA_MODE

    delta_deadband = LaunchConfiguration('delta_deadband').perform(context)
    if delta_deadband == '__from_settings__':
        delta_deadband = str(settings.DELTA_DEADBAND)

    ik_solve_iters = LaunchConfiguration('ik_solve_iters').perform(context)
    if ik_solve_iters == '__from_settings__':
        ik_solve_iters = str(settings.IK_SOLVE_ITERS)

    common = {
        'delta_input_type': 'json',
        'delta_mode': delta_mode,
        'control_hz': float(control_hz),
        'teleop_scale': float(teleop_scale),
        'pos_scale': float(pos_scale),
        'rot_scale': float(rot_scale),
        'delta_deadband': float(delta_deadband),
        'ik_solve_iters': int(ik_solve_iters),
        'hold_when_disengaged': True,
    }

    return [
        Node(
            package='vive_teleop',
            executable='vive_teleop_node',
            name='vive_teleop_node_r',
            output='screen',
            emulate_tty=True,
            parameters=[{
                **common,
                'arm_index': 0,
                'delta_topic': r_delta_topic,
            }],
        ),
        Node(
            package='vive_teleop',
            executable='vive_teleop_node',
            name='vive_teleop_node_l',
            output='screen',
            emulate_tty=True,
            parameters=[{
                **common,
                'arm_index': 1,
                'delta_topic': l_delta_topic,
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'teleop_scale', default_value='__from_settings__',
            description='Override teleop_settings.TELEOP_SCALE (default: from teleop_settings.py)'),
        DeclareLaunchArgument(
            'control_hz', default_value='__from_settings__',
            description='Override teleop_settings.CONTROL_HZ'),
        DeclareLaunchArgument(
            'pos_scale', default_value='__from_settings__',
            description='Override teleop_settings.POS_SCALE'),
        DeclareLaunchArgument(
            'rot_scale', default_value='__from_settings__',
            description='Override teleop_settings.ROT_SCALE'),
        DeclareLaunchArgument(
            'r_delta_topic', default_value='__from_settings__',
            description='Override teleop_settings.R_DELTA_TOPIC'),
        DeclareLaunchArgument(
            'l_delta_topic', default_value='__from_settings__',
            description='Override teleop_settings.L_DELTA_TOPIC'),
        DeclareLaunchArgument(
            'delta_mode', default_value='__from_settings__',
            description='cumulative (vive_teleop_delta) or incremental'),
        DeclareLaunchArgument(
            'delta_deadband', default_value='__from_settings__',
            description='Override teleop_settings.DELTA_DEADBAND'),
        DeclareLaunchArgument(
            'ik_solve_iters', default_value='__from_settings__',
            description='Override teleop_settings.IK_SOLVE_ITERS'),
        OpaqueFunction(function=_launch_setup),
    ])
