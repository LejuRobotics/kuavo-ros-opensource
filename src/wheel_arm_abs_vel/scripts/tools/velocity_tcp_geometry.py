"""Explicit velocity-takeover source geometry; independent of position IK options."""
import math

def resolve_velocity_tcp_geometry(model_config, robot_version, explicit_length=None, geometry_id=''):
    if explicit_length is None:
        explicit_length = model_config.get('teleop_tcp_forearm_length')
        geometry_id = geometry_id or model_config.get('teleop_tcp_geometry_id', '')
    if explicit_length is None or not geometry_id:
        raise ValueError('Velocity takeover requires explicit forearm length AND geometry identity; legacy lower_arm_length is not a calibration')
    value = float(explicit_length)
    if not math.isfinite(value) or value <= 0:
        raise ValueError('Velocity TCP forearm length must be finite and positive')
    return {'forearm_retarget_length': value, 'geometry_id': str(geometry_id),
            'robot_version': str(robot_version), 'source_segment': 'ArmLower origin -> HandPalm origin',
            'tcp_position': 'mapped Palm + rotated source_to_tcp translation',
            'calibration_status': 'EXPLICIT_CONFIGURATION_NOT_HARDWARE_CALIBRATION'}


def resolve_legacy_mapping_shoulder_width(explicit_width=None):
    """Resolve optional virtual half-shoulder width (m) for LEGACY_PALM_6D.

    Returns a positive finite float when active, or None when unset or <= 0
    (which keeps the physical URDF /quest3/shoulder_width unchanged).
    """
    if explicit_width is None or explicit_width == "":
        return None
    value = float(explicit_width)
    if not math.isfinite(value):
        raise ValueError("Velocity TCP mapping shoulder width must be finite")
    if value <= 0.0:
        return None
    return value
