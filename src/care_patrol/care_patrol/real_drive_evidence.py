"""Read-only Roboteq diagnostic interpretation. Never authorizes movement."""
from math import isfinite


def parse_drive_status(level, pairs):
    # ROS Jazzy maps the scalar BYTE field to a one-byte bytes object.
    if isinstance(level, bytes) and len(level) == 1:
        level = level[0]
    if type(level) is not int or not 0 <= level <= 255:
        return {'valid': False, 'reason': 'invalid diagnostic level'}
    data = {}
    for key, value in pairs:
        if key in data:
            return {'valid': False, 'reason': 'duplicate diagnostic key'}
        data[key] = value
    numeric = ('encoder_age_sec', 'measured_right_rpm', 'measured_left_rpm',
               'command_linear_x_mps', 'command_angular_z_radps',
               'command_right_rpm', 'command_left_rpm')
    try:
        values = {name: float(data[name]) for name in numeric}
    except (KeyError, ValueError, TypeError, OverflowError):
        return {'valid': False, 'reason': 'missing or invalid diagnostic fields'}
    if not all(isfinite(v) for v in values.values()):
        return {'valid': False, 'reason': 'nonfinite diagnostic fields'}
    try:
        stop_age = float(data.get('stop_request_age_sec', 'nan'))
    except (ValueError, TypeError, OverflowError):
        stop_age = float('nan')
    valid = (level in (0, 1) and data.get('serial_open') == 'true'
             and data.get('encoder_initialized') == 'true'
             and data.get('measured_velocity_valid') == 'true'
             and 0 <= values['encoder_age_sec'] <= .3)
    return {'valid': valid, 'reason': '' if valid else 'encoder/serial evidence unavailable',
            **values, 'last_stop_request': data.get('last_stop_request', 'unknown'),
            'stop_request_age_sec': stop_age if isfinite(stop_age) and stop_age >= 0 else None,
            'diagnostic_level': level,
            # 0.5 RPM is a provisional observation threshold, not a safety limit.
            'near_zero_wheel_sample': valid and max(abs(values['measured_right_rpm']),
                                                    abs(values['measured_left_rpm'])) <= .5,
            'zero_driver_command_sample': all(values[key] == 0 for key in numeric[3:]),
            'stop_confirmed': False, 'motion_authorized': False}
