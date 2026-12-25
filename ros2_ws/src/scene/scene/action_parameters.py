"""Action magnitudes exposed in the ROS parameter YAML files."""
import math

# Fallbacks for direct node startup; normal launch loads the YAML values.
ACTION_PARAMETERS = {
    'pick_retry_max_attempts': (2, 1, 20),
    'pick_retry_position_tolerance_m': (.020, 0., 1.),
    'pick_retry_orientation_tolerance_deg': (10., 0., 180.),
    'place_left_offset_x_m': (0., -1., 1.),
    'place_left_offset_y_m': (0., -1., 1.),
    'place_left_offset_z_m': (0., -1., 1.),
    'place_right_offset_x_m': (0., -1., 1.),
    'place_right_offset_y_m': (0., -1., 1.),
    'place_right_offset_z_m': (0., -1., 1.),

    'second_grasp_left_y_min_m': (-.05, -10., 0.),
    'second_grasp_right_y_max_m': (.05, 0., 10.),
    'central_grasp_tilt_threshold_deg': (15., 0., 90.),
    'central_grasp_y_min_m': (-.05, -10., 10.),
    'central_grasp_y_max_m': (.05, -10., 10.),
    'central_grasp_left_heading_min_deg': (0., 0., 360.),
    'central_grasp_left_heading_max_deg': (180., 0., 360.),
    'central_grasp_right_heading_min_deg': (180., 0., 360.),
    'central_grasp_right_heading_max_deg': (360., 0., 360.),
    'outside_a1_positive_y_heading_min_deg': (2., -180., 180.),
    'outside_a1_positive_y_heading_max_deg': (178., 0., 360.),
    'a1_grasp_opening_m': (.020, 0., .05),
    'a1_body_j4_clearance_rad': (.25, 0., math.pi),
    'body_x_max_forward_m': (.25, 0., 1.),
    'body_x_max_backward_m': (.15, 0., 1.),
    'body_y_distance_m': (.15, 0., 1.),
    'body_y_max_shift_m': (.10, 0., 1.),
    'body_x_distance_m': (.75, .001, 10.),
    'grasp_home_lift_m': (.10, 0., 1.),
    'a1_occluded_body_lift_m': (.06, 0., 1.),
    'a1_descent_max_retries': (4, 0, 24),
    'a2_hover_height_m': (.1, 0., 1.),
    'a2_lift_height_m': (.1, 0., 1.),
    'a2_forward_distance_m': (.04, 0., 1.),
    'a2_lower_distance_m': (.08, 0., 1.),
    'a2_return_distance_m': (.06, 0., 1.),
    'a2_exit_lift_m': (.1, 0., 1.),
    'a2_reset_opening_m': (0., 0., .05),
    'a2_back_large_circle_tilt_threshold_deg': (70., 0., 90.),
    'a2_back_diameter_m': (.080, .001, 1.),
    'a2_front_pick_hover_height_m': (.040, 0., 1.),
    'a2_front_pick_depth_m': (.010, 0., 1.),
    'a2_front_pick_opening_m': (.050, .001, .050),
    'a2_back_pick_opening_m': (.040, .001, .050),
    'a2_back_pick_hover_height_m': (.030, 0., 1.),
    'a2_back_pick_depth_m': (.005, 0., 1.),
    'a3_front_pick_hover_height_m': (.040, 0., 1.),
    'a3_front_pick_depth_m': (.010, 0., 1.),
    'a3_front_pick_opening_m': (.050, .001, .050),
    'a3_back_pick_opening_m': (.040, .001, .050),
    'a3_back_pick_hover_height_m': (.030, 0., 1.),
    'a3_back_pick_depth_m': (.005, 0., 1.),
    'a3_front_diameter_m': (.162, .001, 1.),
    'a3_body_j6_turn_rad': (.5, 0., math.pi),
    'a3_approach_height_m': (.03, 0., 1.),
    'a3_j7_target_rad': (0., -math.pi, math.pi),
    'a3_opening_m': (0., 0., .05),
    'a3_reset_opening_m': (0., 0., .05),
}


PICK_MOVE_PARAMETERS = {
    'lift_height_m': (0.05, 0.0, 1.0),
    'x_near_threshold_m': (0.5, -10.0, 10.0),
    'x_far_threshold_m': (0.8, -10.0, 10.0),
    'x_near_offset_m': (0.1, -1.0, 1.0),
    'x_far_offset_m': (-0.1, -1.0, 1.0),
    'y_center_min_m': (-0.05, -10.0, 10.0),
    'y_center_max_m': (0.05, -10.0, 10.0),
    'y_center_left_offset_m': (0.07, -1.0, 1.0),
    'y_center_right_offset_m': (-0.07, -1.0, 1.0),
    'y_left_outer_threshold_m': (0.15, -10.0, 10.0),
    'y_right_outer_threshold_m': (-0.15, -10.0, 10.0),
    'y_left_outer_offset_m': (-0.07, -1.0, 1.0),
    'y_right_outer_offset_m': (0.07, -1.0, 1.0),
}
for flow in ('a2', 'a3'):
    for suffix, bounds in PICK_MOVE_PARAMETERS.items():
        ACTION_PARAMETERS[f'{flow}_pick_move_{suffix}'] = bounds


def pick_move_offset(node, flow, position, side):
    def read(suffix):
        key = f'{flow.lower()}_pick_move_{suffix}'
        return getattr(node, key, ACTION_PARAMETERS[key][0])
    x, y = position[:2]
    dx = (read('x_near_offset_m') if x <= read('x_near_threshold_m') else
          read('x_far_offset_m') if x >= read('x_far_threshold_m') else 0.)
    dy = 0.
    if read('y_center_min_m') <= y <= read('y_center_max_m'):
        dy = read(f'y_center_{side}_offset_m')
    elif side == 'left' and y >= read('y_left_outer_threshold_m'):
        dy = read('y_left_outer_offset_m')
    elif side == 'right' and y <= read('y_right_outer_threshold_m'):
        dy = read('y_right_outer_offset_m')
    return dx, dy, read('lift_height_m')


def pick_settings(node, flow, back):
    prefix = flow.lower() + ('_back_pick_' if back else '_front_pick_')

    def read(suffix):
        key = prefix + suffix
        return getattr(node, key, ACTION_PARAMETERS[key][0])

    return read('hover_height_m'), read('depth_m'), read('opening_m')


def grasp_home_lift(node):
    return getattr(node, 'grasp_home_lift_m', ACTION_PARAMETERS['grasp_home_lift_m'][0])


def validate_action_parameter(name, value):
    default, low, high = ACTION_PARAMETERS[name]
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or not low <= value <= high
            or (isinstance(default, int) and not isinstance(value, int))):
        raise ValueError(f'{name} must be finite and within [{low}, {high}]'
                         + (' (integer)' if isinstance(default, int) else ''))
    return value


def declare_actions(node):
    for name, (default, _, _) in ACTION_PARAMETERS.items():
        node.declare_parameter(name, default)
        setattr(node, name, validate_action_parameter(name, node.get_parameter(name).value))

    for lower, upper in (('central_grasp_y_min_m', 'central_grasp_y_max_m'),
                         ('central_grasp_left_heading_min_deg', 'central_grasp_left_heading_max_deg'),
                         ('central_grasp_right_heading_min_deg', 'central_grasp_right_heading_max_deg')):
        if getattr(node, lower) >= getattr(node, upper):
            raise ValueError(f'{lower} must be less than {upper}')

    for flow in ('a2', 'a3'):
        def read(suffix):
            return getattr(node, f'{flow}_pick_move_{suffix}')
        if read('x_near_threshold_m') >= read('x_far_threshold_m'):
            raise ValueError(f'{flow} pick move requires near X threshold < far X threshold')
        if not (read('y_right_outer_threshold_m') < read('y_center_min_m') <=
                read('y_center_max_m') < read('y_left_outer_threshold_m')):
            raise ValueError(f'{flow} pick move Y thresholds must be ordered outside the central interval')

    heading_span = (node.outside_a1_positive_y_heading_max_deg
                    - node.outside_a1_positive_y_heading_min_deg)
    if not 0. < heading_span < 360.:
        raise ValueError('Positive-Y outside A1 heading span must be greater than 0 and less than 360 degrees')
