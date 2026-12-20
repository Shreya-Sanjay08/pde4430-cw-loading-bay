"""Tests for the autonomy geometry."""

import math

from bay_bot_autonomy.locate import OBSTACLES
from bay_bot_autonomy.navigation import (
    plan_route, reached_end, segment_gap, soften_corners, stage_path, staging_is_clear,
    turn_between,
    advance, avoid_turn, blob_bearing, blob_range, carried_point, detour, drive_command,
    FOCAL_PX, object_position, path_is_clear, path_target, push_path, push_point, to_pad_frame,
    turn_command, wrap_angle)


def test_wrap_angle():
    assert abs(wrap_angle(3 * math.pi / 2) + math.pi / 2) < 1e-9


def test_pad_frame_of_the_first_pose_is_zero():
    origin = (2.0, 3.0, 1.0)
    x, y, yaw = to_pad_frame(origin, origin)
    assert abs(x) < 1e-9 and abs(y) < 1e-9 and abs(yaw) < 1e-9


def test_pad_frame_forward_is_x():
    origin = (0.0, 0.0, math.pi / 2)      # facing +y in odom
    x, y, _ = to_pad_frame(origin, (0.0, 2.0, math.pi / 2))
    assert abs(x - 2.0) < 1e-9 and abs(y) < 1e-9


def test_blob_in_the_image_centre_is_straight_ahead():
    assert abs(blob_bearing(160)) < 1e-9
    assert blob_bearing(0) > 0 > blob_bearing(320)     # left of centre is positive


def test_blob_range_shrinks_as_the_blob_grows():
    assert blob_range(40, 0.2) > blob_range(80, 0.2)
    assert abs(blob_range(FOCAL_PX * 0.2 / 2.0, 0.2) - 2.0) < 1e-6


def test_off_centre_range_is_longer_than_the_depth():
    assert blob_range(40, 0.2, 0.5) > blob_range(40, 0.2, 0.0)


def test_object_straight_ahead():
    x, y = object_position((1.0, 0.0, 0.0), 0.0, 2.0)
    assert abs(x - 3.13) < 1e-9 and abs(y) < 1e-9


def test_push_point_is_behind_the_object():
    point, heading = push_point((2.0, 0.0), (4.0, 0.0), 0.3, 0.5)
    assert abs(point[0] - 1.2) < 1e-9 and abs(point[1]) < 1e-9
    assert heading == 0.0


def test_detour_goes_round_an_obstacle_on_the_path():
    points = detour((0.0, 0.0), (4.0, 0.0), (2.0, 0.1), 0.6)
    assert len(points) == 2 and points[-1] == (4.0, 0.0)
    assert math.hypot(points[0][0] - 2.0, points[0][1] - 0.1) >= 0.6


def test_detour_is_not_needed_when_the_path_is_clear():
    assert detour((0.0, 0.0), (4.0, 0.0), (2.0, 2.0), 0.6) == [(4.0, 0.0)]


def test_drive_turns_first_when_the_target_is_behind():
    linear, angular, _ = drive_command((0.0, 0.0, 0.0), (-1.0, 0.5), 0.2)
    assert linear == 0.0 and angular != 0.0


def test_drive_forward_when_aligned():
    linear, angular, distance = drive_command((0.0, 0.0, 0.0), (2.0, 0.0), 0.2)
    assert linear == 0.2 and angular == 0.0 and distance == 2.0


def test_turn_command_turns_toward_the_heading():
    angular, error = turn_command((0.0, 0.0, 0.0), 1.0)
    assert angular > 0 and error > 0


def make_scan(front, left, right):
    """Scan of 5 beams at -1.0, -0.5, 0.0, 0.5, 1.0 rad."""
    return [right, right, front, left, left]


def test_avoid_is_none_when_clear():
    ranges = make_scan(3.0, 3.0, 3.0)
    assert avoid_turn(ranges, -1.0, 0.5, 8.0, 0.8) is None


def test_avoid_turns_toward_the_freer_side():
    ranges = make_scan(0.5, 4.0, 1.0)
    assert avoid_turn(ranges, -1.0, 0.5, 8.0, 0.8) > 0
    ranges = make_scan(0.5, 1.0, 4.0)
    assert avoid_turn(ranges, -1.0, 0.5, 8.0, 0.8) < 0


def test_advance_moves_along_the_heading():
    x, y, heading = advance((1.0, 2.0, 0.0), 0.5, math.pi / 2)
    assert abs(x - 1.0) < 1e-9
    assert abs(y - 2.5) < 1e-9
    assert abs(heading - math.pi / 2) < 1e-9


def test_advance_backwards_when_the_distance_is_negative():
    x, y, _ = advance((0.0, 0.0, 0.0), -0.2, 0.0)
    assert abs(x + 0.2) < 1e-9


def test_carried_point_is_ahead_of_the_chassis():
    x, y = carried_point((1.0, 2.0, math.pi / 2), 0.3)
    assert abs(x - 1.0) < 1e-9
    assert 2.0 + 0.15 < y < 2.0 + 0.8


def test_small_object_sits_against_the_chassis_front():
    x, _ = carried_point((0.0, 0.0, 0.0), 0.1)
    assert abs(x - 0.25) < 1e-9


def test_path_target_looks_ahead_on_a_straight_path():
    target = path_target([(0.0, 0.0), (4.0, 0.0)], (1.0, 0.3), 0.7)
    assert abs(target[0] - 1.7) < 1e-9 and abs(target[1]) < 1e-9


def test_path_target_follows_the_corner():
    path = [(0.0, 0.0), (0.0, 2.0), (2.0, 2.0)]
    target = path_target(path, (0.0, 1.8), 0.7)
    assert abs(target[0] - 0.5) < 1e-9 and abs(target[1] - 2.0) < 1e-9


def test_path_target_stops_at_the_end():
    target = path_target([(0.0, 0.0), (1.0, 0.0)], (0.9, 0.0), 5.0)
    assert target == (1.0, 0.0)


def test_push_path_goes_round_an_obstacle_in_the_way():
    obstacles = [(1.8, 1.2, 0.175)]
    path = push_path((1.1, 2.2), (3.3, -0.2), (4.5, -0.2), 0.1, obstacles)
    assert len(path) == 4
    assert path_is_clear(path, obstacles, 0.1, 0.2)


def test_push_path_is_the_direct_one_when_nothing_is_in_the_way():
    path = push_path((2.6, -2.2), (3.3, 0.0), (5.0, 0.0), 0.3, [(1.1, -1.0, 0.25)])
    assert path == [(2.6, -2.2), (3.3, 0.0), (5.0, 0.0)]


def test_staging_spot_next_to_an_obstacle_is_not_clear():
    obstacles = [(0.1, 2.8, 0.125)]
    assert not staging_is_clear((0.5, 2.5), obstacles)
    assert staging_is_clear((0.5, 1.5), obstacles)


def test_stage_path_leaves_room_to_line_up_behind_the_object():
    obstacles = [(0.1, 2.8, 0.125)]
    path = stage_path((1.1, 2.2), (3.3, -0.2), (4.5, -0.2), 0.1, obstacles, 0.65)
    behind, _ = push_point((1.1, 2.2), path[1], 0.1, 0.65)
    assert staging_is_clear(behind, obstacles)
    assert path[-1] == (4.5, -0.2)


def test_route_goes_round_the_obstacles_to_the_staging_point():
    obstacles = [(1.1, -1.0, 0.25), (1.8, 1.2, 0.175), (3.2, 2.6, 0.2)]
    route = plan_route((0.0, 0.0), (5.5, 3.0), obstacles, [(5.1, 2.5, 0.2)])
    assert route is not None
    assert route[-1] == (5.5, 3.0)
    points = [(0.0, 0.0)] + route
    for ox, oy, size in obstacles:
        for a, b in zip(points, points[1:]):
            assert segment_gap((ox, oy), a, b) > size + 0.35


def test_route_is_none_when_the_goal_is_inside_an_obstacle():
    assert plan_route((0.0, 0.0), (1.1, -1.0), [(1.1, -1.0, 0.25)]) is None


def test_push_path_for_an_object_beside_the_bay_has_no_sharp_turn():
    obstacles = OBSTACLES
    path = push_path((5.1, 2.5), (3.3, 0.2), (4.5, 0.2), 0.1, obstacles)
    assert path[0] == (5.1, 2.5) and path[-1] == (4.5, 0.2)
    for a, b, c in zip(path, path[1:], path[2:]):
        assert turn_between(a, b, c) <= math.radians(81)
    assert path_is_clear(path, obstacles, 0.1, 0.3)


def test_reached_end_when_the_object_has_gone_past_the_goal_beside_the_line():
    path = [(5.1, 2.5), (3.3, 0.2), (4.5, 0.2)]
    assert not reached_end(path, (5.1, 2.5), 0.15)
    assert not reached_end(path, (3.0, 0.9), 0.15)
    assert reached_end(path, (4.46, 0.2), 0.15)
    assert reached_end(path, (4.6, 0.43), 0.15)
    assert reached_end(path, (5.3, 0.3), 0.15)


def test_sharp_bends_are_cut_into_gentler_ones():
    path = [(1.1, 2.2), (1.78, 2.41), (3.3, -0.2), (4.5, -0.2)]
    softer = soften_corners(path, [], 0.1)
    turns = [turn_between(a, b, c) for a, b, c in zip(softer, softer[1:], softer[2:])]
    assert max(turns) < math.radians(50)
    assert softer[0] == path[0] and softer[-1] == path[-1]


def test_a_cut_corner_that_hits_an_obstacle_is_left_alone():
    path = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
    assert soften_corners(path, [(0.9, 0.1, 0.1)], 0.1) == path


def test_a_route_to_a_point_in_the_same_grid_cell_is_just_that_point():
    assert plan_route((1.0, 1.0), (1.02, 1.01), OBSTACLES) == [(1.02, 1.01)]


def test_an_object_near_the_start_pad_is_pushed_without_a_sharp_bend():
    path = stage_path((-0.15, 1.34), (3.3, 0.0), (5.0, 0.0), 0.3, OBSTACLES, 0.65)
    assert max(turn_between(a, b, c) for a, b, c in zip(path, path[1:], path[2:])) < 0.6
