"""Tests for the keyboard teleop key bindings."""

from bay_bot_autonomy.keys import ANGULAR_SPEED, key_to_command, LINEAR_SPEED


def test_forward_and_back():
    assert key_to_command('w') == (LINEAR_SPEED, 0.0)
    assert key_to_command('s') == (-LINEAR_SPEED, 0.0)


def test_turning_in_place():
    assert key_to_command('a') == (0.0, ANGULAR_SPEED)
    assert key_to_command('d') == (0.0, -ANGULAR_SPEED)


def test_forward_and_turn():
    assert key_to_command('q') == (LINEAR_SPEED, ANGULAR_SPEED)
    assert key_to_command('e') == (LINEAR_SPEED, -ANGULAR_SPEED)


def test_space_stops():
    assert key_to_command(' ') == (0.0, 0.0)


def test_unused_key_is_ignored():
    assert key_to_command('z') is None


def test_speeds_stay_below_controller_limits():
    assert LINEAR_SPEED <= 0.3
    assert ANGULAR_SPEED <= 1.0
