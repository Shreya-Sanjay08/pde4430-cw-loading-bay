"""Key bindings for the keyboard teleop, kept apart so they can be tested without ROS."""

LINEAR_SPEED = 0.25    # m/s, below the controller limit of 0.3
ANGULAR_SPEED = 0.8    # rad/s, below the controller limit of 1.0

# key: (forward direction, turn direction). 1 is forward or left, -1 is back or right.
KEYS = {
    'w': (1, 0),
    's': (-1, 0),
    'a': (0, 1),
    'd': (0, -1),
    'q': (1, 1),
    'e': (1, -1),
    ' ': (0, 0),
}


def key_to_command(key):
    """Return (linear, angular) speeds for a key, or None if the key is not used."""
    if key not in KEYS:
        return None
    forward, turn = KEYS[key]
    return forward * LINEAR_SPEED, turn * ANGULAR_SPEED
