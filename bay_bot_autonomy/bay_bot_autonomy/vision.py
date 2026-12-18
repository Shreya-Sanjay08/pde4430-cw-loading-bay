"""Find the coloured objects in the camera image. Uses numpy only, no OpenCV."""

import numpy as np

# Centre hue and allowed spread (both in degrees) and minimum saturation of each colour.
# The start pad is pale blue (low saturation) so it is not mistaken for the blue sphere.
COLOURS = {
    'blue': (225.0, 25.0, 0.6),
    'red': (0.0, 15.0, 0.6),
    'green': (125.0, 25.0, 0.5),
}
MIN_BRIGHTNESS = 0.2


def hue_saturation_value(rgb):
    """Return hue (degrees, 0 to 360), saturation and value of each pixel."""
    pixels = rgb.astype(np.float32) / 255.0
    r, g, b = pixels[..., 0], pixels[..., 1], pixels[..., 2]
    top = pixels.max(axis=-1)
    spread = top - pixels.min(axis=-1)
    safe = np.where(spread == 0, 1.0, spread)
    hue = np.where(top == r, ((g - b) / safe) % 6.0,
                   np.where(top == g, (b - r) / safe + 2.0, (r - g) / safe + 4.0)) * 60.0
    hue = np.where(spread == 0, 0.0, hue)
    saturation = np.where(top == 0, 0.0, spread / np.where(top == 0, 1.0, top))
    return hue, saturation, top


def colour_mask(rgb, colour):
    """Boolean image that is true where the pixel has the given colour."""
    centre, spread, min_saturation = COLOURS[colour]
    hue, saturation, value = hue_saturation_value(rgb)
    away = np.abs((hue - centre + 180.0) % 360.0 - 180.0)   # distance round the colour wheel
    return (away <= spread) & (saturation >= min_saturation) & (value >= MIN_BRIGHTNESS)


def find_blob(rgb, colour, min_pixels=12):
    """Return (centre column, width in pixels, pixel count) of the colour, or None."""
    mask = colour_mask(rgb, colour)
    count = int(mask.sum())
    if count < min_pixels:
        return None
    per_column = mask.sum(axis=0)
    columns = np.nonzero(per_column >= 2)[0]   # ignore single stray pixels
    if columns.size == 0:
        return None
    centre = float((per_column * np.arange(per_column.size)).sum() / per_column.sum())
    return centre, float(columns.max() - columns.min() + 1), count


def image_to_rgb(msg):
    """Convert a sensor_msgs/Image (rgb8 or bgr8) to a height x width x 3 uint8 array."""
    data = np.frombuffer(msg.data, dtype=np.uint8)
    rows = data.reshape(msg.height, msg.step)[:, :msg.width * 3]
    rgb = rows.reshape(msg.height, msg.width, 3)
    return rgb[..., ::-1] if msg.encoding == 'bgr8' else rgb
