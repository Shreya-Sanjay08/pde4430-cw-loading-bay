"""Tests for finding coloured objects in an image."""

from bay_bot_autonomy.vision import find_blob
import numpy as np

BLUE = (26, 77, 230)      # large sphere, 0.1 0.3 0.9
RED = (230, 26, 26)       # small sphere
GREEN = (26, 179, 51)     # cylinder
PAD = (140, 179, 242)     # pale blue start pad
GREY = (178, 178, 178)    # walls and obstacles


def image_with(colour, left, right):
    image = np.full((240, 320, 3), 200, dtype=np.uint8)
    image[100:140, left:right] = colour
    return image


def test_finds_each_object_colour():
    assert find_blob(image_with(BLUE, 100, 140), 'blue') is not None
    assert find_blob(image_with(RED, 100, 140), 'red') is not None
    assert find_blob(image_with(GREEN, 100, 140), 'green') is not None


def test_blob_centre_and_width():
    centre, width, count = find_blob(image_with(BLUE, 100, 140), 'blue')
    assert abs(centre - 119.5) < 0.6
    assert width == 40
    assert count == 40 * 40


def test_does_not_confuse_colours():
    image = image_with(RED, 100, 140)
    assert find_blob(image, 'blue') is None
    assert find_blob(image, 'green') is None


def test_pale_blue_pad_and_grey_are_ignored():
    assert find_blob(image_with(PAD, 100, 200), 'blue') is None
    assert find_blob(image_with(GREY, 100, 200), 'blue') is None


def test_nothing_found_in_an_empty_image():
    assert find_blob(np.full((240, 320, 3), 200, dtype=np.uint8), 'red') is None
