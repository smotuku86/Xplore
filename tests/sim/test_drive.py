"""Tests for the keyboard handling in scripts/drive.py."""

import pytest

from scripts.drive import Keyboard, command_from_keys
from xplore.drone import Command, DroneConfig

CONFIG = DroneConfig(max_speed=2.0)
TURN = CONFIG.max_turn_rate_rad


@pytest.mark.parametrize("keys, expected", [
    ("", Command()),
    ("w", Command(velocity_x=2)), ("s", Command(velocity_x=-2)),
    ("a", Command(velocity_y=2)), ("d", Command(velocity_y=-2)),
    ("j", Command(angular_z=TURN)), ("l", Command(angular_z=-TURN)),
    ("wsl", Command(angular_z=-TURN)),
    ("waj", Command(2, 2, TURN)),
    ("f", Command()), ("wajf", Command()),
])
def test_keys_to_command(keys, expected):
    assert command_from_keys(set(keys), CONFIG) == expected


def test_key_repeat_is_not_a_release():
    keyboard = Keyboard()
    keyboard.press("w")
    keyboard.release("w", now=1.00)
    assert keyboard.held(1.01) == {"w"}
    keyboard.press("w")
    assert keyboard.held(5.0) == {"w"}
    keyboard.release("w", now=5.0)
    assert keyboard.held(5.2) == set()


def test_full_stop_lasts_until_a_new_press():
    keyboard = Keyboard()
    keyboard.press("w")
    keyboard.press("f")
    keyboard.release("f", now=1.0)
    assert keyboard.held(2.0) == set()  # W is still down, but was forgotten
    keyboard.press("w")
    assert keyboard.held(3.0) == {"w"}
