"""FM Pilot: pandad.py uses an external red panda (the Rivian dual-intercept harness), leaves alone a USB panda it can't
flash (a longitudinal kit's black panda), and never lets an external panda keep pandad from starting.
From FM Pilot / AdventurePilot b2dc62ddc and 7e2b7c9e0."""
import pytest

import openpilot.selfdrive.pandad.pandad as pandad
from panda import Panda

HW_TYPE_BLACK = b'\x03'
INTERNAL, RED, BLACK, BROKEN = "internal-spi", "red-usb", "black-usb", "broken-usb"
TYPES = {INTERNAL: Panda.HW_TYPE_CUATRO, RED: Panda.HW_TYPE_RED_PANDA, BLACK: HW_TYPE_BLACK}


class FakePanda:
  SUPPORTED_DEVICES = Panda.SUPPORTED_DEVICES
  INTERNAL_DEVICES = Panda.INTERNAL_DEVICES
  opened: list[tuple[str, bool]] = []

  def __init__(self, serial, disable_checks=True):
    if serial == BROKEN:
      raise RuntimeError("no answer")
    FakePanda.opened.append((serial, disable_checks))
    self.serial = serial

  @classmethod
  def usb_list(cls):
    return [RED, BLACK, BROKEN]

  def __enter__(self):
    return self

  def __exit__(self, *args):
    pass

  def get_type(self):
    return TYPES[self.serial]


@pytest.fixture
def fake(monkeypatch):
  FakePanda.opened = []
  monkeypatch.setattr(pandad, "Panda", FakePanda)
  monkeypatch.setattr(pandad.HARDWARE, "get_device_type", lambda: "mici")
  return FakePanda


def test_split(fake):
  internal, external, ignored = pandad.split_external_pandas([INTERNAL, RED, BLACK, BROKEN])
  assert internal == [INTERNAL]
  assert external == [RED]
  assert ignored == [BLACK, BROKEN]
  # probing reads only: no heartbeat-disable or power-save write, and the internal panda isn't opened here
  assert fake.opened == [(RED, False), (BLACK, False)]


def test_comma_3_unchanged(fake, monkeypatch):
  monkeypatch.setattr(pandad.HARDWARE, "get_device_type", lambda: "tici")
  assert pandad.split_external_pandas([INTERNAL, RED, BLACK]) == ([INTERNAL, RED, BLACK], [], [])
  assert fake.opened == []


def test_external_flash_failure_is_left_out(monkeypatch):
  flashed = []

  def flash(serial, choice, bootstub_repairs=None):
    flashed.append(serial)
    if serial == "bad":
      raise AssertionError("still in bootstub")
    return "panda_h7.bin.signed"

  monkeypatch.setattr(pandad, "flash_panda", flash)
  ignored = ["black"]
  selected = pandad.flash_external_pandas(["bad", "good"], ignored, pandad.DEFAULT_FIRMWARE_CHOICE, set())
  assert selected == {"good": "panda_h7.bin.signed"}
  assert ignored == ["black", "bad"]
  assert flashed == ["bad", "good"]
