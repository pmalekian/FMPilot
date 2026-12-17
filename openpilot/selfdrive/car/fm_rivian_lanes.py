"""Rivian 0x2a3 near-lane geometry for the overlay and log-only comparisons.

The original low fields remain in the DBC for existing consumers. Join their unsigned bit patterns to the
additional high bits from the same CRC-checked message. No second parser or independently timed samples.
"""


def fill_geometry(out, near: dict, prefix: str) -> None:
  out.offset = (int(near[prefix + 'OffsetHigh']) << 10) | (round(near[prefix + 'Offset'] / 0.01) & 0x3ff)
  out.heading = (int(near[prefix + 'HeadingHigh']) << 7) | (round(near[prefix + 'Heading'] / 0.001) & 0x7f)
  out.quadratic = (int(near[prefix + 'CurvatureHigh']) << 15) | (round(near[prefix + 'Curvature'] / 2.2e-6) & 0x7fff)
  out.cubic = int(near[prefix + 'CubicRaw'])


def trial_curvature(line) -> float:
  # Second derivative of the fitted y(x) at x=0. Experimental, not calibrated physical units.
  return (line.quadratic - 32753) * 2.24e-6


def display_coefficients(line) -> tuple[float, float, float, float]:
  """Empirical fit to comma model coordinates, positive right. Camera offset is applied by the renderer."""
  return ((line.offset - 997) * 0.0089, (line.heading - 365) * 0.001, trial_curvature(line) / 2,
          (line.cubic - 32708) * 3.7e-9)


class ShadowLanes:
  """Private inputs for the two comparisons. Only construct for a fresh, full-width sample."""

  def __init__(self, fm):
    left, right = fm.rivianLeftGeometry, fm.rivianRightGeometry
    self.rivianLanesFresh = fm.rivianLanesFresh and fm.rivianGeometryValid
    self.rivianLeftDetected, self.rivianRightDetected = fm.rivianLeftDetected, fm.rivianRightDetected
    self.rivianLeftSeen, self.rivianRightSeen = fm.rivianLeftSeen, fm.rivianRightSeen
    self.rivianLeftRange, self.rivianRightRange = fm.rivianLeftRange, fm.rivianRightRange
    # Borrow learns scale and shared-stripe offsets itself. Keep its native 1 cm units without the UI fit.
    self.rivianLeftOffset = (left.offset - 1024) * 0.01
    self.rivianRightOffset = (right.offset - 1024) * 0.01
    # The sole heading input to Borrow is right minus left. Express both relative to the left stripe
    # so the comparison at exactly 10 counts never subtracts two rounded Float32 angles.
    self.heading_delta = right.heading - left.heading
    self.rivianLeftHeading = 0.0
    self.rivianRightHeading = self.heading_delta / 1000.
    self.rivianLeftCurvature = trial_curvature(left)
    self.rivianRightCurvature = trial_curvature(right)
