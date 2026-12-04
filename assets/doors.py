"""Map plausible source leaves to deterministic World motion."""
import math

HEIGHT = 2.1
THICKNESS = .04
DEFAULT_SECONDS = 1.0
DEFAULT_STATE = "closed"

def _number(value, name):
  if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
    raise ValueError(f"{name} must be finite")
  return float(value)
def _point(value, name):
  if not isinstance(value, (list, tuple)) or len(value) != 2:
    raise ValueError(f"{name} must have two coordinates")
  return [_number(v, name) for v in value]

class DoorCompiler:
  """Compile well-formed leaf data without checking placement against walls."""
  def compile(self, opening, source):
    """Return plausible v2 motion, or raise ValueError with the door ID."""
    identifier = opening.get("id", "<unknown>")
    try:
      return self._compile(opening, source)
    except (KeyError, TypeError, ValueError, IndexError, OverflowError) as error:
      raise ValueError(f"Door {identifier}: {error}") from error
  def _compile(self, opening, source):
    kind, leaves = source["kind"], source["leaves"]
    counts = {"single_swing": (1,), "double_swing": (2,), "unequal_double": (2,), "sliding": (1, 2)}
    if kind not in counts:
      raise ValueError("invalid kind")
    if not isinstance(leaves, (list, tuple)) or len(leaves) not in counts[kind]:
      raise ValueError("wrong leaf count")
    width_limit = _number(opening["width"], "opening width")
    if width_limit <= 0:
      raise ValueError("opening width must be positive")
    result = dict(kind=kind, height=HEIGHT, thickness=THICKNESS, leaves=[],
                  open_seconds=_number(source.get("open_seconds", DEFAULT_SECONDS), "open_seconds"),
                  close_seconds=_number(source.get("close_seconds", DEFAULT_SECONDS), "close_seconds"),
                  default_state=source.get("default_state", DEFAULT_STATE))
    if result["default_state"] not in ("open", "closed") or result["open_seconds"] <= 0 or result["close_seconds"] <= 0:
      raise ValueError("invalid timing or default state")
    for leaf in leaves:
      hinge = _point(leaf["hinge"], "hinge")
      width = _number(leaf["width"], "leaf width")
      angle = _number(leaf["closed_yaw"], "closed_yaw")
      if not 0 < width <= width_limit:
        raise ValueError("leaf width must be positive and at most opening width")
      panel = dict(hinge=hinge, width=width, closed_yaw=angle)
      if kind == "sliding":
        if "swing" in leaf:
          raise ValueError("swing is not allowed on sliding leaves")
        slide = _point(leaf["slide_offset"], "slide_offset")
        if not any(v != 0 for v in slide):
          raise ValueError("slide_offset must be nonzero")
        panel.update(turn=0.0, slide_offset=slide)
      else:
        if "slide_offset" in leaf:
          raise ValueError("slide_offset is not allowed on swing leaves")
        sign = _number(leaf["swing"], "swing")
        if sign not in (-1, 1):
          raise ValueError("swing must be -1 or +1")
        turn = sign*math.pi/2
        panel.update(swing=int(sign), turn=turn, open_yaw=angle+turn, slide_offset=[0, 0])
      result["leaves"].append(panel)
    if kind in ("double_swing", "unequal_double"):
      equal = abs(result["leaves"][0]["width"]-result["leaves"][1]["width"]) < .001
      if equal != (kind == "double_swing"):
        raise ValueError("leaf widths disagree with kind")
    return result
