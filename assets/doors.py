"""Compile moving panels independently of the permanent, passable map."""
import math

HEIGHT = 2.1
THICKNESS = .04
DEFAULT_SECONDS = 1.0
DEFAULT_STATE = "closed"
MAX_JAMB_GAP = .05
MAX_FACE_OFFSET = .30
EPS = 1e-6
HINGE_JAMB_RADIUS = .12
HINGE_JAMB_DISTANCE = THICKNESS
PARKED_CONTACT_DEPTH = THICKNESS
MAX_SWEEP_INTERVALS = 8192

def _clip(poly, axis, limit, inside=True):
  result = []
  for a, b in zip(poly, poly[1:]+poly[:1]):
    da = a[0]*axis[0]+a[1]*axis[1]-limit
    db = b[0]*axis[0]+b[1]*axis[1]-limit
    ia, ib = (da <= 0, db <= 0) if inside else (da >= 0, db >= 0)
    if ia:
      result.append(a)
    if ia != ib:
      t = da/(da-db)
      result.append((a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])))
  return result

def _outside(rect, pocket):
  remaining = rect
  result = []
  for a, b in zip(pocket, pocket[1:]+pocket[:1]):
    axis = (b[1]-a[1], a[0]-b[0])
    limit = axis[0]*a[0]+axis[1]*a[1]
    part = _clip(remaining, axis, limit, False)
    area = abs(sum(a[0]*b[1]-a[1]*b[0] for a, b in zip(part, part[1:]+part[:1])))/2
    if len(part) >= 3 and area > EPS*EPS:
      result.append(part)
    remaining = _clip(remaining, axis, limit)
    if not remaining:
      break
  return result

def _rectangle(x, y, angle, lo, hi, half):
  c, s = math.cos(angle), math.sin(angle)
  return [(x+a*c-b*s, y+a*s+b*c) for a, b in
          ((lo, -half), (hi, -half), (hi, half), (lo, half))]

def _pose(leaf, f):
  x, y = leaf["hinge"]
  dx, dy = leaf["slide_offset"]
  return _rectangle(x+f*dx, y+f*dy, leaf["closed_yaw"]+f*leaf["turn"], 0, leaf["width"], THICKNESS/2)

def _bounds(points, margin=0):
  x, y = zip(*points)
  return min(x)-margin, min(y)-margin, max(x)+margin, max(y)+margin

def _separated(first, last, obstacle, margin):
  # A separating projection certifies clearance for the entire corner hull.
  edges = [(a, b) for p in (first, last, obstacle) for a, b in zip(p, p[1:]+p[:1])]
  edges.extend(zip(first, last))
  for (x, y), (u, v) in edges:
    nx, ny = y-v, u-x
    pad = margin*math.hypot(nx, ny)
    a = [px*nx+py*ny for px, py in first+last]
    b = [px*nx+py*ny for px, py in obstacle]
    if max(a)+pad < min(b) or max(b)+pad < min(a):
      return True
  return False

class DoorCompiler:
  """Reuse permanent obstacle bounds when compiling moving panels."""
  def __init__(self, primitives):
    self.walls = []
    for p in primitives:
      if p["z_min"] <= HEIGHT and p["z_max"] >= 0:
        w, h = p["size"]
        rect = _rectangle(*p["center"], p["yaw"], -w/2, w/2, h/2)
        self.walls.append((p["id"], rect, _bounds(rect)))
  def _check_sweep(self, leaf, lo, hi, first, last, candidates):
    self.intervals += 1
    if self.intervals > MAX_SWEEP_INTERVALS:
      raise ValueError("ambiguous sweep clearance exceeds subdivision budget")
    # Every rotating corner lies within one sagitta of its chord.
    radius = math.hypot(leaf["width"], THICKNESS/2)
    angle = abs(leaf["turn"])*(hi-lo)
    margin = -EPS+radius*(1-math.cos(angle/2))
    left, bottom, right, top = _bounds(first+last, margin)
    nearby = []
    for key, rect, bounds in candidates:
      a, b, c, d = bounds
      if a > right or c < left or b > top or d < bottom or _separated(first, last, rect, margin):
        continue
      if (radius*angle <= EPS or not _separated(first, first, rect, -EPS)
          or not _separated(last, last, rect, -EPS)):
        raise ValueError(f"leaf sweep intersects {key}")
      nearby.append((key, rect, bounds))
    if nearby:
      mid = (lo+hi)/2
      middle = _pose(leaf, mid)
      self._check_sweep(leaf, lo, mid, first, middle, nearby)
      self._check_sweep(leaf, mid, hi, middle, last, nearby)
  def compile(self, opening, source):
    """Return a motion annotation or raise ValueError naming the opening."""
    try:
      return self._compile(opening, source)
    except (KeyError, ValueError, OverflowError) as error:
      raise ValueError(f"Door {opening['id']}: {error}") from error
  def _compile(self, opening, source):
    kind, leaves = source["kind"], source["leaves"]
    counts = {"single_swing": (1, ), "double_swing": (2, ), "unequal_double": (2, ), "sliding": (1, 2)}
    if len(leaves) not in counts[kind]:
      raise ValueError("wrong leaf count")
    if kind in ("double_swing", "unequal_double"):
      equal = abs(leaves[0]["width"]-leaves[1]["width"]) < .001
      if equal != (kind == "double_swing"):
        raise ValueError("leaf widths disagree with kind")
    result = dict(kind=kind, height=HEIGHT, thickness=THICKNESS, leaves=[],
                  open_seconds=source.get("open_seconds", DEFAULT_SECONDS),
                  close_seconds=source.get("close_seconds", DEFAULT_SECONDS),
                  default_state=source.get("default_state", DEFAULT_STATE))
    if result["default_state"] not in ("open", "closed") or not all(
        math.isfinite(result[k]) and result[k] > 0 for k in ("open_seconds", "close_seconds")):
      raise ValueError("invalid timing or default state")
    yaw, half = opening["yaw"], opening["width"]/2
    c, s = math.cos(yaw), math.sin(yaw)
    spans = []
    for leaf in leaves:
      width, angle = leaf["width"], leaf["closed_yaw"]
      x, y = (a-b for a, b in zip(leaf["hinge"], opening["center"]))
      start = x*c+y*s
      end = start+width*math.cos(angle-yaw)
      if not 0 < width <= 2*half+EPS or abs(math.sin(angle-yaw)) > .01 or abs(y*c-x*s) > MAX_FACE_OFFSET:
        raise ValueError("leaf does not fit opening plane")
      spans.append(sorted((start, end)))
      turn, slide = 0, [0, 0]
      if kind == "sliding":
        slide = leaf["slide_offset"]
        travel = slide[0]*c+slide[1]*s
        if ("swing" in leaf or "open_yaw" in leaf or abs(slide[1]*c-slide[0]*s) > EPS
            or abs(travel) < width-EPS or abs(travel) > 2*half+MAX_JAMB_GAP
            or (min(start, end)+travel < half-MAX_JAMB_GAP and max(start, end)+travel > -half+MAX_JAMB_GAP)):
          raise ValueError("invalid slide track")
      else:
        sign = leaf["swing"]
        turn = sign*((sign*(leaf["open_yaw"]-angle)) % math.tau)
        if sign not in (-1, 1) or "slide_offset" in leaf or not EPS < abs(turn) <= math.pi+EPS:
          raise ValueError("invalid swing")
        if abs(abs(start)-half) > MAX_JAMB_GAP:
          raise ValueError("hinge must be at a jamb")
      panel = dict(leaf, turn=turn, slide_offset=slide)
      result["leaves"].append(panel)
    cursor = -half
    for lo, hi in sorted(spans):
      if not -EPS <= lo-cursor <= MAX_JAMB_GAP or hi > half+EPS:
        raise ValueError("leaf overlap, overhang or gap")
      cursor = hi
    if half-cursor > MAX_JAMB_GAP:
      raise ValueError("leaves do not span opening")
    for panel in result["leaves"]:
      self.intervals = 0
      candidates = []
      hx, hy = panel["hinge"]
      pocket = _rectangle(hx, hy, 0, -HINGE_JAMB_RADIUS, HINGE_JAMB_RADIUS, HINGE_JAMB_RADIUS)
      point = [(hx, hy)]*4
      for key, rect, bounds in self.walls:
        parts = [rect]
        # Drafted hinges can be displaced from their jamb by one panel thickness.
        if kind != "sliding" and not _separated(point, point, rect, HINGE_JAMB_DISTANCE):
          parts = _outside(rect, pocket)
        if kind != "sliding":
          angle = panel["closed_yaw"]+panel["turn"]
          c, s = math.cos(angle), math.sin(angle)
          along = [(x-hx)*c+(y-hy)*s for x, y in rect]
          normal = [(y-hy)*c-(x-hx)*s for x, y in rect]
          parallel = any(abs((b[0]-a[0])*s-(b[1]-a[1])*c) < EPS
                         and math.dist(a, b) >= panel["width"] for a, b in zip(rect, rect[1:]+rect[:1]))
          depth = min(THICKNESS/2-min(normal), max(normal)+THICKNESS/2)
          if (parallel and -EPS <= depth <= PARKED_CONTACT_DEPTH
              and max(along) >= panel["width"] and min(along) <= 0):
            parked = _rectangle(hx, hy, angle, -THICKNESS/2-2*EPS, panel["width"]+THICKNESS/2+2*EPS, THICKNESS/2+2*EPS)
            parts = [piece for part in parts for piece in _outside(part, parked)]
        for part in parts:
          candidates.append((key, part, _bounds(part)))
      self._check_sweep(panel, 0, 1, _pose(panel, 0), _pose(panel, 1), candidates)
    return result
