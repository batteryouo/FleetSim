"""Compile moving panels independently of the permanent, passable map."""
import math

HEIGHT = 2.1
THICKNESS = .04
DEFAULT_SECONDS = 1.0
DEFAULT_STATE = "closed"
MAX_JAMB_GAP = .05
MAX_FACE_OFFSET = .30
EPS = 1e-6
MAX_SWEEP_INTERVALS = 8192
COMPILE_CONTACT_TOLERANCE = .001
MAX_DRAFT_OVERLAP_LENGTH = .15
CLAMP_ANGLE_TOLERANCE = math.radians(.1)
MIN_OPEN_ANGLE = math.radians(75)
MAX_CLAMP_ANGLE = math.radians(20)
MAX_OPEN_INTRUSION = .10

def _line_interval(opening, polygon):
  x, y = opening["center"]
  axis = math.cos(opening["yaw"]), math.sin(opening["yaw"])
  lo, hi = -opening["width"]/2, opening["width"]/2
  for a, b in zip(polygon, polygon[1:]+polygon[:1]):
    nx, ny = b[1]-a[1], a[0]-b[0]
    distance = nx*(a[0]-x)+ny*(a[1]-y)
    slope = nx*axis[0]+ny*axis[1]
    if abs(slope) <= 1e-12*math.hypot(nx, ny):
      if distance < -EPS*math.hypot(nx, ny):
        return None
    elif slope > 0:
      hi = min(hi, distance/slope)
    else:
      lo = max(lo, distance/slope)
    if lo > hi:
      return None
  return lo, hi

def _open_clear_width(opening, leaves, walls):
  blocked = []
  for polygon in [*(rect for _, rect, _ in walls), *(_pose(leaf, 1) for leaf in leaves)]:
    interval = _line_interval(opening, polygon)
    if interval is not None:
      blocked.append(interval)
  cursor = -opening["width"]/2
  width = 0.0
  for lo, hi in sorted(blocked):
    width = max(width, lo-cursor)
    cursor = max(cursor, hi)
  return max(width, opening["width"]/2-cursor)

def _overlap(leaf, fraction, rect):
  panel = _pose(leaf, fraction)
  polygon = rect
  depth = math.inf
  for shape in (panel, rect):
    for a, b in zip(shape, shape[1:]+shape[:1]):
      nx, ny = b[1]-a[1], a[0]-b[0]
      length = math.hypot(nx, ny)
      if length <= EPS:
        continue
      nx, ny = nx/length, ny/length
      pa = [x*nx+y*ny for x, y in panel]
      pb = [x*nx+y*ny for x, y in rect]
      depth = min(depth, max(pa)-min(pb), max(pb)-min(pa))
  for a, b in zip(panel, panel[1:]+panel[:1]):
    axis = b[1]-a[1], a[0]-b[0]
    polygon = _clip(polygon, axis, axis[0]*a[0]+axis[1]*a[1])
  angle = leaf["closed_yaw"]+fraction*leaf["turn"]
  along = [x*math.cos(angle)+y*math.sin(angle) for x, y in polygon]
  return max(0.0, depth), max(along)-min(along) if along else 0.0

def _extent_bound(leaf, fraction, rect, movement):
  angle = leaf["closed_yaw"]+fraction*leaf["turn"]
  c, s = math.cos(angle), math.sin(angle)
  hx = leaf["hinge"][0]+fraction*leaf["slide_offset"][0]
  hy = leaf["hinge"][1]+fraction*leaf["slide_offset"][1]
  poly = [((x-hx)*c+(y-hy)*s, (y-hy)*c-(x-hx)*s) for x, y in rect]
  for axis, limit in [((1, 0), leaf["width"]+movement), ((-1, 0), movement),
                      ((0, 1), THICKNESS/2+movement), ((0, -1), THICKNESS/2+movement)]:
    poly = _clip(poly, axis, limit)
  return min(leaf["width"], max(x for x, y in poly)-min(x for x, y in poly)+2*movement) if poly else 0.0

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
  """Compile panels; diagnostics and rejections describe the most recent door."""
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
    margin = EPS+radius*(1-math.cos(angle/2))
    left, bottom, right, top = _bounds(first+last, margin)
    nearby = []
    for key, rect, bounds in candidates:
      a, b, c, d = bounds
      if a > right or c < left or b > top or d < bottom or _separated(first, last, rect, margin):
        continue
      mid = (lo+hi)/2
      measures = [(f, *_overlap(leaf, f, rect)) for f in (lo, mid, hi)]
      for f, depth, length in measures:
        if depth > COMPILE_CONTACT_TOLERANCE and (
            depth > THICKNESS+EPS or length > MAX_DRAFT_OVERLAP_LENGTH+EPS):
          self.rejections.append(dict(door=self.door_id, primitive=key, leaf=self.leaf_index,
                                     fraction=f, depth=depth, length=length))
          raise ValueError(f"leaf sweep intersects {key} at {f:.9g}: depth={depth:.9g} length={length:.9g}")
      # A bound on projection changes for both panel and obstacle axes.
      hx = leaf["hinge"][0]+mid*leaf["slide_offset"][0]
      hy = leaf["hinge"][1]+mid*leaf["slide_offset"][1]
      reach = max(math.hypot(x-hx, y-hy) for x, y in rect)+radius
      bound = (abs(leaf["turn"])*reach+math.hypot(*leaf["slide_offset"]))*(hi-lo)
      movement = (radius*abs(leaf["turn"])+math.hypot(*leaf["slide_offset"]))*(hi-lo)/2
      extent = _extent_bound(leaf, mid, rect, movement)
      _, depth, length = measures[1]
      if depth+bound <= COMPILE_CONTACT_TOLERANCE or (
          depth+bound <= THICKNESS+EPS and extent <= MAX_DRAFT_OVERLAP_LENGTH+EPS):
        if not _separated(first, last, rect, EPS):
          reason = "contact" if depth+bound <= COMPILE_CONTACT_TOLERANCE else "drafting"
          if key.startswith(self.door_id+"_jambs_segment"):
            reason = "own_jamb"
          sample, sample_depth, sample_length = max(measures, key=lambda row: (row[1], row[2]))
          self.diagnostics.append(dict(door=self.door_id, primitive=key, leaf=self.leaf_index,
            fraction=sample, interval=[lo, hi], depth=sample_depth, length=sample_length,
            depth_bound=depth+bound, length_bound=extent, reason=reason))
        continue
      if radius*angle <= EPS and hi-lo < EPS:
        raise ValueError(f"ambiguous sweep clearance near {key}")
      nearby.append((key, rect, bounds))
    if nearby:
      mid = (lo+hi)/2
      middle = _pose(leaf, mid)
      self._check_sweep(leaf, lo, mid, first, middle, nearby)
      self._check_sweep(leaf, mid, hi, middle, last, nearby)
  def compile(self, opening, source):
    """Return a motion annotation or raise ValueError naming the opening."""
    self.door_id = opening["id"]
    self.diagnostics = []
    self.rejections = []
    try:
      return self._compile(opening, source)
    except (KeyError, ValueError, OverflowError) as error:
      raise ValueError(f"Door {opening['id']}: {error}") from error
  def _trial(self, panel, turn):
    candidate = dict(panel, turn=turn)
    diagnostics = len(self.diagnostics)
    rejections = len(self.rejections)
    self.intervals = 0
    self._trial_rejections = []
    try:
      self._check_sweep(candidate, 0, 1, _pose(candidate, 0), _pose(candidate, 1), self.walls)
      return True
    except ValueError:
      self._trial_rejections = list(self.rejections[rejections:])
      return False
    finally:
      del self.diagnostics[diagnostics:]
      del self.rejections[rejections:]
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
    clamps = []
    clamp_errors = []
    failure = None
    original_rejections = []
    for index, panel in enumerate(result["leaves"]):
      self.leaf_index = index
      self.intervals = 0
      start = len(self.diagnostics)
      rejection_start = len(self.rejections)
      try:
        self._check_sweep(panel, 0, 1, _pose(panel, 0), _pose(panel, 1), self.walls)
        continue
      except ValueError as error:
        original_error = error
      del self.diagnostics[start:]
      rejected = self.rejections[rejection_start:]
      del self.rejections[rejection_start:]
      if kind == "sliding":
        self.rejections.extend(rejected)
        raise original_error
      turn = panel["turn"]
      clamp_errors.append((original_error, rejected))
      lo, hi = 0.0, 1.0
      if self._trial(panel, 0):
        while abs(turn)*(hi-lo) > CLAMP_ANGLE_TOLERANCE:
          mid = (lo+hi)/2
          if self._trial(panel, mid*turn):
            lo = mid
          else:
            hi = mid
      clamped = lo*turn
      accepted = abs(clamped) >= MIN_OPEN_ANGLE and abs(turn-clamped) <= MAX_CLAMP_ANGLE
      self._trial(panel, hi*turn)
      blocker = self._trial_rejections or rejected
      clamps.append(dict(reason="clamped", door=self.door_id, leaf=index,
        primitive=blocker[0]["primitive"] if blocker else str(original_error),
        original_turn_deg=math.degrees(turn), clamped_turn_deg=math.degrees(clamped),
        fraction_bracket=[lo, hi], angle_limits_ok=accepted, accepted=accepted))
      panel["turn"] = clamped
      panel["open_yaw"] = panel["closed_yaw"]+clamped
      if not accepted:
        if failure is None:
          failure = original_error
          original_rejections = rejected
      else:
        self.intervals = 0
        self._check_sweep(panel, 0, 1, _pose(panel, 0), _pose(panel, 1), self.walls)
    if clamps:
      clear_width = _open_clear_width(opening, result["leaves"], self.walls)
      intrusion_ok = clear_width+EPS >= opening["width"]-MAX_OPEN_INTRUSION
      for record in clamps:
        record["open_clear_width"] = clear_width
        record["required_clear_width"] = opening["width"]-MAX_OPEN_INTRUSION
        record["intrusion_ok"] = intrusion_ok
        record["accepted"] = record["accepted"] and intrusion_ok and failure is None
      self.diagnostics.extend(clamps)
      if failure is not None:
        self.rejections.extend(original_rejections)
        raise failure
      if not intrusion_ok:
        original_error, rejected = clamp_errors[0]
        self.rejections.extend(rejected)
        raise original_error
    return result
