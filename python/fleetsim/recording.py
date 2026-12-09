"""Episode recording through the library."""
import ctypes as C
import json
import os
import weakref

from fleetsim._library import (KEEP_ALL, KEEP_INCIDENTS, Error, RecorderOptions, add_note, check, lib, status_name,
                               text)

class Recorder:
  """Writes episodes in the format of docs/recording.md; attach it to a World before configure.

  An attached World holds its own reference, so recording goes on after this object is collected. Collection
  frees the handle only; `close()` ends the current episode.
  """
  def __init__(self, directory: str | os.PathLike, keep: str = "all", include_scans: bool = False):
    if keep not in ("all", "incidents"):
      raise ValueError("keep must be 'all' or 'incidents'")
    options = RecorderOptions(C.sizeof(RecorderOptions), KEEP_ALL if keep == "all" else KEEP_INCIDENTS,
                              int(bool(include_scans)))
    handle = C.c_void_p()
    check(lib.fsim_recorder_open(text(directory), C.byref(options), C.byref(handle)))
    self._handle = handle.value
    self._finalizer = weakref.finalize(self, lib.fsim_recorder_free, self._handle)
  def mark(self, label: str, robot: str | None = None, **data) -> None:
    """Adds a mark to the current episode; `data` must be JSON-serializable."""
    check(lib.fsim_recorder_mark(self._handle, text(label), text(robot),
                                 json.dumps(data, allow_nan=False).encode("utf-8")))
  @property
  def error(self) -> Error | None:
    """The first recording failure, or None while recording works."""
    message = C.c_char_p()
    status = lib.fsim_recorder_status(self._handle, C.byref(message))
    if status == 0:
      return None
    return Error(status, status_name(status), (message.value or b"").decode("utf-8", "replace"))
  def close(self) -> None:
    """Ends the current episode and writes its index; raises the first recording failure."""
    check(lib.fsim_recorder_close(self._handle))
  def __enter__(self) -> "Recorder":
    return self
  def __exit__(self, kind, error, traceback) -> None:
    try:
      self.close()
    except Error as failure:
      if error is None:
        raise
      add_note(error, f"Closing the recorder also failed: {failure}")
