"""The JSON text of the body protocol (docs/campaign/body-protocol.md), through the C codec of body/ (codec.c):
the emulator reads and writes the texts with the same code as the firmware."""
import ctypes
from dataclasses import dataclass

import brodylib as bl

FIELD_MAX = 24
TOKEN_MAX = 64
MAX_TEXT = 1024
MAX_OUT = 2048
VERSION = 1
CODE_NAMES = ["ok", "bad_json", "too_long", "too_deep", "unknown_message", "unknown_version", "missing_field",
              "bad_value", "out_of_range", "no_session", "queue_full", "not_commander", "bad_token"]
KINDS = {bl.MSG_HELLO: "hello", bl.MSG_STAND: "stand", bl.MSG_SIT: "sit", bl.MSG_TWIST: "twist",
         bl.MSG_POSE: "pose", bl.MSG_STOP: "stop"}
_FIELDS = {"twist": ("vx_m_s", "vy_m_s", "wz_rad_s"), "pose": ("z_m", "roll_rad", "pitch_rad", "yaw_rad")}


class Hello(ctypes.Structure):
    _fields_ = [("token", ctypes.c_char * (TOKEN_MAX + 1)), ("watch", ctypes.c_int)]


class Err(ctypes.Structure):
    _fields_ = [("code", ctypes.c_int), ("field", ctypes.c_char * FIELD_MAX)]


class Refused(Exception):
    """A text that the codec did not take: `code` is the name of the error code, `field` the member it is about."""

    def __init__(self, code, field=""):
        super().__init__(code if not field else "%s (%s)" % (code, field))
        self.code, self.field = code, field


@dataclass
class Decoded:
    kind: str          # "hello", "stand", ...
    fields: dict       # the arguments of World.send / Body.push: vx_m_s, ... or version
    token: str = ""
    watch: bool = False


_lib = None


def _load():
    global _lib
    if _lib is None:
        lib = bl.load()
        vp, sz = ctypes.c_char_p, ctypes.c_size_t
        lib.brody_codec_decode.restype = ctypes.c_int
        lib.brody_codec_decode.argtypes = [vp, sz, ctypes.POINTER(bl.MsgIn), ctypes.POINTER(Hello), ctypes.POINTER(Err)]
        lib.brody_codec_encode.restype = sz
        lib.brody_codec_encode.argtypes = [ctypes.POINTER(bl.MsgOut), ctypes.c_char_p, sz]
        lib.brody_codec_encode_error.restype = sz
        lib.brody_codec_encode_error.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_char_p, sz]
        lib.brody_codec_encode_hello.restype = sz
        lib.brody_codec_encode_hello.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_uint64, ctypes.c_char_p, sz]
        _lib = lib
    return _lib


def decode(text):
    """One text (str or bytes) of the server into a `Decoded`, or raise `Refused`."""
    lib = _load()
    data = text if isinstance(text, bytes) else text.encode("utf-8", "replace")
    m, h, e = bl.MsgIn(), Hello(), Err()
    rc = lib.brody_codec_decode(data, len(data), ctypes.byref(m), ctypes.byref(h), ctypes.byref(e))
    if rc != 0:
        raise Refused(CODE_NAMES[rc] if rc < len(CODE_NAMES) else "unknown", e.field.decode("ascii", "replace"))
    kind = KINDS[m.kind]
    if kind == "hello":
        return Decoded(kind, fields_of(kind, m), h.token.decode("utf-8", "replace"), bool(h.watch))
    return Decoded(kind, fields_of(kind, m))


def fields_of(kind, m):
    """The arguments of World.send for a `MsgIn` of this kind name."""
    if kind == "hello":
        return {"version": m.version}
    return {f: getattr(m, f) for f in _FIELDS.get(kind, ())}


def encode(msg):
    """A `MsgOut` of the body as the text of the contract."""
    buf = ctypes.create_string_buffer(MAX_OUT)
    n = _load().brody_codec_encode(ctypes.byref(msg), buf, MAX_OUT)
    if n == 0:
        raise ValueError("the codec cannot write message kind %d" % msg.kind)
    return buf.raw[:n].decode("ascii")


def encode_error(code, field=None):
    buf = ctypes.create_string_buffer(256)
    n = _load().brody_codec_encode_error(CODE_NAMES.index(code), field.encode("ascii") if field else None, buf, 256)
    return buf.raw[:n].decode("ascii")


def encode_hello(watch, body="emu", time_us=0):
    buf = ctypes.create_string_buffer(256)
    n = _load().brody_codec_encode_hello(1 if watch else 0, body.encode("ascii"), time_us, buf, 256)
    return buf.raw[:n].decode("ascii")
