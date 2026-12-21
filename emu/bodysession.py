"""The rules of the connections of the body protocol (docs/campaign/body-protocol.md), through the C layer of body/
(session.c): the emulator asks the same code as the firmware who may command, what a text means, who gets which message
and which client must be closed. This file only holds the callbacks that the C layer calls (the sockets are the
server's) and the memory of the layer. The layer is not re-entrant and is not thread-safe: call it from one thread, and not
from its own callbacks."""
import ctypes

import bodycodec as codec
import brodylib as bl

MAX_CLIENTS = 4
SENT, FULL = 0, 1                   # BRODY_SESSION_SENT, BRODY_SESSION_FULL
LINK_OK, LINK_NO_SESSION, LINK_QUEUE_FULL, LINK_BAD_MESSAGE = 0, -1, -2, -3   # BRODY_LINK_*
CLIENT_FREE, CLIENT_NEW, CLIENT_ACTIVE, CLIENT_CLOSING = range(4)             # brody_client_state

_vp, _sz = ctypes.c_void_p, ctypes.c_size_t
_NOW = ctypes.CFUNCTYPE(ctypes.c_uint64, _vp)
_SEND = ctypes.CFUNCTYPE(ctypes.c_int, _vp, ctypes.c_int, ctypes.POINTER(ctypes.c_char), _sz)
_PUSH = ctypes.CFUNCTYPE(ctypes.c_int, _vp, ctypes.POINTER(bl.MsgIn))
_CLOSE = ctypes.CFUNCTYPE(None, _vp, ctypes.c_int)


class _Ops(ctypes.Structure):
    """brody_session_ops"""
    _fields_ = [("user", _vp), ("now_us", _NOW), ("send", _SEND), ("push", _PUSH), ("close", _CLOSE)]


def _declare(lib):
    if getattr(lib, "_session_declared", False):
        return
    c_int, c_char_p = ctypes.c_int, ctypes.c_char_p
    for name, res, args in (
            ("brody_session_size", _sz, []),
            ("brody_session_init", c_int, [_vp, ctypes.POINTER(_Ops), c_char_p, c_char_p]),
            ("brody_session_connect", c_int, [_vp]),
            ("brody_session_text", None, [_vp, c_int, c_char_p, _sz]),
            ("brody_session_binary", None, [_vp, c_int]),
            ("brody_session_left", None, [_vp, c_int]),
            ("brody_session_out", None, [_vp, ctypes.POINTER(bl.MsgOut)]),
            ("brody_session_commander", c_int, [_vp]),
            ("brody_session_client_state", c_int, [_vp, c_int])):
        fn = getattr(lib, name)
        fn.restype, fn.argtypes = res, args
    lib._session_declared = True


class Session:
    """The C layer, with its callbacks given as Python callables:
    now_us() -> int; send(client, text: bytes) -> SENT or FULL; push(kind: str, fields: dict) -> 0 or a LINK_* refusal
    (what World.send_result returns); close(client)."""

    def __init__(self, now_us, send, push, close, token, name="emu", lib=None):
        self.lib = lib or bl.load()
        _declare(self.lib)
        self._mem = (ctypes.c_uint64 * ((self.lib.brody_session_size() + 7) // 8))()
        self.ptr = ctypes.cast(self._mem, _vp)

        def c_push(_u, m):
            kind = codec.KINDS.get(m.contents.kind)
            if kind is None:
                return LINK_BAD_MESSAGE
            return push(kind, codec.fields_of(kind, m.contents))

        self._cb = (_NOW(lambda _u: now_us()),
                    _SEND(lambda _u, c, text, n: send(c, ctypes.string_at(text, n))),
                    _PUSH(c_push),
                    _CLOSE(lambda _u, c: close(c)))
        self._ops = _Ops(None, *self._cb)
        if self.lib.brody_session_init(self.ptr, ctypes.byref(self._ops), token.encode("utf-8"), name.encode("ascii")) != 0:
            raise ValueError("the token is longer than %d characters" % codec.TOKEN_MAX)

    def connect(self):
        """The number of the new client, or -1 if the four places are taken."""
        return self.lib.brody_session_connect(self.ptr)

    def text(self, client, frame):
        data = frame if isinstance(frame, bytes) else frame.encode("utf-8", "replace")
        self.lib.brody_session_text(self.ptr, client, data, len(data))

    def binary(self, client):
        self.lib.brody_session_binary(self.ptr, client)

    def left(self, client):
        self.lib.brody_session_left(self.ptr, client)

    def out(self, msg):
        """A message of the body (a MsgOut) to the clients."""
        self.lib.brody_session_out(self.ptr, ctypes.byref(msg))

    def commander(self):
        return self.lib.brody_session_commander(self.ptr)

    def client_state(self, client):
        return self.lib.brody_session_client_state(self.ptr, client)
