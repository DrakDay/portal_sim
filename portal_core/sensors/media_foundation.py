"""H.264 in an MP4 file through Media Foundation, the encoder Windows itself ships.

Isaac Sim's Python has no video encoder usable here. Its OpenCV is built without one, and its `omni.videoencoding`
extension writes one file at a time while a pass records seven. Media Foundation needs nothing but Windows 10/11, and
uses the GPU's encoder when the machine has one.

ctypes against the COM interfaces, limited to what one constant-rate video stream needs. The numbers after each method
name are its place in the interface's method table (mfobjects.h, mfreadwrite.h, mftransform.h); they are a fixed ABI.
"""
from __future__ import annotations

import ctypes
import sys
import threading
import uuid
from ctypes import POINTER, byref, c_int64, c_long, c_uint32, c_uint64, c_void_p, c_wchar_p
from pathlib import Path

import numpy as np

HARDWARE, SOFTWARE = 'hardware', 'software'

_MF_VERSION = 0x00020070
_COINIT_MULTITHREADED = 0
_RPC_E_CHANGED_MODE = -2147417850       # this thread already runs COM in the other mode, which works as well
_SECOND = 10_000_000                    # Media Foundation counts time in 100 ns

# One encoder opens at a time in this process. The GPU encoder is not safe to open from two threads at once: with five
# streams starting together, 3 of 25 runs got an access violation in SetInputMediaType, and one capture hung in it
# (measured 2026-12-22, RTX 5080). Encoding itself runs in parallel.
_OPENING = threading.Lock()


class _GUID(ctypes.Structure):
    _fields_ = [('bytes', ctypes.c_ubyte * 16)]

    def __init__(self, text: str):
        super().__init__((ctypes.c_ubyte * 16)(*uuid.UUID(text).bytes_le))


def _fourcc(code: bytes) -> _GUID:
    return _GUID(f'{int.from_bytes(code, "little"):08x}-0000-0010-8000-00aa00389b71')


_VIDEO, _H264, _NV12 = _fourcc(b'vids'), _fourcc(b'H264'), _fourcc(b'NV12')
_MAJOR_TYPE = _GUID('48eba18e-f8c9-4687-bf11-0a74c9f96a8f')
_SUBTYPE = _GUID('f7e34c9a-42e8-4714-b74b-cb29d72c35e5')
_AVG_BITRATE = _GUID('20332624-fb0d-4d9e-bd0d-cbf6786c102e')
_INTERLACE_MODE = _GUID('e2724bb8-e676-4806-b4b2-a8d6efb44ccd')
_FRAME_SIZE = _GUID('1652c33d-d6b2-4012-b834-72030849a37d')
_FRAME_RATE = _GUID('c459a2e8-3d2c-4e44-b132-fee5156c7bb0')
_PIXEL_ASPECT = _GUID('c6376a1e-8d0a-4027-be45-6d9a0ad39bb6')
_YUV_MATRIX = _GUID('3e23d450-2c75-4d25-a00e-b91670d12327')
_NOMINAL_RANGE = _GUID('c21b8ee5-b956-4071-8daf-325edf5cab11')
_ENABLE_HARDWARE = _GUID('a634a91c-822b-41b9-a494-4de4643612b0')
_RATE_CONTROL_MODE = _GUID('1c0608e9-370c-4710-8a58-cb6181c42423')
_QUALITY = _GUID('fcbf57a3-7ea5-4b0c-9644-69b40c39c391')
_SINK_WRITER_EX = _GUID('588d72ab-5bc1-496a-8714-b70617141b25')
_HARDWARE_URL = _GUID('2fb866ac-b078-4942-ab6c-003d05cda674')

_PROGRESSIVE, _BT601, _RANGE_16_235, _RATE_CONTROL_QUALITY = 2, 2, 2, 3


class _Com:
    """One COM object, released once."""

    def __init__(self, pointer: c_void_p):
        self.pointer = pointer

    def call(self, index: int, *args) -> None:
        self._raw(index, *args, restype=ctypes.HRESULT)        # HRESULT: ctypes raises OSError on failure

    def try_call(self, index: int, *args) -> bool:
        return self._raw(index, *args, restype=c_long) >= 0

    def _raw(self, index: int, *args, restype):
        table = ctypes.cast(self.pointer, POINTER(POINTER(c_void_p))).contents
        types = [c_void_p] + [type(a) if isinstance(a, ctypes._SimpleCData) else c_void_p for a in args]
        return ctypes.WINFUNCTYPE(restype, *types)(table[index])(self.pointer, *args)

    def release(self) -> None:
        if self.pointer:
            self._raw(2, restype=c_long)
            self.pointer = None


def _create(function, *args) -> _Com:
    out = c_void_p()
    function(*args, byref(out))
    return _Com(out)


def _attributes(create, *, u32=(), u64=(), guid=()) -> _Com:
    """An IMFAttributes, or an IMFMediaType which is one, with these values set."""
    obj = create()
    for key, value in u32:
        obj.call(21, byref(key), c_uint32(int(value)))         # SetUINT32
    for key, (high, low) in u64:
        obj.call(22, byref(key), c_uint64((int(high) << 32) | int(low)))   # SetUINT64
    for key, value in guid:
        obj.call(24, byref(key), byref(value))                 # SetGUID
    return obj


def _libraries():
    plat, readwrite = ctypes.OleDLL('mfplat'), ctypes.OleDLL('mfreadwrite')
    return plat, readwrite


def available() -> tuple[bool, str]:
    """Whether this machine can encode, and why not. Never raises."""
    if sys.platform != 'win32':
        return False, f'Media Foundation is part of Windows; this is {sys.platform}'
    try:
        _libraries()
    except OSError as exc:              # Windows "N" editions ship without the media features
        return False, f'Media Foundation is not installed: {exc}'
    return True, 'Windows Media Foundation H.264'


class Mp4Writer:
    """One MP4 file. Create, append and close on the same thread."""

    def __init__(self, path: Path, size: tuple[int, int], fps: float, *, quality: int, hardware: bool):
        """size: (width, height), both even, since H.264 stores colour at half resolution.
        quality: 0-100, constant quality. hardware: use the GPU's encoder if the machine has one."""
        width, height = size
        if width % 2 or height % 2:
            raise ValueError(f'H.264 needs an even width and height, got {width}x{height}')
        self.size, self.fps, self.frames = (width, height), float(fps), 0
        self.encoder: str | None = None                # HARDWARE or SOFTWARE: what Windows chose
        self._plat, self._readwrite = _libraries()
        self._ole = ctypes.OleDLL('ole32')
        self._writer: _Com | None = None
        self._com = self._started = False
        try:
            with _OPENING:
                self._open(Path(path), quality, hardware)
        except Exception:
            self._shutdown()
            raise

    def _open(self, path: Path, quality: int, hardware: bool) -> None:
        try:
            self._ole.CoInitializeEx(None, _COINIT_MULTITHREADED)
            self._com = True
        except OSError as exc:
            if exc.winerror != _RPC_E_CHANGED_MODE:
                raise
        self._plat.MFStartup(_MF_VERSION, 0)
        self._started = True
        width, height = self.size
        shape = [(_FRAME_SIZE, (width, height)), (_FRAME_RATE, (round(self.fps * 1000), 1000)), (_PIXEL_ASPECT, (1, 1))]
        colour = [(_INTERLACE_MODE, _PROGRESSIVE), (_YUV_MATRIX, _BT601), (_NOMINAL_RANGE, _RANGE_16_235)]
        # The bitrate is required, and only steers an encoder that has no constant-quality mode.
        bitrate = max(1_000_000, round(width * height * self.fps * 0.1))
        made: list[_Com] = []

        def make(create, **values) -> _Com:
            made.append(_attributes(create, **values))
            return made[-1]

        def attributes():
            return _create(lambda out: self._plat.MFCreateAttributes(out, 4))

        def media_type():
            return _create(self._plat.MFCreateMediaType)

        try:
            options = make(attributes, u32=[(_ENABLE_HARDWARE, hardware)])
            output = make(media_type, guid=[(_MAJOR_TYPE, _VIDEO), (_SUBTYPE, _H264)], u64=shape,
                          u32=[*colour, (_AVG_BITRATE, bitrate)])
            source = make(media_type, guid=[(_MAJOR_TYPE, _VIDEO), (_SUBTYPE, _NV12)], u64=shape, u32=colour)
            encoding = make(attributes, u32=[(_RATE_CONTROL_MODE, _RATE_CONTROL_QUALITY), (_QUALITY, quality)])
            self._writer = _create(self._readwrite.MFCreateSinkWriterFromURL, c_wchar_p(str(path)), None,
                                   options.pointer)
            stream = c_uint32()
            self._writer.call(3, output.pointer, byref(stream))                         # AddStream
            self._writer.call(4, stream, source.pointer, encoding.pointer)              # SetInputMediaType
            self._writer.call(5)                                                        # BeginWriting
            self._stream = stream
        finally:
            for obj in made:
                obj.release()
        self.encoder = self._chosen_encoder()

    def _chosen_encoder(self) -> str:
        """HARDWARE when one of the stream's transforms belongs to a device."""
        ex, found = c_void_p(), SOFTWARE
        if not self._writer.try_call(0, byref(_SINK_WRITER_EX), byref(ex)):             # QueryInterface
            return found
        ex = _Com(ex)
        index = 0
        while True:
            category, transform = _GUID(str(uuid.UUID(int=0))), c_void_p()
            if not ex.try_call(14, self._stream, c_uint32(index), byref(category), byref(transform)):
                break                                                                   # GetTransformForStream
            transform, attributes, length = _Com(transform), c_void_p(), c_uint32()
            if transform.try_call(8, byref(attributes)):                                # GetAttributes
                attributes = _Com(attributes)
                if attributes.try_call(11, byref(_HARDWARE_URL), byref(length)):        # GetStringLength
                    found = HARDWARE
                attributes.release()
            transform.release()
            index += 1
        ex.release()
        return found

    def append(self, rgb: np.ndarray) -> None:
        """Encode one uint8 (height, width, 3) RGB frame."""
        width, height = self.size
        if rgb.shape != (height, width, 3) or rgb.dtype != np.uint8:
            raise ValueError(f'expected uint8 {(height, width, 3)}, got {rgb.dtype} {rgb.shape}')
        nv12 = _nv12(rgb)
        buffer = _create(self._plat.MFCreateMemoryBuffer, c_uint32(nv12.nbytes))
        sample = None
        try:
            data = c_void_p()
            buffer.call(3, byref(data), None, None)                                     # Lock
            ctypes.memmove(data, nv12.ctypes.data, nv12.nbytes)
            buffer.call(4)                                                              # Unlock
            buffer.call(6, c_uint32(nv12.nbytes))                                       # SetCurrentLength
            sample = _create(self._plat.MFCreateSample)
            sample.call(42, buffer.pointer)                                             # AddBuffer
            start, end = (round(n * _SECOND / self.fps) for n in (self.frames, self.frames + 1))
            sample.call(36, c_int64(start))                                             # SetSampleTime
            sample.call(38, c_int64(end - start))                                       # SetSampleDuration
            self._writer.call(6, self._stream, sample.pointer)                          # WriteSample
        finally:
            if sample is not None:
                sample.release()
            buffer.release()
        self.frames += 1

    def close(self) -> None:
        """Write the index that makes the file playable. Idempotent."""
        try:
            if self._writer is not None and self.frames:
                self._writer.call(11)                                                   # Finalize
        finally:
            self._shutdown()

    def _shutdown(self) -> None:
        if self._writer is not None:
            self._writer.release()
            self._writer = None
        if self._started:
            self._plat.MFShutdown()
            self._started = False
        if self._com:
            ctypes.WinDLL('ole32').CoUninitialize()
            self._com = False


def _nv12(rgb: np.ndarray) -> np.ndarray:
    """RGB as the encoder's own format: full-resolution luma, then interleaved half-resolution colour (BT.601)."""
    import cv2
    height, width = rgb.shape[:2]
    planar = cv2.cvtColor(rgb, cv2.COLOR_RGB2YUV_I420)
    out = np.empty_like(planar)
    out[:height] = planar[:height]
    out[height:] = np.ascontiguousarray(planar[height:]).reshape(2, -1).T.reshape(height // 2, width)
    return out
