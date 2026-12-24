"""USB video: whole pictures only, whatever else is on the wire."""
import struct
import zlib

from humanoid_behavior.camera_stream_node import newest_frame


def frame(data):
    return b'RCAM' + struct.pack('<II', len(data), zlib.crc32(data)) + data


def test_frames():
    a, b = b'\xff\xd8one' * 50, b'\xff\xd8two' * 60
    assert newest_frame(b'boot text' + frame(a) + b'\nready\n' + frame(b))[0] == b
    damaged = bytearray(frame(b))
    damaged[40] ^= 1
    assert newest_frame(frame(a) + bytes(damaged))[0] == a
    got, rest = None, b''
    for i in range(0, len(frame(a)), 7):              # arrives in small pieces
        picture, rest = newest_frame(rest + frame(a)[i:i + 7])
        got = picture or got
    assert got == a
    assert newest_frame(b'RCAM' + b'\xff' * 40 + frame(a))[0] == a      # nonsense length


def test_stream_listens_first_then_stops_the_wifi():
    """Nothing is sent before a picture came: the port could be another board."""
    import os
    import pty
    import select

    import cv2
    import numpy as np
    from humanoid_behavior.camera_stream_node import UsbStream
    board, laptop = pty.openpty()
    stream = UsbStream(os.ttyname(laptop))
    try:
        assert stream.read(0.3) == (False, None)
        assert not select.select([board], [], [], 0.1)[0]
        jpeg = cv2.imencode('.jpg', np.full((24, 32, 3), 90, np.uint8))[1].tobytes()
        os.write(board, b'boot\r\n' + frame(jpeg))
        ok, image = stream.read(2.0)
        assert ok and image.shape == (24, 32, 3)
        assert os.read(board, 10) == b'U'
    finally:
        stream.release()
        os.close(board)
        os.close(laptop)


def test_find_usb_reports_a_port_in_use(monkeypatch):
    """The servo program may hold the camera's port while it looks for its own board."""
    from humanoid_behavior import camera_stream_node as c
    monkeypatch.setattr(c.glob, 'glob', lambda p: ['/dev/null', '/dev/zero'] if 'USB' in p else [])
    monkeypatch.setattr(c, 'silent', {})
    opened = []

    class Port:
        def __init__(self, port):
            opened.append(port)
            if port == '/dev/null':
                raise OSError('in use')

        def read(self, _seconds):
            return False, None

        def release(self):
            pass
    monkeypatch.setattr(c, 'UsbStream', Port)
    for _ in range(4):
        assert c.find_usb() == (None, True)
    assert opened.count('/dev/zero') == 2                  # silent twice: left alone
