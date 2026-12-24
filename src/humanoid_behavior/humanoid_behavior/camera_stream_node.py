"""Real camera -> /camera/image_raw and /camera/camera_info.

ESP32-CAM (firmware/esp32cam_stream):            source: auto (USB cable, else Wi-Fi)
                                                 or http://robotcam.local:81/stream
USB camera:                                      source: "0"
fov_deg is the lens's angle along the picture's long side: about 65 for the standard lens.
rotate turns the picture clockwise by 0, 90, 180 or 270 degrees, for a camera that is
mounted on its side or upside down.
"""
import fcntl
import glob
import os
import struct
import termios
import threading
import time
import urllib.request
import zlib
from array import array

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .vision import focal_from_fov


WIFI = 'http://robotcam.local:81/stream'
TURN = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}


def newest_jpeg(buffer):
    """bytes received so far -> (newest complete JPEG or None, bytes to keep)."""
    end = buffer.rfind(b'\xff\xd9')
    start = buffer.rfind(b'\xff\xd8', 0, end) if end >= 0 else -1
    if start < 0:
        return None, buffer[-2_000_000:]
    return buffer[start:end + 2], buffer[end + 2:]


class MjpegStream:
    """Video over http. Always hands out the newest picture and notices a dead link in 3 s."""

    def __init__(self, url):
        self.answer, self.buffer = urllib.request.urlopen(url, timeout=3.0), b''

    def read(self):
        while True:
            data = self.answer.read1(65536)
            if not data:
                return False, None
            picture, self.buffer = newest_jpeg(self.buffer + data)
            if picture:
                image = cv2.imdecode(np.frombuffer(picture, np.uint8), cv2.IMREAD_COLOR)
                if image is not None:
                    return True, image

    def release(self):
        self.answer.close()


def newest_frame(buffer):
    """The same for the USB video: RCAM, length, CRC-32, JPEG. Damaged pictures are skipped."""
    newest, at = None, buffer.find(b'RCAM')
    while at >= 0:
        if len(buffer) < at + 12:
            return newest, buffer[at:]
        size, crc = struct.unpack_from('<II', buffer, at + 4)
        if size < 100_000:
            if len(buffer) < at + 12 + size:
                return newest, buffer[at:]
            data = buffer[at + 12:at + 12 + size]
            if zlib.crc32(data) == crc:
                newest = data
                at = buffer.find(b'RCAM', at + 12 + size)
                continue
        at = buffer.find(b'RCAM', at + 4)
    return newest, buffer[-3:]


class UsbStream:
    """ESP32-CAM on its USB cable. It listens first, so another board gets no stray commands."""

    BAUD = 921600

    def __init__(self, port):
        import serial
        self.port = serial.Serial(baudrate=self.BAUD, timeout=0.05, exclusive=True)
        self.port.dtr = self.port.rts = False         # otherwise the base holds the board in reset
        self.port.port = port
        self.told = False
        self.port.open()
        fcntl.ioctl(self.port.fd, termios.TIOCEXCL)   # even a refused open would restart the board
        self.buffer = b''

    def read(self, seconds=3.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.buffer += self.port.read(max(1, self.port.in_waiting))
            picture, self.buffer = newest_frame(self.buffer)
            if picture:
                if not self.told:                     # surely the camera: it may stop its Wi-Fi
                    self.port.write(b'U')
                    self.told = True
                image = cv2.imdecode(np.frombuffer(picture, np.uint8), cv2.IMREAD_COLOR)
                if image is not None:
                    return True, image
        return False, None

    def release(self):
        self.port.close()


silent = {}                 # (port, its device file) -> how often it sent no video


def find_usb():
    """((stream, port, first picture) of the ESP32-CAM on USB or None, was a port in use?).

    Opening a port restarts the board on it, so a port without video is tried only twice.
    """
    busy = False
    for port in sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')):
        stream = None
        try:
            key = (port, os.stat(port).st_ino)
            if silent.get(key, 0) >= 2:
                continue
            stream = UsbStream(port)
            ok, image = stream.read(5.0)
            if ok:
                silent.pop(key, None)
                return (stream, port, image), False
            silent[key] = silent.get(key, 0) + 1
        except OSError:                               # in use by the servo program, unplugged
            busy = True
        if stream is not None:
            stream.release()
    return None, busy


class CameraStream(Node):
    def __init__(self):
        super().__init__('camera_stream')
        self.source = str(self.declare_parameter('source', '0').value)
        self.fov = float(self.declare_parameter('fov_deg', 65.0).value)
        self.turn = TURN.get(int(self.declare_parameter('rotate', 0).value))
        self.image_pub = self.create_publisher(Image, 'camera/image_raw', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, 'camera/camera_info',
                                              qos_profile_sensor_data)
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        waits = 0
        while rclpy.ok():
            capture, problem, name, image = None, 'the video stopped', self.source, None
            try:
                if self.source == 'auto':
                    found, busy = find_usb()
                    waits += 1
                    if found:
                        capture, name, image = found
                        waits = 0
                    elif busy and waits < 15:          # the servo program is trying the ports
                        name = 'USB'
                        raise OSError('port in use')
                    else:
                        name = WIFI
                        capture = MjpegStream(WIFI)
                elif self.source.startswith('http'):
                    capture = MjpegStream(self.source)
                else:
                    capture = cv2.VideoCapture(
                        int(self.source) if self.source.isdigit() else self.source)
                    capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)    # newest picture, not a queue
                ok, image = (True, image) if image is not None else capture.read()
                if ok:
                    self.get_logger().info(f'camera open: {name}')
                while ok and rclpy.ok():
                    self.send(image)
                    ok, image = capture.read()
            except OSError as error:                           # not on the network, timeout
                problem = str(error)
            finally:
                if capture is not None:
                    capture.release()
            if rclpy.ok():
                self.get_logger().warn(f'no picture from {name} ({problem}), trying again')
                time.sleep(1.0)

    def send(self, image):
        f = focal_from_fov(max(image.shape[:2]), self.fov)     # before turning: along the long side
        if self.turn is not None:
            image = cv2.rotate(image, self.turn)
        height, width = image.shape[:2]
        msg = Image(height=height, width=width, encoding='bgr8', step=3 * width,
                    data=array('B', image.tobytes()))
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_optical_frame'
        info = CameraInfo(header=msg.header, height=height, width=width,
                          distortion_model='plumb_bob', d=[0.0] * 5,
                          k=[f, 0.0, width / 2, 0.0, f, height / 2, 0.0, 0.0, 1.0],
                          r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                          p=[f, 0.0, width / 2, 0.0, 0.0, f, height / 2, 0.0, 0.0, 0.0, 1.0, 0.0])
        self.info_pub.publish(info)
        self.image_pub.publish(msg)


def main():
    rclpy.init()
    node = CameraStream()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
