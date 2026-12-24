"""The wire to the ESP32: USB serial ("/dev/ttyUSB0") or Wi-Fi ("udp:robotservos.local:4210").

"auto" tries every USB port until the servo ESP32 answers, then Wi-Fi.
"""
import fcntl
import glob
import os
import socket
import termios
import time

from . import servo_map

WIFI = 'udp:robotservos.local:4210'


class SerialLink:
    def __init__(self, port, baud=115200):
        import serial
        self.port = serial.Serial(port, baud, timeout=0, write_timeout=0.2,
                                  exclusive=True)          # never the camera's port
        fcntl.ioctl(self.port.fd, termios.TIOCEXCL)      # even a refused open restarts a board
        self.buffer = b''
        time.sleep(2.0)                       # opening the port restarts the ESP32

    def send(self, line):
        self.port.write(line.encode())

    def receive(self):
        self.buffer += self.port.read(4096)
        *lines, self.buffer = self.buffer.split(b'\n')
        return [x.decode('ascii', 'ignore') for x in lines]

    def close(self):
        self.port.close()


class UdpLink:
    def __init__(self, host, port):
        self.address = (socket.gethostbyname(host), int(port))     # looked up once
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setblocking(False)

    def send(self, line):
        self.socket.sendto(line.encode(), self.address)

    def receive(self):
        lines = []
        while True:
            try:
                lines += self.socket.recv(1024).decode('ascii', 'ignore').splitlines()
            except (BlockingIOError, ConnectionRefusedError):
                return lines

    def close(self):
        self.socket.close()


def is_servo_board(link, seconds=4.5):
    """Does the servo sketch answer? (An ESP32-CAM on another port does not.)"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        link.send(servo_map.frame('P'))
        time.sleep(0.1)
        if any((servo_map.parse(x) or [''])[0] == 'K' for x in link.receive()):
            return True
    return False


silent = {}                 # (port, its device file) -> how often it was not the servo ESP32


def find():
    """(link, port) of the servo ESP32.

    Opening a port restarts the board on it, so a port that was silent twice (the ESP32-CAM)
    is left alone until it is plugged in again.
    """
    problems = []
    for port in sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')) + [WIFI]:
        key = (port, os.stat(port).st_ino if os.path.exists(port) else None)
        if port != WIFI and silent.get(key, 0) >= 2:
            problems.append(f'{port}: another board')
            continue
        try:
            link = connect(port)
        except Exception as error:
            problems.append(f'{port}: {error}')
            continue
        try:
            if is_servo_board(link):
                return link, port
            problems.append(f'{port}: no answer from the servo sketch')
            silent[key] = silent.get(key, 0) + 1
        except Exception as error:
            problems.append(f'{port}: {error}')
        link.close()
    raise OSError('servo ESP32 not found. ' + '; '.join(problems))


def connect(port):
    if port == 'auto':
        return find()[0]
    if port.startswith('udp:'):
        return UdpLink(*port[4:].rsplit(':', 1))
    return SerialLink(port)
