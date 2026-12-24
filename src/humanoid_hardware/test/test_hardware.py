import pathlib
import shutil
import subprocess

import pytest
from humanoid_hardware import servo_map as sm
from humanoid_hardware.calibrate import calibrate_joint, check_direction

HERE = pathlib.Path(__file__).resolve().parent
CONFIG = HERE.parent / 'config' / 'servos.yaml'


def test_pulses_and_limits():
    servo = sm.Servo(3, 1520, -1)
    assert servo.pulse(0) == 1520 and servo.pulse(10) == 1409
    assert servo.pulse(500) == sm.PULSE_MIN and servo.pulse(-500) == sm.PULSE_MAX
    assert sm.clamp_joint('left_ankle', 60) == 22 and sm.clamp_joint('left_knee', -200) == -120


def test_lines_are_checked():
    line = sm.frame('S,0:1500')
    assert sm.parse(line) == ['S', '0:1500']
    assert sm.parse(line.replace('1500', '1600')) is None
    assert sm.parse('rubbish') is None and sm.parse('') is None


def test_config_round_trip(tmp_path):
    servos = sm.load(CONFIG)
    servos['left_knee'].center_us, servos['left_knee'].direction = 1444, -1
    sm.save(tmp_path / 's.yaml', servos)
    assert sm.load(tmp_path / 's.yaml') == servos


def test_robot_without_shoulders(tmp_path):
    """The real robot has six servos, each with its own safe range."""
    servos = sm.load(CONFIG)
    assert list(servos) == [j for j in sm.JOINTS if 'shoulder' not in j]
    hip = servos['left_hip']
    assert hip.pulse(0) == hip.center_us and hip.min_us <= hip.pulse(90) and hip.pulse(-90) <= hip.max_us
    assert hip.pulse(90) == hip.min_us or hip.pulse(90) == hip.max_us


def test_camera_port_is_left_alone(monkeypatch):
    """The ESP32-CAM restarts whenever its port is opened: not again and again."""
    from humanoid_hardware import link

    class Dots:
        def send(self, _line):
            pass

        def receive(self):
            return ['.....']

        def close(self):
            pass
    opened = []

    def connect(port):
        opened.append(port)
        if port == link.WIFI:
            raise OSError('not on Wi-Fi')
        return Dots()
    monkeypatch.setattr(link.glob, 'glob', lambda p: ['/dev/null'] if 'USB' in p else [])
    monkeypatch.setattr(link, 'connect', connect)
    monkeypatch.setattr(link, 'is_servo_board', lambda _link: False)
    monkeypatch.setattr(link, 'silent', {})
    for _ in range(5):
        with pytest.raises(OSError):
            link.find()
    assert opened.count('/dev/null') == 2 and opened.count(link.WIFI) == 5


def test_slew():
    slew = sm.Slew(300)
    assert slew.step({'left_hip': 0.0}, 0.02) == {'left_hip': 0.0}
    assert slew.step({'left_hip': 90.0}, 0.02)['left_hip'] == pytest.approx(6.0)
    assert slew.step({'left_hip': float('nan')}, 0.02)['left_hip'] == pytest.approx(6.0)


class FakeServos:
    """A servo on channel 5, mounted backwards, whose zero pose is at 1566 us."""
    def __init__(self):
        self.us = {}

    def send(self, line):
        fields = sm.parse(line)
        if fields[0] == 'O':
            self.us = {}
        for f in fields[1:]:
            c, us = f.split(':')
            self.us[int(c)] = int(us)

    def answer(self, question):
        if 'Power' in question:
            return 'y'
        if 'go stiff' in question:
            return 'y' if 5 in self.us else 'n'
        if 'Which channel' in question:
            return '5'
        if question.strip().endswith('us >'):
            off = 1566 - self.us[5]
            return 'ok' if abs(off) < 6 else ('++' if off > 50 else '+' if off > 0 else '-')
        if 'FORWARD' in question:
            return 'y' if self.us[5] < 1566 else 'n'
        return ''


def test_calibration():
    fake, servo = FakeServos(), sm.Servo(2)
    assert calibrate_joint('left_knee', servo, fake, fake.answer, lambda text: None)
    assert (servo.channel, servo.center_us, servo.direction, servo.calibrated) == (5, 1566, -1, True)
    assert fake.us == {}                               # left without power


def test_direction_check():
    """Only the direction is asked; the known centre and channel stay."""
    fake, servo = FakeServos(), sm.Servo(5, 1566)
    assert check_direction('left_knee', servo, fake, fake.answer, lambda text: None)
    assert (servo.channel, servo.center_us, servo.direction, servo.calibrated) == (5, 1566, -1, True)
    assert fake.us == {}                               # left without power
    assert not check_direction('left_knee', sm.Servo(5), fake, lambda q: 'skip', lambda text: None)


def run_firmware(tmp_path, text, wifi=0, imu=1, devices=7):
    """Compiles the sketch against a stand-in for the Arduino libraries and talks to it."""
    program = tmp_path / 'fw'
    sketch = (HERE.parent / 'firmware' / 'humanoid_servos' / 'humanoid_servos.ino').read_text()
    (tmp_path / 'fw.cpp').write_text('#include "arduino_stub.h"\n' + sketch + '\n#include "stub_main.h"\n')
    subprocess.run(['g++', '-Wall', '-Werror', '-std=c++17', f'-DUSE_WIFI={wifi}', f'-DUSE_IMU={imu}',
                    f'-DDEVICES={devices}', '-I', str(HERE / 'arduino_stub'),
                    str(tmp_path / 'fw.cpp'), '-o', str(program)], check=True)
    out = subprocess.run([str(program)], input=text, capture_output=True, text=True, check=True).stdout
    return out.splitlines(), [sm.parse(x) for x in out.splitlines() if '*' in x]


needs_compiler = pytest.mark.skipif(not shutil.which('g++'), reason='no C++ compiler')
MOVE = sm.servo_line({j: sm.Servo(i) for i, j in enumerate(sm.JOINTS)},
                     {j: 5.0 * i for i, j in enumerate(sm.JOINTS)})


@needs_compiler
@pytest.mark.parametrize('wifi,imu', ((0, 0), (1, 0), (0, 1), (1, 1)))
def test_firmware(tmp_path, wifi, imu):
    text = (MOVE + sm.frame('S,3:9999') + sm.frame('S,99:1500') + 'S,1:1500*00\n' + 'x' * 400 + '\n'
            + sm.frame('P') + sm.frame('S,1:1300'))
    out, lines = run_firmware(tmp_path, text, wifi, imu)
    pulses = dict(tuple(map(int, x.split()[1:])) for x in out if x.startswith('PWM'))
    assert pulses == {0: 1500, 1: 1300, 2: 1611, 3: 1666, 4: 1722, 5: 1744, 6: 1833, 7: 1888}
    assert ['K', '3', '4'] in lines
    if imu:
        found = next(x for x in lines if x[0] == 'I')
        assert float(found[3]) == pytest.approx(9.807, abs=0.01)
        assert max(abs(float(v)) for v in found[4:]) < 1e-3


@needs_compiler
@pytest.mark.parametrize('devices,compass', ((7, '1'), (11, '2')))
def test_firmware_compass(tmp_path, devices, compass):
    """HMC5883L and its copy QMC5883L give the same field."""
    _, lines = run_firmware(tmp_path, '', devices=devices)
    assert ['H', '1', '1', compass] in lines
    assert [float(v) for v in next(x for x in lines if x[0] == 'M')[1:]] == [20.0, 10.0, -40.0]


@needs_compiler
def test_firmware_without_servo_board(tmp_path):
    """No PCA9685: the pulses come out of the ESP32's own pins. No sensors: it still works."""
    out, lines = run_firmware(tmp_path, MOVE + sm.frame('S,8:1500'), devices=0)
    duty = dict(tuple(map(int, x.split()[1:])) for x in out if x.startswith('PIN'))
    assert not [x for x in out if x.startswith('PWM')]
    assert [round(duty[p] * 20000 / 65536) for p in (13, 18, 19, 23, 25, 26, 27, 32)] == pytest.approx(
        [1500, 1555, 1611, 1666, 1722, 1744, 1833, 1888], abs=1)
    assert ['H', '0', '0', '0'] in lines and ['K', '1', '1'] in lines
