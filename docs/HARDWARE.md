# Running the real robot (camera + 6 servos, no IMU)

```
ESP32-CAM --USB cable--> laptop: finds the ball, decides --USB cable--> servo ESP32 --> PCA9685 --> servos
```
The upright position, directions and limits of the servos come from the TREKA sketch and are in
`src/humanoid_hardware/config/servos.yaml`. There is nothing to calibrate.

## Wiring of the servo board
| ESP32 | PCA9685 |
|---|---|
| 3V3 | VCC (not V+) |
| GND | GND (also the minus of the servo supply) |
| GPIO 21 | SDA |
| GPIO 22 | SCL |

PCA9685 channels: 0 left ankle, 1 right ankle, 2 left knee, 3 right knee, 4 left hip, 5 right hip.

## 1. Put the programs on the boards (one board plugged in at a time)
Wi-Fi names and passwords are not in the repo. In a fresh clone run `bash flash.sh wifi` first.
It asks for the name and password and saves them on this laptop only, for both boards. The network
must be 2.4 GHz, the same one the laptop is on, and the name is case-sensitive.
```bash
cd ~/ros2_ws/src/humanoid-football
bash flash.sh wifi                       # fresh clone, or a new network
sg dialout -c "bash flash.sh camera"     # only the ESP32-CAM plugged in
sg dialout -c "bash flash.sh servos"     # only the servo ESP32 plugged in; the robot goes limp
```
After changing the Wi-Fi, flash the camera again. Wi-Fi is only the camera's backup for when its cable is out.

## 2. Start (both boards plugged in, hold the robot)
```bash
sg dialout -c "bash run_robot.sh"
```

## 3. Once: the camera's angle
Middle of the ball 20 cm straight in front of the toes, robot upright, both on the same surface.
Press `t`. The window then shows about 0.27 m, because it counts from the ankles.
The camera sees the floor up to about 45 cm ahead of the ankles, so start the ball nearer than that.

## Keys
`e` servos on, `o` servos off (limp), `k` one kick, `t` ball is 20 cm from the toes, `1` V5 walk, `2` left leg first, `3` right leg first, `4` `5` turn left / right, `s` play (walks!),
`SPACE` stop, `q` quit.

## If it does not work
| What you see | Do this |
|---|---|
| `NO CAMERA PICTURE` | camera cable in the laptop? flash the camera again |
| `servo ESP32 not found` | a cable that carries data? servo board flashed with `flash.sh servos`? |
| `the ESP32 restarted` | the servo supply sags when the servos move |
| wrong things ringed as the ball | take round white or orange things (crumpled tissue) off the floor |
| distance wrong | do step 3 again |
| picture upside down | `camera_rotate: 180` in `src/humanoid_hardware/config/robot.yaml` |
| walk | `src/humanoid_kinematics/config/motion_real.yaml`: the robot's real sizes and the walk's lean |

With an MPU6050 later (same SDA and SCL): `bash run_robot.sh imu:=true`, press `l` once, robot upright.
