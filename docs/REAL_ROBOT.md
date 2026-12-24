> **الخطوات الجديدة والمحدثة في [HARDWARE.md](HARDWARE.md).** هذا الملف قديم.
> الروبوت الحالي: كاميرا و6 مواتير، بدون IMU وبدون معايرة. فيديو الكاميرا يجي من كيبل USB، والواي فاي احتياط.

# خطوات تشغيل الروبوت الحقيقي

سوّها بالترتيب، ولا تنتقل لخطوة قبل ما تنجح اللي قبلها.

## 1. تجهيز اللابتوب (مرة وحدة)
```bash
sudo apt install python3-serial ros-jazzy-imu-filter-madgwick
sudo usermod -aG dialout $USER        # بعدها أعد تشغيل الجهاز الوهمي
```
في VirtualBox: Devices > USB > اختر الـ ESP32. وللكاميرا: Settings > Network > Bridged Adapter.

## 2. كود الـ ESP32 (Arduino IDE)
1. ثبّت مكتبة **Adafruit PWM Servo Driver Library**.
2. افتح `src/humanoid-football/src/humanoid_hardware/firmware/humanoid_servos/humanoid_servos.ino`.
3. اللوحة: ESP32 Dev Module، ثم Upload. اقفل Serial Monitor بعدها.

## 3. التوصيل
| من | إلى |
|---|---|
| ESP32 3V3 | PCA9685 VCC |
| ESP32 GND | PCA9685 GND |
| GPIO21 | SDA |
| GPIO22 | SCL |
| منظم 6V (10A أو أكثر) | V+ و GND في مربع البراغي |

القنوات: كاحل يسار 0، كاحل يمين 1، ركبة يسار 2، ركبة يمين 3، ورك يسار 4، ورك يمين 5. مواتير الكتف مو مركبة.

## 4. المعايرة (ما تحتاجها، القيم جاهزة في `servos.yaml`)
فقط لو غيّرت موتور أو تركيبه، والروبوت معلّق والرجلين بالهوا:
```bash
cd ~/ros2_ws && source install/setup.bash
ros2 run humanoid_hardware calibrate
```

## 5. المواتير بدون لعب (الروبوت معلّق)
ترمنال 1:
```bash
ros2 launch humanoid_hardware robot.launch.py fixed_base:=true
```
ترمنال 2:
```bash
ros2 service call /servos/enable std_srvs/srv/SetBool "{data: true}"
ros2 action send_goal /execute_motion humanoid_interfaces/action/ExecuteMotion "{motion: kick, foot: left, target: {point: {x: 0.105, y: 0.038, z: 0.02}}}"
```
**للإطفاء بأي وقت** (المواتير ترتخي، فامسك الروبوت):
```bash
ros2 service call /servos/enable std_srvs/srv/SetBool "{data: false}"
```

## 6. على الأرض (ممسوك بخيط من فوق)
شغّل ترمنال 1 بدون `fixed_base:=true`، وفعّل المواتير، ثم جرّب بالترتيب:
```bash
ros2 action send_goal /execute_motion humanoid_interfaces/action/ExecuteMotion "{motion: walk, distance: 0.05}"
ros2 action send_goal /execute_motion humanoid_interfaces/action/ExecuteMotion "{motion: turn, angle: 0.17}"
```

## 7. الكاميرا لحالها
في نسخة جديدة من المشروع شغّل `bash flash.sh wifi` أول، ثم `bash flash.sh camera`، وخلّ كيبل الكاميرا في اللابتوب.
```bash
ros2 launch humanoid_behavior camera_real.launch.py
```
الصورة تنحفظ في `camera_view.jpg`. هذا الاختبار يلقى الكورة باللون (اللعب الكامل يستخدم موديل YOLO بدل اللون). لو ما لقاها، اضبط اللون عن طريق الواي فاي:
```bash
ros2 run humanoid_behavior pick_colours --source http://robotcam.local:81/stream
```
اضغط على الكورة كم مرة، ثم حرف s، وانسخ السطر في `src/humanoid-football/src/humanoid_behavior/config/vision_real.yaml`.

## 8. اللعب كامل
```bash
ros2 launch humanoid_hardware robot.launch.py
ros2 service call /servos/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /behavior/enable std_srvs/srv/SetBool "{data: true}"
```
