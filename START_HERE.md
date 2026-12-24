# ابدأ من هنا

الروبوت يمشي للكورة ويشوتها بالرجل اليسار داخل Gazebo.

**المطلوب:** Ubuntu 24.04 + ROS 2 Jazzy (على الجهاز نفسه أو في VirtualBox)، وإنترنت، ومساحة 15 قيقا تقريبًا.

## 1. حمّل المشروع
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/nerdyagamia/humanoid-football
```
المستودع خاص، لازم يكون لحسابك في GitHub صلاحية. لازم المسار ما يكون فيه مسافات ولا حروف عربية.

## 2. التثبيت (مرة وحدة، وياخذ وقت)
```bash
cd ~/ros2_ws/src/humanoid-football
bash setup.sh
```
يثبت الحزم الناقصة (لازم ROS 2 Jazzy يكون مثبت)، ويبني المشروع. بيطلب منك الباسورد.
انتظر لين يطلع `DONE`. إذا طلع `STOPPED` اقرأ السبب اللي جنبها.

## 3. التشغيل
```bash
bash run_sim.sh
```
المفروض يطلع بالترتيب:
1. `CONTROLLERS READY`
2. `standing: the match starts`
3. `walk`
4. `KICK number 1 done`

بعدها يلحق الكورة ويعيد. وقفه بـ Ctrl+C.

## لو صار شيء
| المشكلة | الحل |
|---|---|
| `Requesting list of world names` يتكرر | انتظر 3 دقايق، أول تشغيل بطيء |
| `Switch controller timed out` | عادي، يعيد المحاولة لحاله |
| بطيء مرة | صغر نافذة Gazebo وسكر البرامج الثانية. وفي VirtualBox زد عدد المعالجات |
| الروبوت ما ظهر أو علق | Ctrl+C وشغله مرة ثانية. لو تكرر أرسل ملف `match_log.txt` |

## ملفات ثانية
- `README.md`: شرح الحزم والـ topics.
- `docs/HARDWARE.md`: خطوات الروبوت الحقيقي (كاميرا و6 مواتير، بدون IMU وبدون معايرة).
  اسم الواي فاي والباسورد مو موجودين في المستودع: شغّل `bash flash.sh wifi` قبل ما تبرمج اللوحات. الشبكة لازم 2.4 GHz، والاسم يفرق فيه الحرف الكبير والصغير.
- `docs/REAL_ROBOT.md`: خطوات قديمة.
- `docs/diagrams/`: الرسومات.
