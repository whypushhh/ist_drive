# ist_gpio

`rdv_farmily/src/farmily_gpio`에서 GPIO 릴레이 부분을 가져온 ROS 2 Humble C++
패키지입니다. Raspberry Pi 5의 `pinctrl-rp1`과 Linux GPIO character device v2를
사용합니다. `src`, `include`, `config`, `launch`, `scripts` 구조를 유지합니다.

| 보드 커넥터 | 기존 Farmily 출력 | BCM GPIO | 구독 토픽 | 타입 |
|---|---|---|---|---|
| J24 / 노란불 | K1 / 부저 | 16 (J101 물리 36번) | `/ist_robotics/gpio/led_yellow` | `std_msgs/msg/Bool` |
| J25 / 초록불 | K2 / 브레이크 | 20 (J101 물리 38번) | `/ist_robotics/gpio/led_green` | `std_msgs/msg/Bool` |
| J26 / 모터 브레이크 | K3 / 인버터 RUN | 21 | `/ist_robotics/gpio/motor_brake` | `std_msgs/msg/Bool` |

J24/J25/J26은 보드 커넥터 이름입니다. 두 LED는 NO 접점이며 `true=ON(HIGH)`, `false=OFF(LOW)`입니다.
J26은 `motor_brake_active_high: false`이므로 **`true`는 제동(LOW), `false`는 해제(HIGH)**입니다.
기존 `led_1`/`led_2` 토픽과 파라미터 이름은 각각 `led_yellow`/`led_green`으로 변경했습니다.

- 단독 GPIO 실행은 수동 시험용으로 자동 해제와 노드 상태 감시가 없습니다.
- GPIO 노드 시작 시 **노란불 ON / 초록불 OFF / 브레이크 제동**, 정상 종료·예외 발생 시에도 이 상태를 시도합니다.
  SIGKILL·전원 단절 때는 소프트웨어 종료 동작을 보장할 수 없습니다.
- QoS는 reliable/volatile, depth=1입니다. 노드 재시작 시 과거 ON 명령을 재사용하지
  않습니다. 수동 명령은 timeout이 없고, 자동 상태 표시는 아래 health timeout을 적용합니다.
- GPIO 번호·극성은 `config/gpio_params.yaml`에서 관리합니다. LED는 GPIO16/20을
  중복 없이 사용하며 J26은 GPIO21만 허용합니다. 파라미터는 시작 시 읽으며 실행 중 변경은 거부합니다.
  설치본에 반영하려면 수정 후 재빌드하고 노드를 다시 실행합니다.

## 통합 실행 시 브레이크 제어

`drive.launch.py`에서 모터와 GPIO를 함께 실행하면 처음에 브레이크를 겁니다.
수신기·컨트롤러·모터의 정상 보고가 500ms 유지되고 모터의 `motor/brake` 요청이
`false`이면 처음 한 번만 자동 해제합니다. 모터 고장 기록이 없으면 강제 종료나 수동 제동 후
전체 launch를 다시 실행해도 정상 준비 시 자동 해제합니다. 모터를 끈 실행이나 현재 실행의
준비 중에 수동 제동을 요청한 경우에는 자동 해제하지 않습니다.

- 모터 알람, RS485 고장, 비정상 속도 명령, `cmd_vel` 시간 초과, 수신기 포트 단절,
  감시 중인 노드의 상태 보고 단절 시 `gpio/motor_brake=true`로 제동합니다.
  GPIO 노드는 통신 단절 시에도 자체 판단으로 J26을 LOW로 전환합니다.
- 오류 중 보낸 해제 명령은 버립니다. 운전 중 수신기 포트 단절이나 `cmd_vel` 시간 초과 등으로
  제동하면 같은 실행에서 복구 후 초록불이 켜져도 제동을 유지합니다.
  모터의 제동 요청까지 해제된 뒤 **새 `gpio/motor_brake=false`**가 필요합니다.
  전체 서보를 비활성화한 경우에도 다시 활성화 후 수동 해제합니다.
- `gpio/drive_allowed`는 J26에 해제 출력을 쓴 후에만 true가 되는 주행 허용 신호입니다.
  100ms마다 발행합니다. 모터는 false이거나 500ms 동안 수신이 없으면 주행 명령을
  차단하고 RS485 STOP을 시도합니다. 이 신호는 실제 접점이나 제동력 측정값이 아닙니다.
- **모터 고장 시에는 원인 점검 후 라즈베리파이 재부팅이 필요합니다.** 기동·운전 중 BL80R 알람을
  읽거나, RS485 연속 실패·정지 명령 실패·RPM 피드백 시간 초과·구동 불일치 등으로 고장을
  확정하면 모터 노드가 호스트의 `/run/lock/ist_gpio.lock`에 `F`를 기록합니다.
  초기 준비 대기, 일시적인 상태 보고 단절, 수동 제동이나 강제 종료만으로는 기록하지 않습니다.
  이전 버전의 일반 해제 표시 `0`과 `1`은 모터 고장으로 처리하지 않습니다.
- 기록이 있으면 통신이 복구되어도 노란불과 제동을 유지하고 단독 GPIO 실행에서도 수동 해제를 거부합니다.
  노드·컨테이너를 다시 시작해도 기록은 유지되고 모터 노드는 STOP만 시도한 뒤 시작을 거부합니다.
  호스트 재부팅으로 `/run/lock`이 초기화된 뒤에도 정상 준비 조건을 충족해야 해제합니다.
  `ist_drive_interfaces`, `ist_gpio`, `mobile_rs485`는 함께 빌드·배포합니다.
- `enable_gpio:=false` 또는 모터 단독 실행은 GPIO 주행 허용 신호를 기다리지 않습니다.
  조종기 OFF만으로는 오류 제동을 걸지 않습니다. 수동 입력은 0이 되고 자율주행은 계속됩니다.

## 부팅 → 준비 완료 → 오류 표시

여기서 launch 완료는 **필요한 노드와 장치 초기화가 정상으로 확인된 상태**입니다.
조종기 전원 OFF·SBUS 입력 없음·failsafe/frame-lost는 LED 오류 조건에서 제외합니다.
`Ctrl+C`로 launch를 종료하는 것은 준비 완료가 아니며 노란불로 돌아갑니다.

| 상태 | 노란불 | 초록불 |
|---|---|---|
| 펌웨어 부팅 설정 적용, Docker/ROS 시작 대기 | ON | OFF |
| ROS 초기화 중, 필요한 노드의 정상 보고 대기 | ON | OFF |
| 필요한 모든 노드가 정상이며 500ms 동안 안정적 | OFF | ON |
| 기존 오류 판단 발생 또는 health 보고 2초 단절 | ON | OFF |
| 정상 launch 종료 | ON으로 설정 시도 | OFF로 설정 시도 |

GPIO 노드는 다음 `std_msgs/msg/Bool` 상태를 감시합니다. 각 노드는 약 200ms마다
현재 상태를 보고하며, 아래 오류 판단 시 false를 보냅니다. 오류가 해소된 뒤에는
다시 500ms 안정 구간을 거쳐 초록불로 복귀합니다. 모터 고장 기록이 있으면
노드 상태와 관계없이 호스트 재부팅 전까지 노란불을 유지합니다.

| 상태 토픽 | true 조건 / false가 되는 조건 |
|---|---|
| `/ist_robotics/health/radiolink` | 수신기 노드 실행 + 시리얼 포트 열림. 포트 열기/읽기 실패·USB 단절은 false. 조종기 신호 유무는 영향 없음 |
| `/ist_robotics/health/controller` | 제어 루프가 실행 중이면 true. 조종기 heartbeat/속도 입력 유무는 LED 판단에 사용하지 않음 |
| `/ist_robotics/health/motor` | 초기화 완료 + 명령 유효 + 기존 알람/통신 고장 없음. 비정상 속도 입력·명령 timeout·알람·RS485 고장 시 false |

`drive.launch.py`의 `enable_motor` 기본값은 `true`입니다. `enable_motor:=false`로 실행하면
모터 보고를 기다리지 않습니다. 수신기/컨트롤러 노드는
항상 감시하지만 **조종기가 꺼져 있어도 포트와 노드가 정상이면 초록불**입니다.
수신기의 `Waiting for SBUS input ...`는 INFO 수준의 정상 대기 안내입니다.
반면 USB/시리얼 장치 자체가 없거나 접근 실패인 경우는 실제 장치 오류로 노란불입니다.
조종기 신호가 끊기면 선택한 모드를 유지합니다. `joy`에서는 `joy/heartbeat` 단절 시 0속도를
발행하고, `navigation`에서는 `move_base/cmd_vel`을 계속 사용합니다. 두 모드 모두
선택한 속도 입력이 300ms 동안 없으면 0속도를 발행합니다.
GPIO 쓰기 오류 시 노란불 ON / 초록불 OFF / 브레이크 제동을 시도한 뒤 실패 종료하며 launch가 재시도합니다.
GPIO 회로·권한·드라이버 자체 고장으로 출력을 쓸 수 없으면 물리적인 점등까지
보장할 수 없습니다. GPIO 프로세스가 멈추면 모터 쪽에서 주행 허용 신호 단절을 감지합니다.

`health_timeout_ms`와 `ready_settle_ms`는 `config/gpio_params.yaml`에서 조정합니다.
상태 감시는 주기적으로 수행하지만 GPIO 출력은 **상태가 바뀔 때만** 쓰며,
두 색은 하나의 GPIO 요청으로 함께 전환합니다. launch는 종료되지 않고 계속 실행됩니다.

추가된 `health/*`는 LED와 브레이크 판단용 Bool 토픽 3개입니다. 수신기·컨트롤러·모터 노드가
각자 약 200ms마다 발행하고, `ist_gpio_node`가 구독해 종합합니다. 별도의 health
패키지나 프로세스는 추가하지 않았습니다. `status_monitor.hpp`는 GPIO 노드 안에서
미수신·false·2초 단절·500ms 정상 유지 시간을 계산하는 보조 코드입니다.
`drive.launch.py`는 GPIO에 `automatic_status=true`와 모터 감시 여부를 전달합니다.
모터의 고장 정지/래치 조건과 주행 제어는 기존 판단을 유지합니다.

## Raspberry Pi 부팅 초기에 노란불 켜기 (한 번 설정)

systemd나 Docker가 시작되기 전 펌웨어에서 GPIO 출력을 정하도록 설정합니다.
라즈베리파이 **호스트**에서 기존 설정을 백업하고 파일을 엽니다.

```bash
sudo cp -a /boot/firmware/config.txt /boot/firmware/config.txt.before-ist-led
sudo nano /boot/firmware/config.txt
```

파일 맨 끝에 다음 블록을 **한 번만 추가**합니다. 설치된
`install/ist_gpio/share/ist_gpio/hardware/boot-led-config.txt`에도 같은 예제가 있습니다.
OS에서 `/boot/config.txt`를 실제 설정 파일로 쓰는 경우 그 파일에 적용합니다.

```ini
[pi5]
gpio=16=op,dh
gpio=20=op,dl
[all]
```

`op,dh`는 출력 HIGH(노란불 ON), `op,dl`은 출력 LOW(초록불 OFF)입니다.
이 설정은 매 부팅에 적용되며 별도 LED 데몬이나 반복 점등 서비스가 필요 없습니다.
기존 `ist-gpio-setup.service`는 그대로 GPIO 권한 준비에 사용합니다. ROS가 시작되면
노란불 상태를 유지하면서 J26을 제동(LOW)으로 초기화하고 준비 완료 후 초록불로 바꿉니다.
위 펌웨어 블록은 LED 두 개만 설정합니다. 노드 시작 전에도 J26을 제동 쪽으로 설정하려면
현재 배선 기준으로 같은 `[pi5]` 블록에 `gpio=21=op,dl`을 추가합니다.
`gpio-hog`나 GPIO16/20/21을 계속 점유하는 별도 `gpioset` 서비스는 함께 사용하지 않습니다.

설정과 새 설치본을 적용한 후 호스트를 재부팅하여 확인합니다.

```bash
sudo reboot
```

**전원이 들어오는 순간부터 0초 점등은 아닙니다.** 공식 문서상 펌웨어 설정 적용까지
수 초가 걸릴 수 있고, Device Tree의 다른 핀 설정이 이를 덮어쓸 수 있습니다.
GPIO16/20/21을 다른 overlay에 배정하지 않고 실물 부팅 과정에서 확인해야 합니다.
[Raspberry Pi GPIO 부팅 설정](https://www.raspberrypi.com/documentation/computers/config_txt.html#gpio)

노드 종료 시에는 노란불과 제동 출력을 쓴 뒤 GPIO 소유권을 반환합니다. 반환 후 출력 유지 동작은
커널/드라이버에 따라 달라지며, 코드에서 보장되는 구간은 GPIO 요청을 보유한 동안입니다.
[Linux GPIO 소유권 설명](https://www.kernel.org/doc/html/latest/userspace-api/gpio/gpio-v2-get-line-ioctl.html)

## 필수 패키지

**라즈베리파이 호스트**에서 설치합니다. 호스트의 서비스는 ROS 없이 실행됩니다.

```bash
sudo apt update
sudo apt install -y python3 util-linux udev passwd coreutils libc-bin sudo systemd
```

대부분 OS 기본 패키지이며 각각 Python GPIO 탐색, `flock`, `udevadm`,
`groupadd/usermod`, 파일 설치/권한, `getent`, `sudo`, `systemctl`을 제공합니다.
PWM을 제거했으므로 `device-tree-compiler`/`dtoverlay`와 I2C 설정은 필요 없습니다.
GPIO ioctl을 직접 사용하므로 `libgpiod-dev`, `pigpio`, `RPi.GPIO`, `lgpio`도
이 패키지의 필수 의존성이 아닙니다.

**빌드/ROS 실행 환경**은 기존 `ist_drive:humble` 이미지를 사용합니다. Dockerfile에
`linux-libc-dev`를 명시했습니다. ROS 2 Humble apt 저장소가 설정된 별도 Ubuntu
22.04 환경이라면 다음을 설치합니다.

```bash
sudo apt update
sudo apt install -y build-essential cmake linux-libc-dev python3-colcon-common-extensions \
  ros-humble-ament-cmake ros-humble-rclcpp ros-humble-rcl-interfaces \
  ros-humble-std-msgs ros-humble-ros2launch ros-humble-ros2topic
```

## 처음 설치하는 순서 (호스트 경로: /home/ist/ist_drive)

1. **로컬의 Raspberry Pi 호환 Linux/ROS 2 Humble 빌드 환경**에서 프로젝트를
   빌드합니다. 프로젝트 루트의 컨테이너 셸에서 실행합니다.

   ```bash
   colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
   ```

2. 빌드 결과 `install`을 라즈베리파이의 `/home/ist/ist_drive/install`에 복사합니다.
   대상과 CPU 아키텍처·ROS 버전·의존성이 맞는 빌드 결과를 사용합니다.
   실행용 `run.sh`, `entrypoint.sh`, `ros2_setting.sh`도 프로젝트 루트에 배치하고
   `ist_drive:humble` 이미지를 준비합니다. 라즈베리파이 호스트에는 위 호스트용 apt
   패키지를 설치합니다. `./run.sh release`는 자동 빌드 없이 설치본을 실행합니다.

3. **호스트 셸**에서 서비스 설치 스크립트를 실행합니다. 첨부된 Farmily 설치
   스크립트를 기반으로 경로·패키지·서비스 이름을 변경하고 PWM 의존성을 제거했습니다.

   ```bash
   cd /home/ist/ist_drive
   bash install/ist_gpio/lib/ist_gpio/install_gpio_service.sh ist
   ```

   기본 계정은 `ist`이므로 인자를 생략해도 됩니다. 필요한 경우 자동으로 sudo를
   요청합니다. `/etc/systemd/system/ist-gpio-setup.service`를 생성한 뒤
   `daemon-reload`, `enable`, `start`를 실행합니다. `active (exited)`가 정상입니다.
   이미 활성화된 서비스는 다시 시작하지 않습니다.

   소스 없이 **install 디렉터리만 복사**한 배포에서는 아래 설치본으로 실행합니다.
   CPU 아키텍처·ROS 버전·의존성이 맞는 빌드 결과를 사용합니다.

   ```bash
   bash /home/ist/ist_drive/install/ist_gpio/lib/ist_gpio/install_gpio_service.sh ist
   ```

   `--merge-install` 빌드에서는 `install/lib/ist_gpio/install_gpio_service.sh`입니다.
   스크립트가 두 설치 구조를 탐색하여 서비스의 경로를 결정합니다.

4. 처음 `gpio` 그룹이 생성/추가되었다면 호스트에서 다시 로그인하거나
   `newgrp gpio`를 실행합니다. **기존 컨테이너는 생성 당시 supplementary GID를
   유지하므로 중지·제거한 뒤 다시 생성**해야 합니다. 새 배포 컨테이너는 다음과
   같이 실행합니다. 복사한 `install`은 호스트에 남아 있습니다.

   ```bash
   cd /home/ist/ist_drive
   ./run.sh release
   ```

   이미 실행 중인 컨테이너를 교체할 때는 사용 중인 노드를 정상 종료한 뒤
   `docker stop <컨테이너명>`, `docker rm <컨테이너명>` 순서로 진행합니다.
   컨테이너명은 개발 `ist_drive_develop_humble`, 배포 `ist_drive_release_humble`입니다.
   `run.sh`는 `/dev`, `/run/lock` 및 호스트의 gpio GID를 전달합니다.

## 서비스 파일 내용과 부팅 순서

일반 colcon 설치의 파일 위치는 **`/etc/systemd/system/ist-gpio-setup.service`**이며
내용은 다음과 같습니다. 위 설치 스크립트를 사용하면 직접 만들 필요가 없습니다.

```ini
[Unit]
Description=Prepare IST Raspberry Pi GPIO permissions for J24/J25 relays
After=local-fs.target systemd-udev-trigger.service
Before=systemd-user-sessions.service
RequiresMountsFor="/home/ist/ist_drive/install/ist_gpio"

[Service]
Type=oneshot
RemainAfterExit=yes
User=root
Environment="PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
ExecStart=/bin/bash "/home/ist/ist_drive/install/ist_gpio/lib/ist_gpio/setup_gpio.sh" "ist"
TimeoutStartSec=60

[Install]
WantedBy=multi-user.target
```

직접 저장한 경우 다음을 실행합니다.

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now ist-gpio-setup.service
systemctl status ist-gpio-setup.service --no-pager
sudo journalctl -u ist-gpio-setup.service -b --no-pager
```

이 서비스는 매 부팅에 GPIO 장치·`/run/lock/ist_gpio.lock` 권한과 gpio 그룹을
준비하는 oneshot입니다. 릴레이를 조작하거나 ROS 노드를 실행하지 않습니다.
서비스가 사용하는 `install` 경로를 유지해야 합니다. 다른 gpio 프로그램이
GPIO16/20/21 중 하나라도 사용 중이면 ROS 노드는 시작을 거부합니다.
기존 서비스의 설명에 J24/J25만 적혀 있어도 칩 전체에 권한을 설정하므로 J26 추가 시
서비스 변경·재설치나 `config.txt` 수정은 필요 없습니다.

현재 release 컨테이너는 Docker의 `unless-stopped` 정책으로 재부팅 후 다시
시작합니다. GPIO 준비가 Docker보다 먼저 끝나도록 **호스트**에서 다음을 실행합니다.
이는 Docker 전체의 시작을 GPIO 준비 성공에 종속시킵니다.

```bash
bash /home/ist/ist_drive/src/ist_gpio/scripts/install_gpio_service.sh ist docker.service
```

`/etc/systemd/system/docker.service.d/50-ist-gpio.conf`에 다음을 생성합니다.
이미 실행 중인 Docker/ROS를 재시작하지 않으며 다음 부팅의 순서에 적용됩니다.
별도 ROS systemd 서비스가 있다면 `docker.service` 대신 그 이름을 전달합니다.

```ini
[Unit]
Requires=ist-gpio-setup.service
After=ist-gpio-setup.service
```

## 실행과 토픽 시험

GPIO 서비스 준비 후 **컨테이너 셸**에서 단독 실행합니다.

```bash
source /opt/ros/humble/setup.bash
source /home/ist/ist_drive/install/local_setup.bash
ros2 launch ist_gpio gpio_launch.py
```

통합 `ros2 launch ist_drive_bringup drive.launch.py`와 `./run.sh release`는 기본으로
GPIO 노드도 **자동 상태 표시 모드**로 실행합니다. GPIO를 끄려면 개발 셸에서
`ros2 launch ist_drive_bringup drive.launch.py enable_gpio:=false`로 실행합니다.
모터도 함께 끄려면 `enable_motor:=false`를 추가합니다.
`./run.sh develop`은 셸만 열며 자동 빌드·launch를 실행하지 않습니다. 통합 실행 중에는 단독 GPIO 노드를
중복 실행하지 않습니다. 서비스 준비가 끝나지 않으면 GPIO 노드가 오류를 내고
launch가 2초 후 재시도합니다.

다른 컨테이너 셸에서 J26을 제어합니다. 다음은 제동 명령입니다.

```bash
ros2 topic pub --once /ist_robotics/gpio/motor_brake std_msgs/msg/Bool '{data: true}'
```

모터 고장 기록이 없고 다른 오류가 해소된 경우에만 주행 입력을 중립에 두고 아래 명령으로 수동 해제합니다.

```bash
ros2 topic pub --once /ist_robotics/gpio/motor_brake std_msgs/msg/Bool '{data: false}'
```

아래 LED 명령은 **단독 GPIO 실행(수동 모드)**에서 사용합니다.
통합 실행 중에는 수동 LED 명령을 무시합니다.

```bash
ros2 topic pub --once /ist_robotics/gpio/led_yellow std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /ist_robotics/gpio/led_yellow std_msgs/msg/Bool '{data: false}'
ros2 topic pub --once /ist_robotics/gpio/led_green std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /ist_robotics/gpio/led_green std_msgs/msg/Bool '{data: false}'
```

launch의 `namespace` 기본값은 `ist_robotics`이고 토픽은 상대 이름 `gpio/led_yellow`,
`gpio/led_green`, `gpio/motor_brake`입니다. namespace를 변경하면 세 토픽도 함께 이동합니다.
`ros2 run ist_gpio ist_gpio_node`의 기본 namespace도 `/ist_robotics`입니다.

실물 접점·배선·라즈베리파이 부팅 동작은 대상 장치에서 별도로 확인합니다.
