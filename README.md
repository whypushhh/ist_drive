# ist_drive

로컬에서 빌드한 `install`을 라즈베리파이의 `/home/ist/ist_drive/install`에 복사하여 실행합니다. 실행 환경에는 `ist_drive:humble` 이미지가 필요합니다. 이미지 준비용 스크립트는 `./build.sh`이며, `run.sh`는 이미지나 ROS 패키지를 자동 빌드하지 않습니다. 두 실행 방식 모두 호스트의 프로젝트를 컨테이너의 `/home/ist/ist_drive`에 연결합니다.

`src`·`build`·`install`·`log`는 호스트와 컨테이너에서 같은 디렉터리를 공유합니다. `run.sh`는 호스트 시간대도 전달하므로 한국 시간인 호스트에서는 컨테이너도 KST로 표시합니다. Linux에서는 `/etc/localtime`과 존재하는 `/etc/timezone`을 읽기 전용으로 연결합니다. 기존 컨테이너에는 생성 시의 환경·마운트가 남으므로 새 실행 설정은 컨테이너를 다시 만들 때 적용됩니다.

기본 빌드는 `--symlink-install` 없이 실제 파일을 설치합니다. 같은 CPU 아키텍처·호환되는 Linux/ROS 2 Humble 및 의존성이 갖춰진 실행 환경에는 `install`만 복사할 수 있습니다. 실행할 때 `/opt/ros/humble/setup.bash`와 복사한 `install/local_setup.bash`를 순서대로 source합니다. YAML·launch 파일을 수정한 경우에도 다시 빌드해야 설치본에 반영됩니다.

기존 `--symlink-install` 산출물에는 `src`·`build`를 가리키는 링크가 남을 수 있습니다. 일반 설치로 처음 전환할 때는 실행 중인 노드를 종료하고 기존 `build`·`install`을 백업한 뒤 새로 빌드합니다. `AMENT_CMAKE_SYMLINK_INSTALL=OFF`만으로 기존 설치 링크가 모두 제거되는 것은 아닙니다.

| 호스트 명령 | 컨테이너 동작 |
|---|---|
| `./run.sh develop` | `ist_drive_develop_humble` 컨테이너의 대화형 Bash 셸을 엽니다. 자동 빌드·launch 없이 필요한 시점에 직접 실행합니다. |
| `./run.sh release` | `ist_drive_release_humble` 컨테이너를 백그라운드로 시작하여 전달받은 `install`에서 수신기·모드 제어·GPIO 릴레이·RS485 모터 노드를 실행합니다. 자동 빌드 없이 launch만 수행하며 재시작 정책은 `unless-stopped`입니다. |

인자를 생략한 `./run.sh`는 브랜치와 관계없이 `develop`입니다. 자동 launch는
`./run.sh release`로 실행할 때만 수행합니다. Farmily와 같이 `BUILD_TYPE`을
컨테이너에 전달하며, `entrypoint.sh`도 `release`일 때만 준비된 `install`을 불러와
launch합니다. 자동 빌드는 어느 모드에서도 수행하지 않습니다.
`install/local_setup.bash`가 없으면 복사 안내와 함께 종료하며 빌드를 시도하지 않습니다.
개발 모드는 `/bin/bash`를 entrypoint로 지정합니다. 기존 `joy-test`, `drive` 별칭은
사용하지 않습니다. 현재 `release`는 `drive.launch.py`의 기본값으로 실행하며
`ENABLE_MOTOR`, `ENABLE_GPIO`, `SBUS_PORT`, `MOTOR_PORT` 환경 변수를 launch 인자로 전달하지 않습니다.
수신기와 컨트롤러만 실행하려면 개발 셸에서
`ros2 launch ist_drive_bringup drive.launch.py enable_motor:=false enable_gpio:=false`를 사용합니다.

배포 로그는 `docker logs -f ist_drive_release_humble`, 개발 셸 추가 접속은
`docker exec -it ist_drive_develop_humble bash`, 배포 셸 접속은
`docker exec -it ist_drive_release_humble bash`입니다. 종료된 컨테이너는 개발 모드에서
`docker start -ai ist_drive_develop_humble`, 배포 모드에서
`docker start ist_drive_release_humble`로 다시 시작합니다.

이전 이름인 `ist_drive` 컨테이너는 자동으로 변경·중지되지 않습니다. 기존 컨테이너가
실행 중이라면 `docker stop ist_drive` 후 새 모드로 시작합니다. 개발 작업으로 전환할
때 배포 노드도 멈추려면 먼저 `docker stop ist_drive_release_humble`을 실행합니다.

### RadioLink 수신기 단독 테스트

`./run.sh develop`으로 연 컨테이너 셸에서 수신기 패키지만 빌드하고 실행합니다. 호스트에서 수신기에 `/dev/ttyJoy` udev 이름을 지정했다면 아래 명령을 그대로 사용합니다.

```bash
colcon build --packages-up-to radiolink_joy --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
source install/local_setup.bash
ros2 launch radiolink_joy radiolink_joy.launch.py sbus_port:=/dev/ttyJoy
```

`sbus_port`를 생략하면 `src/radiolink_joy/config/radiolink.yaml`의 포트(기본 `/dev/ttyUSB0`)를 사용합니다. 다른 터미널에서 `docker exec -it ist_drive_develop_humble bash`로 접속한 다음 `ros2 topic echo /ist_robotics/joy/channels`로 8개 채널 값을 확인합니다.

### 통합 실행

개발 셸에서 전체를 빌드한 뒤 수신기·모드 컨트롤러·GPIO 릴레이·모터를 함께 실행합니다.
GPIO는 먼저 아래 호스트 서비스를 설치해야 합니다. GPIO 없이 실행하려면
`enable_gpio:=false`를 추가합니다.

```bash
colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
source install/local_setup.bash
ros2 launch ist_drive_bringup drive.launch.py sbus_port:=/dev/ttyJoy
```

모터 없이 실행할 때는 `enable_motor:=false`를 추가합니다. 모드 컨트롤러 설정은 `src/ist_drive_controller/config/controller.yaml`, 모터 설정은 `src/mobile_rs485/config/motor.yaml`에서 관리합니다.

### J24/J25/J26 GPIO 릴레이

J26(GPIO21, 기존 K3 인버터)은 `/ist_robotics/gpio/motor_brake`로 제어합니다.
`motor_brake_active_high: false` 기준으로 **`true`는 제동(LOW), `false`는 해제(HIGH)**입니다.
GPIO 노드 시작·정상 종료 시 제동합니다. 통합 실행에서 수신기·컨트롤러·모터가 500ms 동안
정상이고 모터가 해제를 허용하면 처음 한 번 자동 해제합니다. 강제 종료나 수동 제동 후
다시 전체 launch를 실행해도 같은 조건을 적용합니다. 현재 실행의 준비 중에 새로 보낸 제동 명령은 유지합니다.
**BL80R 알람이나 확정된 모터 통신·구동 고장이 기록되면 호스트 재부팅 전까지 자동·수동 해제를 모두 차단합니다.**
기존 GPIO 서비스를 그대로 사용하며 `ist_drive_interfaces`, `ist_gpio`, `mobile_rs485`를 함께 업데이트합니다.

J24(GPIO16, 기존 K1/부저)와 J25(GPIO20, 기존 K2/브레이크)는 LED용입니다.
`/ist_robotics/gpio/led_yellow`, `/ist_robotics/gpio/led_green`에
`std_msgs/msg/Bool`을 보내며 `true=ON`, `false=OFF`입니다. 단독 GPIO launch에서는
수동 제어하고, 통합 `drive.launch.py`에서는 부팅/준비 중 노란불, 전체 준비 완료 시
초록불, 기존 오류 판단 또는 노드 상태 보고 단절 시 노란불로 자동 표시합니다.
시작·정상 종료 시에는 노란불 ON / 초록불 OFF입니다. 모터의 `motor/brake` 요청은 J26 제동에 사용합니다.
자동 표시에서는 수신기·컨트롤러와 활성화한 모터의 정상 보고를 기다리며 수동 LED 명령만 무시합니다.
조종기 OFF·SBUS 신호 없음·failsafe는 LED 오류 조건에서 제외합니다. 수신기 포트와
노드가 정상이면 초록불입니다. 조종기 신호가 끊겨도 선택한 모드는 유지하며 수동 입력만 0으로 바꿉니다.
부팅 초기 노란불은 `/boot/firmware/config.txt`에 GPIO16 HIGH/GPIO20 LOW를 한 번 설정합니다.
정확한 설정 내용과 GPIO 출력 유지 조건은 아래 설치 안내를 참고합니다.

빌드 후 라즈베리파이 **호스트**에서
`bash /home/ist/ist_drive/src/ist_gpio/scripts/install_gpio_service.sh ist`를 실행합니다.
서비스 파일은 `/etc/systemd/system/ist-gpio-setup.service`에 생성되며,
`active (exited)`가 정상입니다. GPIO 그룹을 처음 추가한 뒤에는 컨테이너를 다시
생성해야 합니다. apt 의존성, 서비스 전체 내용, Docker 부팅 순서와 토픽 시험은
[ist_gpio 설치 안내](src/ist_gpio/README.md)를 참고합니다.

### RadioLink 발행과 수신 감시

모드는 기존과 동일하게 SWB 위=`joy`, 가운데=`stop`, 아래=`navigation`입니다. `rest_api` 모드는 사용하지 않습니다. SWA는 별도의 `std_msgs/Bool` 토픽 `joy/swa`로 발행하며, 현재 이 저장소에는 이를 받아 장치를 제어하는 구독자는 없습니다.

`joy/requested_mode`와 `joy/swa`는 최초 상태와 값이 바뀔 때만 발행합니다. 두 토픽은 reliable/transient-local(depth=1)이므로, 늦게 접속한 구독자는 transient-local QoS로 현재 상태를 받을 수 있습니다.

조이스틱 launch 터미널에는 최초 상태와 변경 시 `Requested mode: joy -> stop`, `SWA: false -> true` 형식의 INFO 로그가 표시됩니다. 최초 상태의 이전 값은 `(initial)`로 표시하며, 같은 값이 계속 수신되면 로그를 반복하지 않습니다. 컨트롤러의 `mode` 토픽과 `Drive mode` 로그는 선택한 모드를 나타냅니다.

```bash
ros2 topic echo /ist_robotics/joy/requested_mode --qos-durability transient_local
ros2 topic echo /ist_robotics/mode --qos-durability transient_local
ros2 topic echo /ist_robotics/joy/swa --qos-durability transient_local
```

처음 통합 실행하면 `stop`으로 시작합니다. SWB로 `navigation`을 선택하고 `/ist_robotics/mode`에서 확인한 뒤 조종기를 꺼도 자율주행을 계속합니다. 정지하려면 SWB를 가운데로 옮겨 `stop`을 선택합니다. 신호 유실 표시 없이 정상 프레임으로 들어온 SWB 값은 실제 스위치 입력으로 처리합니다. 수신기 USB 분리는 기존처럼 장치 오류로 처리하여 `stop`을 요청하고 통합 실행에서 제동합니다.

| 선택 모드 | 최종 `/ist_robotics/cmd_vel` 입력 | 조종기 신호 단절 시 |
|---|---|---|
| `joy` | `/ist_robotics/joy/cmd_vel` | 모드 유지, 속도 0. 재연결 후 새 스틱 입력 필요 |
| `stop` | 속도 0 | 계속 정지 |
| `navigation` | `/ist_robotics/move_base/cmd_vel` | 모드 유지, 새 내비게이션 명령을 계속 사용 |

수신기는 SBUS 프레임이 `signal_timeout_ms`(기본 250ms) 동안 없거나 failsafe/frame-lost를 감지하면 수동 속도만 0으로, SWA를 `false`로 바꾸고 마지막 SWB 선택을 유지합니다. 정상 프레임에서만 `joy/heartbeat`를 갱신합니다. 컨트롤러는 `joy`에서만 `radio_timeout_ms`(기본 250ms)를 검사합니다. 두 주행 모드 모두 선택한 속도 입력이 `command_timeout_ms`(기본 300ms) 동안 없으면 모드를 유지한 채 0속도를 발행합니다. 이 동작을 적용할 때는 `radiolink_joy`와 `ist_drive_controller`를 함께 업데이트합니다.

수동 주행에서 VRB는 스틱을 끝까지 밀었을 때의 속도를 정합니다. `radiolink.yaml`의 `min_linear_mps`~`max_linear_mps`(0.05~1.4 m/s)와 `min_angular_radps`~`max_angular_radps`(0.07~3.5 rad/s) 사이에서 조절합니다. **VRB를 최소로 돌려도 주행할 수 있습니다.** 정지하려면 두 스틱을 중립으로 놓거나 SWB를 가운데로 옮깁니다.

`endpoint_margin`(기본 0.05)은 VRB 양 끝 5%와 스틱 각 방향 끝 5%를 끝 위치로 처리합니다. 스틱 중립 영역(`deadzone`, 기본 5%)에서는 속도가 0이고, 그 밖에서는 스틱을 민 만큼 비례합니다. 따라서 부분 입력은 VRB 최솟값보다 낮을 수 있습니다. `navigation`에서는 VRB와 무관하게 입력 속도를 그대로 전달합니다.

이 구성은 상태 토픽의 반복 발행을 줄이면서, 스틱을 같은 위치에 유지할 때도 속도 입력의 유효 시간을 갱신합니다. 수신기는 5ms마다 읽고 같은 읽기에 여러 프레임이 있으면 최신 값으로 합칩니다. 모터로 가는 최종 `cmd_vel`은 컨트롤러에서 50Hz로 발행합니다(모드 전환 시 0속도 즉시 발행 포함). 따라서 수신기에 별도 고정 주기 재발행 타이머를 추가하지 않습니다. 속도 명령은 volatile/depth=1로 새 구독자에게 이전 명령을 재전달하지 않습니다. SWA를 장치 제어에 연결할 때는 저장된 Bool만으로 작동하지 말고 heartbeat 타임아웃도 검사해야 수신기 프로세스 종료를 감지할 수 있습니다.

### BL80R 적용과 Farmily 제어 방식

조이스틱 수신기와 모드 컨트롤러는 목표 속도를 그대로 전달합니다. 스틱을 한 번에 전진 끝에서 후진 끝으로 옮기면 VRB 100%에서 `joy/cmd_vel`과 `cmd_vel`이 +1.4에서 −1.4m/s로 바로 바뀔 수 있습니다. **수동·자율주행 모두 `mobile_rs485` 한 곳에서 가감속을 적용합니다.**

`linear.x ± angular.z × 윤거 / 2`로 좌우 바퀴 속도를 구합니다. 현재 반지름 0.1778m, 감속비 40, 최고 3000RPM에서 바퀴 속도 상한은 약 1.396m/s입니다. 바퀴의 접선 속도(m/s)로 S커브를 계산한 다음 모터축 RPM으로 변환합니다.

**회전 우선 비율**은 수동·자율주행 모두 바퀴 속도 상한을 넘을 때만 적용합니다. `motor.yaml`의 `turn_priority`를 0.0으로 두거나 생략하면 기존처럼 좌우 속도를 같은 비율로 줄여 회전 반경을 유지합니다. 1.0이면 가능한 회전 속도를 먼저 확보하고 남는 만큼만 전후진합니다. 현재 값 0.21은 두 방식의 전후진 속도 차이 중 21%를 추가로 감속해 회전에 사용합니다.

예를 들어 `linear.x=1.4`, `angular.z=3.5`에서 안쪽 최소 RPM 보정을 끄면 바깥쪽 모터는 3000RPM을 유지하고 안쪽 모터 목표는 기존 +179RPM에서 약 −350RPM으로 바뀝니다. 미끄러짐이 없다고 가정한 차체 중심 회전 반경은 40cm에서 약 28cm로 줄어듭니다. 자율주행에서도 상한을 넘는 명령은 요청한 경로보다 좁게 돌 수 있습니다.

각 바퀴의 모터축 목표 속도 절댓값이 `min_motor_rpm`(기본 50) 미만이면 정지 목표로 처리합니다. 감속 계산값도 이 기준 미만이 되면 해당 드라이버에 STOP을 보냅니다.

전체 일반 정지 시에는 가장 빠른 모터의 **명령 속도**를 기준으로 200RPM부터 감속 한도를 0.25m/s²로 낮춥니다. 높은 속도에서 이 구간을 건너뛰지 않도록 S커브가 200RPM에 이르기 전부터 감속도를 줄입니다. 최저 속도를 유지하거나 실측 RPM을 기다리지 않습니다. 주행 중 속도 변경과 방향 반전에는 이 보정을 적용하지 않습니다.

**안쪽 최소 RPM 보정**은 회전 우선 비율을 적용한 뒤 수동(`joy`)과 자율주행(`navigation`)에 동일하게 적용합니다. `turn_min_rpm_enabled: true`이면 전후진 회전 중 안쪽 바퀴가 멈추거나 역회전하거나 `turn_min_rpm`(기본 50)보다 느릴 때 진행 방향으로 최소 RPM을 명령합니다. 안쪽 속도는 바깥쪽 속도를 넘지 않으며, 양쪽 모두 `min_motor_rpm` 미만이면 정지합니다.

보정을 켜면 작은 전진·후진 입력에도 제자리 회전에서 원호 주행으로 바뀝니다. 현재 설정인 `false`에서는 안쪽 정지와 역회전을 허용합니다. 두 설정 모두 제자리 회전, 직진, 전체 정지와 안전 제동은 그대로 유지합니다.

`min_motor_rpm`, `turn_min_rpm_enabled`, `turn_min_rpm`은 시작 시 `motor.yaml`에서 읽습니다. `min_motor_rpm`의 설정 범위는 정수 1~50입니다. **1~49RPM은 BL80R 매뉴얼 범위 밖의 시험값**입니다. 이 구간은 속도를 쓴 후 0x0001을 다시 읽습니다. 응답이 없거나 값이 다르면 전체 고장 정지를 요청합니다. 설정값이 일치해도 실제 회전은 보장되지 않습니다.

#### 가감속 설정

통합 실행과 모터 launch는 `src/mobile_rs485/config/motor.yaml`의 설치본을 읽습니다. 설정을 변경하면 다시 빌드하고 노드를 재시작해야 합니다.

| 설정 | 현재 값 | 적용 대상 |
|---|---:|---|
| `profile_accel_mps2` | 4.5 m/s² | 출발 및 반전 후 가속 |
| `profile_decel_mps2` | 5.0 m/s² | 같은 방향으로 주행 중 감속 |
| `profile_reverse_decel_mps2` | 6.0 m/s² | 반대 방향을 요청한 바퀴의 감속 |
| `profile_stop_decel_mps2` | 5.0 m/s² | 스틱 중립 등 모든 구동 대상의 목표 속도 절댓값이 `min_motor_rpm` 미만인 일반 정지 |
| `profile_stop_approach_rpm` | 200 RPM | 일반 정지 시 가장 빠른 모터의 저속 진입 기준. 0 또는 생략 시 기존 동작 |
| `profile_stop_approach_decel_mps2` | 0.25 m/s² | 일반 정지 저속 구간의 감속 한도. 작은 양수일수록 천천히 감속 |
| `profile_jerk_mps3` | 30.0 m/s³ | 가속도의 초당 변화 한도. 낮출수록 시작과 끝이 부드러워지고 응답은 느려집니다. |
| `accel_time_ms` / `decel_time_ms` | 200 / 1000 ms | BL80R 내부의 정지 ↔ 정격 속도 기준 시간. 두 노브가 0일 때 통신 설정을 사용합니다. |

저속 감속을 켤 때는 `min_motor_rpm`보다 크고 `max_motor_rpm` 이하인 정수로 진입 기준을 지정합니다. 저속 감속 한도는 양수이며 전체 정지 감속 한도도 함께 적용됩니다. 이전 가속도와 통신 주기에 따라 저속 명령 횟수가 달라집니다.

스틱 중립, 모드 정지, 상위 컨트롤러가 신호 단절 시 발행하는 0속도 명령에 모두 저속 감속이 적용됩니다. 정지 시간과 거리가 늘어날 수 있으므로 저속부터 정지 거리를 확인하세요.

직진 시 표의 가감속은 차체의 목표 가감속과 같습니다. 회전 시에는 좌우 바퀴에 공통으로 적용 가능한 변화율을 사용합니다. 이전 가속도를 기억하고 목표에 가까워지면 가속도를 줄입니다. 예를 들어 20ms 동안 가속도 변화 한도는 0.6m/s²입니다. 실제 경과 시간을 사용하되 한 번에 최대 100ms만 반영합니다. 피드백은 제어 명령과 별도로 구동 상태와 고장 감시에 사용합니다.

**방향 반전** 시 S커브로 감속한 뒤 `min_motor_rpm` 속도 명령의 응답을 확인하고 방향을 바꿉니다. 한 주기에 계산값이 0을 지나도 이 순서를 지킵니다. 반전 중 실측 RPM을 기다리지 않으므로 명령과 실제 축 속도에는 차이가 있을 수 있습니다. 워치독·고장·외부 제동·서보 비활성화는 프로파일을 건너뛰고 STOP을 요청합니다.

기존 `profile_*_rpm_s` 설정은 바퀴 반지름으로 한 번 환산합니다. 같은 항목에 구·신 단위를 함께 지정하면 시작을 거부합니다. 주행 가속과 주행 감속을 모두 0으로 지정하면 주행 중 소프트웨어 가감속을 생략하며 일반 정지 감속은 유지합니다. YAML 없이 직접 실행하면 감속비 20, 반지름 0.1015m, 윤거 0.83m, 드라이버 가감속 50/50ms, 주행 가속 1.33m/s², 일반 정지 감속 1.59m/s²를 사용합니다. 주행 감속은 생략 시 주행 가속을, 반전 감속은 생략 시 주행 감속을 따릅니다.

#### BL80R 통신과 차체별 차이

상대 토픽과 J26 주행 허용 신호를 사용합니다. Farmily의 MCU heartbeat와 메카넘 횡이동은 사용하지 않습니다. 하위 통신은 **BL80R English user manual.pdf** 2~8쪽 기준이며 BL40R에 연결하면 안 됩니다.

| 항목 | BL80R 적용 |
|---|---|
| 통신 | Modbus RTU 8N1, CRC low byte first, 03/06 기능. 운전 기본 19200bps, 출고 9600bps, 코드 지원 9600/19200 |
| 주소 | SW1~SW3 DIP로 1~7 설정. down=1, SW1이 최하위 비트. 0은 방송 주소라 운전에 사용하지 않음 |
| 운전/정지 | 0x0000: 0=정회전, 1=역회전, 2=정지. **3은 알람 해제이므로 전송하지 않음** |
| 정지 모드 | 0x0005=1(브레이크 정지)로 초기화하고 읽어 확인. 매뉴얼 읽기/쓰기 표에서 값 0의 설명이 달라 사용하지 않음 |
| 속도 | 0x0001, 문서 범위 50~최고 RPM. SPEED=0은 쓰지 않음 |
| 최고속도 | 0x000F를 매뉴얼 출고값인 3000 motor RPM으로 설정·읽기 검증. 노드/YAML 기본값 모두 3000이며 실제 모터 정격도 확인 필요 |
| 반전 | 0x0014=1(즉시 반전). 반전하는 바퀴만 SPEED=`min_motor_rpm` → DIR 순서로 전환 |
| 저속 차이 | 매뉴얼 1쪽의 적용 속도 최소값은 100RPM이며 50RPM 명령에서 실제 회전 여부는 모터와 부하에 따라 달라짐 |
| 피드백 | 0x0009. 0x0015=10(감속비 1.0)으로 설정하여 모터축 RPM을 읽고 소프트웨어에서 gear_ratio로 한 번만 나눔 |
| 전류 제한 | 통신 레지스터 없음. P-sv로 4~21.5A 설정, 설명상 오차 약 ±10%. 모터 허용 전류에 맞춰 수동 설정. current_limit_a 지정 시 실행 거부 |
| 가감속/극대수 | 0x0003/4는 0~10000ms, 극대수는 1~15. 초기 정지 피드백 확인 후 설정·읽기 검증. ACC/DEC 가변저항을 먼저 반시계 방향으로 0에 놓아야 통신 설정 적용 |
| 알람 | 운전 시작 전 모터별 0x0012 확인. 한 대라도 알람을 보고하면 전체 제동 및 시작 차단. 운전 중 원시 코드 조회와 고장 상태 유지 |
| 고장 처리 | 외부 BRK 요청을 먼저 발행하고 모든 바퀴에 STOP 시도. 실패한 정지 명령은 재시도. 고장 중 ServoControl 활성화 거부 |
| EEPROM | 현재 값을 읽고 다를 때만 변경. 운전 중 가감속·극대수·운전 설정을 바꾸지 않음 |

RS485 속도 설정값이 STOP 후에도 남을 수 있어, BL80R에서는 RUN 이전에 새 속도를 씁니다. 출발 준비 중 일반 정지가 확정되면 RUN을 취소합니다. 방향 명령의 응답이 누락되면 해당 바퀴에 STOP을 보내고, STOP까지 확인되지 않으면 전체 구동을 차단합니다.

회전 보정 후에도 정지 대상인 바퀴에는 `min_motor_rpm` 기준을 적용합니다. `stop_confirm_ms`(40ms)는 전체 정지 완료를 판단하는 최소 0 입력 시간입니다. 각 모터는 별도의 J26 제동 요청 없이도 설정된 정지 모드에 따라 STOP을 받으면 제동합니다.

다음 세 조건을 모두 만족하면 다음 요청을 보낼 수 있습니다. 다른 드라이버와 통신한 시간도 대기에 포함됩니다.

| 측정 기준 | 최소 간격 |
|---|---|
| 직전 응답 완료 → 다음 요청 | 4ms |
| 버스 전체에서 요청 시작 → 다음 요청 시작 | `request_interval_ms`(기본 12ms). 초기화·ServoControl·고장·종료 시에는 고정 12ms |
| 쓰기 응답 완료 → **같은 모터**의 다음 읽기 또는 쓰기 | `motor_recovery_ms`(현재 YAML 10ms, 설정 생략 시 40ms). 초기화와 STOP에도 적용 |

두 파라미터는 실행 중 0~40ms의 정수로 바꿀 수 있습니다. `motor_recovery_ms`를 4ms 이하로 설정해도 프레임 간격 때문에 추가 단축 효과가 없습니다. 4ms는 프로그램의 하한이며, 실물 BL80R의 최저 안정값은 별도로 확인해야 합니다. `stop_confirm_ms`는 통신 간격과 독립적입니다.

초기화에서 설정·정지 확인을 마친 뒤 펌웨어 버전 0x0022를 각 드라이버에서 한 번 읽어 로그와 `motor/info`에 `startup addr=1 firmware_raw=...` 형식으로 기록합니다. 버전 인코딩은 매뉴얼에 없어 읽은 정수 그대로 표시합니다. 버전 조회 실패는 경고로 남기고, 해당 모터의 알람까지 확인해야 초기화 완료로 처리합니다. 응답이 없거나 설정에 실패한 모터는 구동·피드백·진단에서 제외합니다. 한 대 이상 초기화되고 보고된 알람이 없어야 시작합니다. 제외한 모터를 다시 사용하려면 연결·상태를 확인한 뒤 노드를 재시작합니다. 매뉴얼상 STOP도 알람을 리셋할 수 있으므로 이 검사는 초기 정지 이후의 현재 알람을 확인하며 기동 전 알람 이력 보존을 보장하지는 않습니다.

전압 0x000B와 온도 0x000C는 각 드라이버에서 **각각 약 5초마다** 읽습니다. 총 8건을 625ms마다 한 건씩 속도 쓰기와 RPM 조회 사이에 배치합니다. 알람은 500ms마다 한 주소씩 순환합니다. 알람과 진단은 별도로 순번과 예정 시각을 관리합니다. 알람이 100ms, 진단이 150ms 이상 밀리면 기한이 먼저 지난 항목부터 처리합니다. 정지 요청과 RPM 소실 감시가 우선이며 실제 조회 간격은 늘어날 수 있습니다.

두 값은 매뉴얼의 0.1V/0.1°C 단위를 변환하여 기존 `/ist_robotics/motor/info`에 `diagnostic addr=1 voltage_v=48.1`, `diagnostic addr=1 temperature_c=30.1`처럼 발행합니다. 조회 실패는 `unavailable`로 표시하며 직전 값을 새 측정값처럼 재발행하지 않습니다. 이 느린 진단 조회는 드라이버 자체 보호나 기존 RPM·알람 감시를 대체하지 않습니다.

운전 상태·목표 RPM·스톨 보호 시간 조회는 추가하지 않았고, PID와 스톨 보호 설정도 변경하지 않습니다. ACC/DEC 노브는 0으로 놓고 `motor.yaml`에서 지정한 가속·감속 시간을 사용합니다.

```bash
ros2 topic echo /ist_robotics/motor/info
```

### 19200 통신 주기와 정지 응답

BL80R의 8N1과 요청/응답 길이로 계산한 순수 전송 시간입니다. 프레임 간격·드라이버 처리·USB·ROS 대기는 포함하지 않습니다.

| 작업 | BL40R 115200 | BL80R 19200 |
|---|---:|---:|
| 레지스터 쓰기 1회, 8+8바이트 | 1.39ms | 8.33ms |
| RPM 읽기 1회, 8+7바이트 | 1.30ms | 7.81ms |
| 4대 속도 쓰기 또는 STOP 4회 | 5.56ms | 33.33ms |

19200은 속도 쓰기만으로도 4대에 20ms(50Hz)마다 전달할 수 없습니다. Farmily 원본도 요청 간격 12ms, 같은 드라이버 쓰기 후 40ms 대기가 있어 115200에서 실제 4대 갱신이 50Hz였던 것은 아닙니다. 컨트롤러의 `cmd_vel` 50Hz와 모터에 전달되는 주기를 구분해야 합니다.

출발·반전 시 **SPEED → 변경된 DIR** 순서를 지킵니다. 연속 가감속 중에는 4대 속도 쓰기와 RPM 2건을 약 100ms에 처리하는 것이 목표입니다. 같은 모터의 대기가 길면 다음에 RPM을 읽을 주소부터 속도를 씁니다. 20ms 이하에서는 쓰기 순서를 고정합니다. 쓰기가 없을 때는 약 20ms마다 명령을 확인합니다. 통신에 걸린 시간을 포함해 다음 처리 시각을 계산합니다.

RPM은 `feedback_period_ms`(200ms)마다 예약하고 회차 시작 사이에 최소 150ms를 둡니다. 연속 쓰기 중에는 최대 30ms 앞당겨 시작할 수 있습니다. 초기화된 모터를 한 대씩 읽고 한 회차가 끝나면 발행합니다. 한 주소가 실패해도 다음 주소를 확인하며 실패한 회차에는 직전 정상 배열을 유지합니다. 토픽 발행 간격과 실제 새 응답 간격은 다를 수 있습니다.

한 건씩 조회하고 다음 요청 전에 정지 여부를 확인합니다. 새 중립 입력은 남은 주기 조회와 이전 목표 전송을 중단하고 일반 감속을 시작합니다. 이미 전송한 50RPM 미만 명령은 필수 설정값 확인을 마친 뒤 감속합니다. 이 구간에서는 추가 읽기 때문에 RPM 발행 간격이 길어질 수 있습니다. GPIO 차단·워치독 만료·서보 비활성화는 이 확인보다 우선하며 일반 감속을 생략합니다. 이미 시작한 통신의 응답 또는 타임아웃, 지연 응답 정리, 모터별 대기 시간이 남을 수 있습니다. 전체 STOP 응답이 확인되면 피드백 감시 구간을 새로 시작합니다.

RUN·STOP·방향 전환 중에도 RPM 순환 읽기 위치를 유지하며, 각 샘플의 부호는 읽은 시점의 명령 방향을 사용합니다. 구동 중 주소별 RPM 응답이 1500ms 넘게 갱신되지 않으면 해당 주소·초과 시간·누적 버스 실패 횟수를 기록하고 고장을 유지합니다. 통신 고장 후에는 조이스틱과 ServoControl 활성화로 해제되지 않으며, 원인을 점검하고 라즈베리파이를 재부팅해야 합니다. RPM이 계속 0인 구동 불일치 감시는 주소별 새 응답 시점에 수행하며, 실제 방향 변경이 확인되면 해당 모터의 기동 유예를 새로 시작합니다.

Linux PTY에서 19200의 요청+응답 전송 시간과 **가정한 드라이버 응답 대기 2ms**를 넣어 측정한 예입니다. 아래 표는 S커브 적용 전 통신 스케줄 개선 당시의 비교입니다. 2m/s 부하 비교 시험에서는 당시와 같은 최고속도 4500RPM을 명시적으로 지정하며, 실제 운전 기본값은 3000RPM입니다.

| 측정 항목 | 수정 전 | 수정 후 예 |
|---|---:|---:|
| 시작 cmd_vel → 4대 RUN ACK | 약 338ms | 약 175~181ms |
| 가감속 중 같은 모터의 속도 갱신 간격 | 중앙값 109ms, 최대 297ms | 중앙값 109~117ms, 최대 166ms |
| ServoControl 전체 비활성화 응답 | 약 1139~1199ms | 약 73~162ms |
| 2m/s 목표에서 0 명령 → 4대 STOP ACK | 약 1847ms | 약 1581~1619ms |

RPM 응답 한 건을 의도적으로 누락시키고 그 timeout 도중 ServoControl 정지를 요청한 별도 시험에서는 약 266ms였습니다. 무응답 상황에는 정상 응답 수치를 적용할 수 없습니다.

전압·온도 5초 분산 조회를 추가한 뒤 같은 모의 조건에서는 출발 약 167ms, 속도 갱신 중앙값 약 122ms/최대 175ms, ServoControl 정지 응답 약 75~169ms였습니다. RPM 응답 누락 중 정지 요청은 약 274ms였습니다. 진단 조회도 통신 시간을 사용하므로 지연이 전혀 없다는 의미는 아니며, 실물 USB 어댑터·드라이버의 응답 시간과 물리적 제동 시간은 별도로 확인해야 합니다.

마지막 행은 정지 감속 150 wheel RPM/s, 휠 반지름 0.1015m의 소프트웨어 감속을 포함합니다. 2m/s는 시뮬레이션의 부하 조건이며 초기 실물 시험 속도 권장이 아닙니다. 현재 조이스틱 중립/`stop`의 일반 0속도 명령은 `profile_stop_decel_mps2`를 따르고, ServoControl false는 감속 프로파일을 건너뛰고 STOP을 보냅니다. 모두 ACK 시간이며 축이 실제로 멈추는 시간은 모터·하중·브레이크에 따라 다릅니다.

응답 timeout 100ms는 매번 기다리는 고정 지연이 아닙니다. 정상 응답은 바로 처리합니다. 무응답일 때는 100ms timeout과 지연 응답을 버리기 위한 100ms 정리 대기가 추가됩니다. 버스가 끊기면 같은 버스로 STOP 전달을 보장할 수 없어 J26에도 별도로 제동을 요청합니다. 실물에서는 바퀴를 띄운 저속 시험으로 응답·오류·제동·4대 방향을 확인한 뒤 부하를 올립니다.

### ServoControl과 외부 브레이크 요청

서비스는 `/ist_robotics/cmd/servo_control`, 타입은 `ist_drive_interfaces/srv/ServoControl`입니다. Farmily와 요청/응답 필드는 같으며 ROS 타입 패키지 이름은 다릅니다.

- `node_id`: 0=초기화된 모터 전체, 1=FL, 2=FR, 3=RL, 4=RR. Modbus 주소를 바꾸더라도 바퀴 순서를 의미합니다. 초기화되지 않은 모터를 개별 지정하면 실패 응답을 반환합니다.
- `mode`: false=비활성화/즉시 정지, true=활성화. 활성화 시에도 STOP ACK를 확인하고 과거 속도를 재사용하지 않습니다.
- 응답: `success`, `message`. 정지 ACK 실패 시 실패 응답과 전체 고장 정지로 처리합니다.

```bash
ros2 service call /ist_robotics/cmd/servo_control ist_drive_interfaces/srv/ServoControl '{node_id: 0, mode: false}'
ros2 service call /ist_robotics/cmd/servo_control ist_drive_interfaces/srv/ServoControl '{node_id: 0, mode: true}'
```

`/ist_robotics/motor/brake`는 모터 노드가 보내는 reliable/transient-local Bool입니다. 초기화 중·고장·전체 비활성화 시 true로 제동을 요청합니다. false는 모터 쪽에서 해제를 허용한다는 뜻입니다. 일반 조이스틱 0 명령은 소프트웨어 감속과 RS485 STOP으로 처리합니다.

J26과 별도로 `external_brake_enabled: false`는 BL80R의 0x0007=2(RS485 제어)를 선택합니다. true로 바꾸면 0x0007=0(단자+RS485, 단자 우선)으로 설정합니다. 이때 F/R 단자도 우선권을 가지므로 실제 배선과 방향 동작을 함께 확인해야 합니다. 기본 `brk_active_level: 0`은 BL80R BRK-GND 연결 시 제동인 NPN 입력에 해당합니다(매뉴얼 2~3쪽).

통합 실행에서 모터 고장이 발생하면 `/ist_robotics/gpio/motor_brake`에도 true를 발행합니다. GPIO는 상태 보고 단절이나 오류 시 직접 제동하며, 모터는 `/ist_robotics/gpio/drive_allowed`가 false이거나 500ms 끊기면 주행을 차단합니다. 오류 중에는 해제 명령을 무시합니다.

- 모터 알람·RS485 고장·구동 불일치가 기록되면 통신 복구, 노드 재실행, 컨테이너 재시작 후에도 제동합니다. 원인을 점검하고 라즈베리파이를 재부팅한 뒤 정상 준비가 끝나야 해제됩니다.
- 수동 제동이나 수신기 포트 단절, `cmd_vel` 시간 초과 등으로 운전 중 제동한 경우에는 재부팅이 필요 없습니다. 같은 실행에서 복구 후에는 주행 입력을 중립에 두고 아래 명령으로 수동 해제합니다. 새 통합 실행에서는 정상 준비 후 자동 해제합니다.

J26이 처음 해제되거나 제동 후 다시 해제되면 그 이후에 시작한 RPM 조회에서 초기화된 모든 모터의 정지를 확인합니다. 이때까지 받은 속도 명령과 이전에 저장된 피드백은 출발에 사용하지 않습니다. 정지 확인 후 새 `cmd_vel`부터 반영합니다. BL80R에서는 0속도 쓰기가 지원 범위를 벗어나므로 Farmily의 0속도 정·역방향 준비 동작은 생략합니다.

```bash
ros2 topic pub --once /ist_robotics/gpio/motor_brake std_msgs/msg/Bool '{data: false}'
```

### BL80R 유틸리티

BL80R의 주소는 SW1~SW3 DIP로 설정하고, baud는 0x0006으로 설정합니다. 매뉴얼 5~6쪽의 설정값 중 0=9600, 2=19200만 사용하며 출고값은 9600입니다. 115200이나 주소 변경 레지스터는 명시되어 있지 않습니다.

`mobile_rs485`의 실행 파일은 구동 노드 `mobile_rs485_node`, 통신 속도 설정 도구 `set_motor_baud`, 주소 탐색·모터별 구동 시험 도구 `test_motor` 세 개입니다. 이전 버전을 빌드한 작업공간은 colcon이 옛 설치 파일을 자동으로 지우지 않으므로, 남아 있다면 `rm -f install/mobile_rs485/lib/mobile_rs485/set_motor_address`로 제거한 도구의 산출물만 지웁니다(기본 isolated install 기준).

모터 4대를 정지시키고 모터 노드 등 같은 포트를 사용하는 프로그램을 종료합니다. DIP 주소를 각각 1, 2, 3, 4로 지정하면 4대를 연결한 상태에서 한 번에 설정할 수 있습니다. 개발 컨테이너에서 빌드한 뒤 아래 두 실행 방식 중 하나를 사용합니다.

```bash
colcon build --packages-up-to mobile_rs485 --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
source install/local_setup.bash
ros2 run mobile_rs485 set_motor_baud
# 위와 동일: ros2 run mobile_rs485 set_motor_baud 19200
# 포트가 다르면: ros2 run mobile_rs485 set_motor_baud 19200 /dev/ttyUSB0
# 1번만 연결한 경우: ros2 run mobile_rs485 set_motor_baud 19200 /dev/ttyRS485 1
```

기본 포트는 `/dev/ttyRS485`, 대상 주소는 1~4, 목표 속도는 19200입니다. 마지막 인자로 주소 1~4 중 하나를 지정하면 해당 주소만 처리하며, 생략하거나 `all`로 지정하면 4대를 처리합니다. 각 주소를 9600에서 먼저 확인하고, 응답이 없으면 19200에서 확인합니다. 이미 목표 속도에서 정상 응답하면 `SKIP`하며 STOP이나 EEPROM 쓰기도 보내지 않습니다. 탐색과 목표 속도는 9600·19200만 지원합니다.

변경할 드라이버는 유효한 0 RPM 피드백을 먼저 확인하고 STOP(0x0000=2)을 한 번 보냅니다. STOP 응답이 일치하고, 100ms 간격으로 두 번 더 0 RPM을 확인한 뒤 baud 레지스터를 한 번 씁니다. 기존처럼 실행 전 운전 상태 레지스터가 이미 STOP(2)이기를 요구하지 않습니다. 읽기 응답 실패는 최대 3회 시도하고, 계속 읽을 수 없거나 RPM이 0이 아니거나 STOP 응답이 불일치하면 baud를 쓰지 않으며 원인을 구분해서 출력합니다. 매뉴얼상 STOP도 기존 알람을 리셋할 수 있습니다. RUN·속도·주소 변경이나 별도 알람 해제 명령(0x0000=3)은 보내지 않습니다.

새 속도에서 baud를 다시 읽어야 `VERIFIED`로 처리합니다. 응답이 없는 대상 주소는 실패로 표시하고 나머지 주소를 계속 처리하며, 하나라도 실패하면 전체 성공으로 보고하지 않습니다. 한 대만 연결했다면 마지막 인자로 그 주소를 지정해야 미연결 주소 때문에 전체 결과가 실패하지 않습니다.

매뉴얼에는 baud 적용에 재부팅이 필요한지 명시되어 있지 않습니다. 저장값만 바뀌고 기존 baud로 응답하면 `NOT YET VERIFIED`와 종료 코드 3을 출력합니다. 정지 상태에서 전원을 다시 켠 후 같은 명령을 재실행해 확인합니다. 즉시 성공한 경우에도 전원 재인가 후 같은 명령으로 저장 상태를 확인할 수 있습니다. 이미 설정된 드라이버에는 다시 쓰지 않습니다.

노드와 `motor.yaml`의 운전 기본값도 19200으로 맞췄습니다. 먼저 유틸리티에서 4대 모두 19200 응답을 확인하고 운전 노드를 실행합니다. **YAML은 호스트 포트 속도만 설정하며 드라이버의 baud는 변경하지 않습니다.** 출고 상태(9600) 그대로는 기본 운전 설정과 통신되지 않습니다. 종료 코드는 0=대상 주소 모두 검증, 1=실패/불명확, 2=잘못된 인자, 3=전원 재인가 후 검증 필요입니다.

`test_motor`는 `rdv_farmily/develop_merge_uv_joystick_button`의 명령 형식으로 주소 탐색과 단일 모터 구동을 지원합니다. 같은 포트를 사용하는 모터 노드와 설정 도구를 종료한 뒤 실행합니다. 탐색 모드는 9600/19200bps에서 주소별 알람 레지스터를 읽고 발견한 주소·baud·알람을 표시하며, 설정이나 구동 명령을 쓰지 않습니다. 아래 명령은 주소 1~4를 탐색하며, 마지막 인자를 생략하면 BL80R DIP 주소 1~7을 확인합니다.

```bash
ros2 run mobile_rs485 test_motor scan /dev/ttyRS485 4
```

모터별 구동 형식은 `test_motor <port> <slave_addr> <vel_m/s> [baud]`이며, 지정한 주소 한 대만 구동합니다. baud를 생략하면 19200입니다. 아직 baud를 바꾸지 않은 드라이버는 탐색 결과에 따라 9600을 지정합니다. 양수는 모터 정회전(CW), 음수는 역회전(CCW)이며 `reverse_install`을 적용하지 않으므로 차량 전진·후진과는 다를 수 있습니다.

```bash
# 1번 모터 정회전 / Ctrl+C로 정지
ros2 run mobile_rs485 test_motor /dev/ttyRS485 1 0.2 19200
# 위 시험을 종료한 뒤 2번 모터 역회전
ros2 run mobile_rs485 test_motor /dev/ttyRS485 2 -0.2 19200
# 출고 baud 9600인 1번 모터
ros2 run mobile_rs485 test_motor /dev/ttyRS485 1 0.2 9600
```

구동 시험은 바퀴를 띄운 상태에서 수행합니다. **독립 도구 `test_motor`는 YAML을 읽지 않으며 최고속도 레지스터를 6000RPM으로 설정합니다.** 휠 반지름 0.1015m·감속비 40으로 m/s를 모터축 RPM으로 변환하며, 변환 결과가 50~6000RPM을 벗어나면 실행을 거부합니다. 같은 m/s를 입력해도 반지름 0.1778m·최고 3000RPM을 쓰는 모터 launch와 목표 RPM이 다릅니다. 극대수 4, 가감속 200ms, 폐루프, 통신 속도 제어, 피드백 감속비 1.0으로 초기화합니다. ACC/DEC 노브는 먼저 0으로 놓고, P-sv 전류 제한과 극대수는 실제 모터에 맞는지 확인해야 합니다. **구동 모드는 0x0007=2(RS485 전용 제어)로 설정하므로 단자 BRK는 정지 입력으로 사용하지 않습니다.**

초기 알람이 있거나 읽히지 않으면 구동을 거부합니다. 이후 STOP 응답과 0 RPM을 확인하고, 필요한 설정만 변경·읽기 검증합니다. 이 설정은 드라이버에 저장되며 시험 종료 후 이전 값으로 되돌리지 않습니다. BL40R의 전류 제한 레지스터·정지값·알람 비트 해석은 사용하지 않고, baud와 주소도 변경하지 않습니다. RUN 전에 유효한 낮은 SPEED를 먼저 쓰고, 100 wheel RPM/s 기준으로 목표 속도까지 올리면서 RPM·알람을 약 200ms 간격으로 조회·표시합니다.

Ctrl+C/SIGTERM, 통신 실패, 알람 또는 3초간 0 RPM 지속 시 선택한 모터에 STOP(0x0000=2)을 보냅니다. STOP 응답과 실제 0 RPM을 확인해야 정지 완료로 표시하고, 실패하면 STOP을 최대 3회 시도한 뒤 정지 미확인을 명시합니다. STOP은 드라이버 알람을 리셋할 수 있습니다. 이 도구는 ROS watchdog/ServoControl을 사용하지 않으며, 통신 단절이나 강제 종료(SIGKILL) 시 물리적 정지를 보장하지 않습니다.

`rs485_serial.cpp`는 표준 `termios`로 9600/19200만 처리합니다. 115200은 제공된 BL80R 매뉴얼에 드라이버 설정값이 없으므로 지원하지 않습니다. 호스트 포트 속도를 115200으로 바꾸는 것만으로는 드라이버를 그 속도로 설정할 수 없습니다.
