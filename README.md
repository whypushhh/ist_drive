# ist_drive

라즈베리파이의 `ist` 계정에서 `./build.sh`로 이미지를 빌드합니다. 두 실행 방식 모두 호스트의 프로젝트를 컨테이너의 `/home/ist/ist_drive`에 연결합니다.

| 호스트 명령 | 컨테이너 동작 |
|---|---|
| `./run.sh develop` | 대화형 Bash 셸을 엽니다. 필요한 시점에 직접 빌드하고 실행합니다. |
| `./run.sh release` | 백그라운드에서 증분 빌드 후 수신기와 모드 제어 노드를 실행합니다. 재시작 정책은 `unless-stopped`입니다. |
| `ENABLE_MOTOR=true ./run.sh release` | 같은 배포 구성에서 RS485 모터 노드까지 실행합니다. |

인자를 생략하면 `main`, `release`, `release-*`, `release_*`, `release/*` 브랜치와 태그로 체크아웃한 detached HEAD는 배포 모드로, 그 외에는 개발 모드로 시작합니다. 컨테이너 이름은 `ist_drive`입니다. 배포 로그는 `docker logs -f ist_drive`, 실행 중인 컨테이너의 셸은 `docker exec -it ist_drive bash`로 엽니다.

개발 셸에서 수신기만 확인하려면 다음 명령을 실행합니다.

```bash
colcon build --symlink-install --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 launch ist_drive_bringup drive.launch.py
```

다른 터미널에서 `docker exec -it ist_drive bash`로 접속한 다음 `ros2 topic echo /ist_robotics/joy/channels`로 8개 채널을 확인합니다.
