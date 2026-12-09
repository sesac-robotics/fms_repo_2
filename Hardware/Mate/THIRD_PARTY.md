# Third-Party Dependencies

외부 ROS2 패키지의 출처, 버전 및 수정사항을 관리한다.

## sllidar_ros2

| Item | Description |
|---|---|
| Repository | https://github.com/Slamtec/sllidar_ros2 |
| Version | 1.0.1 |
| Commit | 34300099fadfc772965962dec837bf436706188f |
| License | BSD (package.xml 기준) |
| Integration | Git Subtree (Squash) |
| Path | Hardware/Mate/sllidar_ros2 |
| Target Device | Pinky Pro / RPLIDAR C1 |

### Configuration

Pinky Pro 전용 LiDAR 파라미터는 `pinky_bringup`의 Launch 파일에서 전달한다.

- Serial Port: `/dev/ttyAMA0`
- Baudrate: `460800`
- Frame ID: `rplidar_link`
- Scan Mode: `DenseBoost`

### Update Policy

- 검증된 외부 저장소 커밋을 기준으로 관리한다.
- 외부 패키지 변경사항은 작업 브랜치에서 검증 후 main에 반영한다.
- deploy/mate 브랜치를 통해 로봇에 배포한다.
- 원본 라이선스 및 저작권 정보를 보존한다.