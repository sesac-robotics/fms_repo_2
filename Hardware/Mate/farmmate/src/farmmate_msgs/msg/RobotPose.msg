# [MP] 현재 로봇 위치 — 로봇 → FM, /mate{N}/robot_pose, 0.2초마다
# 핑키 토픽 tf(map → base_footprint) + odom 을 묶은 것
uint8   robot_id                   # 1 ~ 4
bool    localized                  # 지도에서 위치를 잡았으면 true. false 면 x · y · yaw 를 쓰지 않는다
float32 x                          # 지도 위치 (m, map)
float32 y
float32 yaw                        # 바라보는 방향 (rad)
float32 speed                      # 지금 속도 (m/s)
builtin_interfaces/Time stamp
