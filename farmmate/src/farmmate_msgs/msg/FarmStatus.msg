# [FS] 농장 장치 상태 — 농장 보드 → FM, /farm{N}/status, 1초마다
uint8   farm_id
float32 temperature                # 온도 (°C)
float32 humidity                   # 습도 (%)
float32 illuminance                # 조도 (lux), Light 가 센서일 때
bool    light_on                   # 조명 켜짐, Light 가 조명일 때
int16   servo1_deg                 # 서보 1 각도 (0 ~ 180)
int16   servo2_deg                 # 서보 2 각도 (0 ~ 180)
builtin_interfaces/Time stamp
