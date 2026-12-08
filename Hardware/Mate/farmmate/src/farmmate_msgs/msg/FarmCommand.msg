# [FC] 농장 장치 명령 — FM → 농장 보드, /farm{N}/command, FA 를 받을 때
uint8 TARGET_LIGHT=1
uint8 TARGET_SERVO1=2
uint8 TARGET_SERVO2=3

uint8   farm_id
uint8   target                     # 위 상수 (FA 의 light · servo1 · servo2)
int16   value                      # LIGHT: 0 끄기 / 1 켜기, SERVO: 각도 0 ~ 180
