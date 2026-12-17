# [FD] 농장 표시 상태 — FM → 농장 IO 브리지, /farm{N}/display_state, 1초마다 (Reliable)
# FM 이 판단한 지붕 · 에어컨 · 히터 상태. 브리지가 받아 농장 LCD 아랫줄에 띄운다 (실제 에어컨 · 히터 제어는 없음, 표시만)
uint8 UNKNOWN=0                    # 모름 (LCD 에 "?")
uint8 OFF=1                        # 꺼짐 · 지붕 닫힘
uint8 ON=2                         # 켜짐 · 지붕 열림
uint8 MOVING=3                     # 지붕 움직이는 중 (roof_state 만)

uint8   farm_id
uint8   roof_state                 # UNKNOWN · OFF(닫힘) · ON(열림) · MOVING
uint8   ac_state                   # UNKNOWN · OFF · ON   (에어컨)
uint8   heater_state               # UNKNOWN · OFF · ON   (히터, 에어컨과 동시에 ON 이 아님)
builtin_interfaces/Time stamp
