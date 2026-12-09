# [MD] LCD · LED 표시 — FM → 로봇, /mate{N}/display, 바뀔 때
uint8 COLOR_WHITE=0
uint8 COLOR_GREEN=1
uint8 COLOR_YELLOW=2
uint8 COLOR_RED=3

uint8   robot_id
string  text                       # "상차 대기 #2", "하차 대기 #2", "인식 완료"
uint8   color                      # 글자 색 (COLOR_*)
uint8   led                        # LED 색 (COLOR_*)
