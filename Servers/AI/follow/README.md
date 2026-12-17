# 사진 카드 추종 모델 서버

FM → 공용 AI 서버(`farmmate-ai.local:8200`) → 이 서버(추종 노트북, 9000번) → 각도 · 거리 → FM `follow_cmd` → 로봇.
로봇 추종 폴더 `Hardware/Mate/person_following_v3/photo`의 `config.py` · `vision.py` · `ncnn_adapter.py`를 불러 쓴다
(같은 판정식을 로봇과 공유. 12-17: 서버 코드라 로봇 브랜치 deploy/mate 에 안 들어가게 이리로 옮김).

```bash
# [추종 노트북] 처음 한 번 (photo 폴더에서): 환경 + 방화벽 (공용 AI 서버 PC 192.168.15.122 에서만 9000 허용)
cd Hardware/Mate/person_following_v3/photo
python3 -m venv --system-site-packages venv && ./venv/bin/pip install ncnn fastapi uvicorn
sudo ufw allow from 192.168.15.122 to any port 9000 proto tcp
# [추종 노트북] 켜기 (photo 폴더에서)
./venv/bin/python ../../../../Servers/AI/follow/follow_ai_server.py --host 0.0.0.0 --port 9000 --model-dir ~/dev_ws/yolo26n_ncnn_model
```
자세한 내용: `Hardware/Mate/person_following_v3/photo/README.md` 9번.
