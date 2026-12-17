# Copy to fms.local.sh and edit locally. Do not commit that file.
export FMS_HOST=""                  # FM PC IPv4 address or hostname (required)
export CCTV_CAMERA_ID=1              # 1..255; use a distinct ID for each CCTV
export FMS_VIDEO_PORT=5000           # Existing FM CAM_PORT (UDP)
export CCTV_INGEST_TOKEN=""          # Same token as the FM event receiver (24+ ASCII chars)
# export CCTV_INGEST_URL="http://FM_PC_ADDRESS:8201"  # Default uses FMS_HOST
export CCTV_VIDEO_FPS=2
export CCTV_JPEG_QUALITY=70
# export CCTV_OUTBOX="$HOME/ai_cctv/events/fms_outbox.sqlite3"
