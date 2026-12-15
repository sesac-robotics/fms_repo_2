
#!/bin/bash

set -e

cd "$(dirname "$(realpath "$0")")"

# MODEL="deimv2-femto"
MODEL="rfdetr-nano"
DEVICE=0
DATA_DIR="data/test_dataset"

# SIZES=(320 416 480 640)
SIZES=(320 384 480 640)
# CONFS=(0.05 0.10 0.15 0.20 0.25 0.50)
CONFS=(0.05 0.10 0.15 0.20 0.50)

TOTAL=$((${#SIZES[@]} * ${#CONFS[@]}))
COUNT=0

START_TIME=$(date +%s)

for size in "${SIZES[@]}"; do
    for conf in "${CONFS[@]}"; do

        COUNT=$((COUNT + 1))

        echo "=================================================="
        echo "Experiment : ${COUNT}/${TOTAL}"
        echo "Model      : ${MODEL}"
        echo "Image Size : ${size}"
        echo "Confidence : ${conf}"
        echo "=================================================="

        python3 experiments/detection/evaluate_rfdetr.py \
            --data-dir "$DATA_DIR" \
            --weights "$MODEL" \
            --device "$DEVICE" \
            --imgsz "$size" \
            --conf "$conf" \
            --save-video

        echo "[SUCCESS] imgsz=${size}, conf=${conf}"
        echo ""

    done
done

END_TIME=$(date +%s)
ELAPSED=$((END_TIME - START_TIME))

echo "=================================================="
echo "All experiments completed!"
echo "Total experiments: ${TOTAL}"
echo "Elapsed time: $((ELAPSED / 3600))h $((ELAPSED % 3600 / 60))m $((ELAPSED % 60))s"
echo "=================================================="
