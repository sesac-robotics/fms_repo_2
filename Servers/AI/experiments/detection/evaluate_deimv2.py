
import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import torch
import torch.nn as nn
import torchvision.transforms as T

from PIL import Image
from huggingface_hub import hf_hub_download
from safetensors.torch import load_file


# ==========================================
# DEIMv2 Repository
# ==========================================

AI_ROOT = Path(__file__).resolve().parents[2]
DEIM_ROOT = AI_ROOT / "models" / "DEIMv2"

if not DEIM_ROOT.exists():
    raise FileNotFoundError(
        f"DEIMv2 repository not found: {DEIM_ROOT}"
    )

sys.path.insert(0, str(DEIM_ROOT))

from engine.backbone import HGNetv2
from engine.deim import LiteEncoder, DEIMTransformer
from engine.deim.postprocessor import PostProcessor

from evaluate_yolo import main as evaluate


# ==========================================
# Model Configuration
# ==========================================

MODEL_CONFIGS = {
    "deimv2-femto": {
        "repo_id": "Intellindust/DEIMv2_HGNetv2_FEMTO_COCO",
        "imgsz": 416,
    },
    "deimv2-pico": {
        "repo_id": "Intellindust/DEIMv2_HGNetv2_PICO_COCO",
        "imgsz": 640,
    },
}


# ==========================================
# DEIMv2 Network
# ==========================================

class DEIMv2Network(nn.Module):

    def __init__(self, config):
        super().__init__()

        self.backbone = HGNetv2(
            **config["HGNetv2"]
        )

        self.encoder = LiteEncoder(
            **config["LiteEncoder"]
        )

        self.decoder = DEIMTransformer(
            **config["DEIMTransformer"]
        )

        self.postprocessor = PostProcessor(
            **config["PostProcessor"]
        )

    def forward(self, images):

        features = self.backbone(images)
        features = self.encoder(features)

        return self.decoder(features)

    def deploy(self):

        self.eval()

        for module in self.modules():

            if hasattr(module, "convert_to_deploy"):
                module.convert_to_deploy()

        self.postprocessor.deploy()

        return self


# ==========================================
# Result Adapter
# ==========================================

class DetectionResult:

    def __init__(
        self,
        frame,
        boxes,
        scores,
        inference_ms,
    ):

        self.frame = frame

        # Match Ultralytics result format
        self.boxes = SimpleNamespace(
            xyxy=boxes,
            conf=scores,
        )

        self.speed = {
            "inference": inference_ms,
        }

    def plot(self):

        image = self.frame.copy()

        for box, score in zip(
            self.boxes.xyxy.tolist(),
            self.boxes.conf.tolist(),
        ):

            x1, y1, x2, y2 = map(int, box)

            cv2.rectangle(
                image,
                (x1, y1),
                (x2, y2),
                (0, 255, 0),
                2,
            )

            label = f"person {score:.2f}"

            cv2.putText(
                image,
                label,
                (x1, max(15, y1 - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                1,
                cv2.LINE_AA,
            )

        return image


# ==========================================
# DEIMv2 Adapter
# ==========================================

class DEIMv2Adapter:

    names = {0: "person"}

    def __init__(self, weights):

        model_name = Path(weights).stem.lower()

        if model_name not in MODEL_CONFIGS:

            raise ValueError(
                f"Unknown model: {model_name}"
            )

        settings = MODEL_CONFIGS[model_name]

        self.model_name = model_name
        self.imgsz = settings["imgsz"]
        self.device = None

        repo_id = settings["repo_id"]

        print(f"Loading model: {model_name}")
        print(f"Hugging Face: {repo_id}")

        # Download official pretrained configuration
        config_path = hf_hub_download(
            repo_id=repo_id,
            filename="config.json",
        )

        # Download official pretrained weights
        weights_path = hf_hub_download(
            repo_id=repo_id,
            filename="model.safetensors",
        )

        with open(config_path, encoding="utf-8") as f:
            config = json.load(f)

        config["HGNetv2"]["pretrained"] = False

        # Match official training configuration
        config['DEIMTransformer']['activation'] = 'silu'
        config['DEIMTransformer']['mlp_act'] = 'silu'

        print("Decoder configuration:")
        print(json.dumps(
            config["DEIMTransformer"],
            indent=4
        ))

        self.model = DEIMv2Network(config)

        state_dict = load_file(weights_path)

        # 모델이 요구하는 전체 파라미터 확인
        # keep_vars=True로 실제 공유 파라미터 객체 유지
        expected_state = self.model.state_dict(keep_vars=True)

        # 이미 저장된 파라미터의 객체 ID 매핑
        shared_parameters = {
            id(expected_state[key]): key
            for key in state_dict
            if key in expected_state
        }

        restored_keys = []

        # 누락된 공유 파라미터 복원
        for key, tensor in expected_state.items():
            if key in state_dict:
                continue

            source_key = shared_parameters.get(id(tensor))

            if source_key is not None:
                state_dict[key] = state_dict[source_key]
                restored_keys.append(key)
                print(f'[RESTORE] {key} <- {source_key}')

        # 복원 이후에도 누락된 가중치 확인
        missing_keys = set(expected_state) - set(state_dict)
        unexpected_keys = set(state_dict) - set(expected_state)

        if missing_keys or unexpected_keys:
            raise RuntimeError(
                f'Missing keys: {sorted(missing_keys)}\n'
                f'Unexpected keys: {sorted(unexpected_keys)}'
            )

        # 모든 가중치가 일치하는지 엄격하게 검증
        self.model.load_state_dict(
            state_dict,
            strict=True,
        )

        print(f'Restored shared keys: {len(restored_keys)}')
        print('All pretrained weights loaded successfully')

        self.model.deploy()

        self.transform = T.Compose([
            T.Resize(
                (self.imgsz, self.imgsz)
            ),
            T.ToTensor(),
        ])

        print("Pretrained weights loaded")
        print(f"Native input size: {self.imgsz}")

    def set_device(self, device):

        device = str(device)

        if device.isdigit():
            device = f"cuda:{device}"

        device = torch.device(device)

        if self.device != device:

            self.model.to(device)
            self.model.eval()

            self.device = device

    def synchronize(self):

        if self.device.type == "cuda":
            torch.cuda.synchronize(self.device)

    @torch.inference_mode()
    def predict(
        self,
        frame,
        imgsz,
        conf,
        classes,
        device,
        verbose=False,
    ):

        self.set_device(device)

        if imgsz % 32 != 0:
            raise ValueError(
                "Image size must be a multiple of 32"
            )

        if imgsz != self.imgsz:

            self.imgsz = imgsz

            # Update Decoder spatial size
            decoder = self.model.decoder
            decoder.eval_spatial_size = [imgsz, imgsz]

            # Regenerate resolution-dependent buffers
            anchors, valid_mask = decoder._generate_anchors(
                device=self.device
            )

            decoder.anchors = anchors
            decoder.valid_mask = valid_mask

            # Update encoder configuration
            self.model.encoder.eval_spatial_size = [
                imgsz, imgsz
            ]

            # Update preprocessing
            self.transform = T.Compose([
                T.Resize((imgsz, imgsz)),
                T.ToTensor(),
            ])

            print(f"Input size updated: {imgsz}")
            print(f"Anchor shape: {anchors.shape}")
            
        self.set_device(device)

        height, width = frame.shape[:2]

        # ----------------------------------
        # Preprocessing
        # ----------------------------------

        rgb = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2RGB,
        )

        image = Image.fromarray(rgb)

        inputs = (
            self.transform(image)
            .unsqueeze(0)
            .to(self.device)
        )

        original_size = torch.tensor(
            [[width, height]],
            dtype=torch.int64,
            device=self.device,
        )

        # ----------------------------------
        # Model inference
        # ----------------------------------

        self.synchronize()

        start = time.perf_counter()

        outputs = self.model(inputs)

        self.synchronize()

        inference_ms = (
            time.perf_counter() - start
        ) * 1000

        # ----------------------------------
        # Postprocessing
        # ----------------------------------

        labels, boxes, scores = (
            self.model.postprocessor(
                outputs,
                original_size,
            )
        )

        labels = labels[0]
        boxes = boxes[0]
        scores = scores[0]

        # Person class: COCO contiguous label 0
        mask = (
            (labels == 0)
            & (scores >= conf)
        )

        boxes = boxes[mask].cpu()
        scores = scores[mask].cpu()

        # Clip boxes to original image boundaries
        boxes[:, 0::2].clamp_(0, width)
        boxes[:, 1::2].clamp_(0, height)

        result = DetectionResult(
            frame=frame,
            boxes=boxes,
            scores=scores,
            inference_ms=inference_ms,
        )

        return [result]


# ==========================================
# Evaluation
# ==========================================

if __name__ == "__main__":

    evaluate(
        model_factory=DEIMv2Adapter
    )
