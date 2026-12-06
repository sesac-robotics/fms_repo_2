"""Load the official inference architectures without installing upstream packages."""
import collections.abc
from contextlib import contextmanager
import importlib.util
import sys
from pathlib import Path
from types import ModuleType

import torch
from PIL import Image
from torchvision.transforms import Compose, InterpolationMode, Normalize, PILToTensor, Resize

HOME = Path(__file__).resolve().parent
TORCHREID = "https://github.com/KaiyangZhou/deep-person-reid"
FASTREID = "https://github.com/JDAI-CV/fast-reid"
SOLIDER = "https://github.com/tinyvision/SOLIDER-REID"
IMAGENET_MEAN, IMAGENET_STD = (0.485, 0.456, 0.406), (0.229, 0.224, 0.225)
OSNET_MODELS = ("osnet_x0_25", "osnet_x0_5", "osnet_x1_0", "osnet_ain_x1_0")
SOURCES = {
    "torchreid": (TORCHREID, "f8cd150fdf77e8d9e1ed143b7f308c2c609ded50"),
    "fastreid": (FASTREID, "c9bc3ceb2f7a6438b62fb515ea3df6d1e999e95d"),
    "solider": (SOLIDER, "8c08e1c3255e8e1e51e006bf189e52cc57b009ed"),
}


def osnet_url(model):
    suffix = ("msmt17_256x128_amsgrad_ep50_lr0.0015_coslr_b64_fb10_softmax_labsmth_flip_jitter"
              if "ain" in model else
              "msmt17_combineall_256x128_amsgrad_ep150_stp60_lr0.0015_b64_fb10_softmax_labelsmooth_flip_jitter")
    return f"https://huggingface.co/kaiyangzhou/osnet/resolve/a5c5cc0/{model}_{suffix}.pth"


MODELS = {
    name: dict(architecture=name, source=TORCHREID, checkpoint_url=osnet_url(name), license="MIT",
               dataset="MSMT17" if "ain" in name else "MSMT17 combineall", input_shape=[3, 256, 128],
               mean=IMAGENET_MEAN, std=IMAGENET_STD, input_range="[0,1]", embedding_dim=512)
    for name in OSNET_MODELS
}
MODELS.update(
    fastreid_bot_r50_ibn=dict(architecture="FastReID BoT ResNet-50-IBN", source=FASTREID,
                              license="Apache-2.0 (source)", dataset="MSMT17", input_shape=[3, 256, 128],
                              mean=[value * 255 for value in IMAGENET_MEAN],
                              std=[value * 255 for value in IMAGENET_STD], input_range="[0,255]",
                              normalization="internal RGB normalization", interpolation="bicubic", embedding_dim=2048,
                              checkpoint_url=FASTREID+"/releases/download/v0.1.1/msmt_bot_R50-ibn.pth"),
    solider_swin_tiny=dict(architecture="SOLIDER Swin-Tiny", source=SOLIDER, license="MIT (source)",
                          dataset="MSMT17", input_shape=[3, 384, 128], mean=[0.5]*3, std=[0.5]*3,
                          input_range="[0,1]", embedding_dim=768, semantic_weight=0.2,
                          checkpoint_url="https://drive.google.com/file/d/10YLhMbwvmxZl3gTVo2BN_828SKZHdCjr/view",
                          download_url="https://drive.usercontent.google.com/download?id=10YLhMbwvmxZl3gTVo2BN_828SKZHdCjr&export=download&confirm=t"),
)


def checkpoint_path(name):
    return HOME / "checkpoints" / (name + ".pth")


def load_state(path):
    state = torch.load(path, map_location="cpu", weights_only=True)
    for key in ("model", "state_dict"):
        if isinstance(state, dict) and key in state:
            state = state[key]
            break
    if not isinstance(state, dict) or not state or not all(torch.is_tensor(v) for v in state.values()):
        raise ValueError("Checkpoint does not contain a tensor state dict")
    return {key.removeprefix("module."): value for key, value in state.items()}


@contextmanager
def solider_imports():
    """Resolve legacy and training-only imports during isolated inference."""
    legacy = ModuleType("torch._six")
    legacy.container_abcs = collections.abc
    overrides = {legacy.__name__: legacy}
    if importlib.util.find_spec("mmcv") is None:
        runner = ModuleType("mmcv.runner")
        def training_checkpoint(*_args, **_kwargs):
            raise RuntimeError("SOLIDER's training checkpoint initializer is disabled for audited inference")
        runner.load_checkpoint = training_checkpoint
        overrides[runner.__name__] = runner
    added = {key: value for key, value in overrides.items() if key not in sys.modules}
    sys.modules.update(added)
    try:
        yield
    finally:
        for key in added:
            sys.modules.pop(key)


class FeatureModel(torch.nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, batch):
        features = self.model(batch)
        if isinstance(features, tuple):
            features = features[0]
        return torch.nn.functional.normalize(features, dim=1)


def build_architecture(name, num_classes):
    spec = MODELS[name]
    family = "torchreid" if name in OSNET_MODELS else name.split("_")[0]
    upstream = HOME / "upstream" / family
    sys.path.insert(0, str(HOME / "deps"))
    if family == "torchreid":
        source = "osnet_ain.py" if "ain" in name else "osnet.py"
        module_spec = importlib.util.spec_from_file_location(name, upstream / "torchreid/models" / source)
        module = importlib.util.module_from_spec(module_spec)
        module_spec.loader.exec_module(module)
        model = getattr(module, name)(num_classes=num_classes, pretrained=False)
    elif family == "fastreid":
        sys.path.insert(0, str(upstream))
        from fastreid.config import get_cfg
        from fastreid.modeling import build_model

        cfg = get_cfg()
        cfg.merge_from_file(str(upstream / "configs/MSMT17/bagtricks_R50-ibn.yml"))
        cfg.MODEL.BACKBONE.PRETRAIN = False
        cfg.MODEL.DEVICE = "cpu"
        cfg.MODEL.HEADS.NUM_CLASSES = num_classes
        model = build_model(cfg)
    else:
        sys.path.insert(0, str(upstream))
        from config import cfg as defaults
        with solider_imports():
            from model import make_model

        cfg = defaults.clone()
        cfg.merge_from_file(str(upstream / "configs/msmt17/swin_tiny.yml"))
        cfg.MODEL.PRETRAIN_CHOICE = "none"
        cfg.MODEL.PRETRAIN_PATH = ""
        cfg.MODEL.SEMANTIC_WEIGHT = spec["semantic_weight"]
        model = make_model(cfg, num_classes, camera_num=0, view_num=0, semantic_weight=spec["semantic_weight"])
        # Supply the official semantic mix on the input device. Upstream defaults to CUDA device 0.
        weight = spec["semantic_weight"]
        def semantic_input(_module, args):
            batch = args[0]
            return batch, batch.new_tensor([weight, 1-weight]).expand(batch.shape[0], -1)
        model.base.register_forward_pre_hook(semantic_input)
    return FeatureModel(model).eval()


def load_model(name, device):
    state = load_state(checkpoint_path(name))
    if name == "fastreid_bot_r50_ibn":
        # The v0.1.1 weight uses the old names for the same linear classifier and BN neck.
        state = {("heads.weight" if key == "heads.classifier.weight" else
                  key.replace("heads.bnneck.", "heads.bottleneck.0.", 1)
                  if key.startswith("heads.bnneck.") else key): value for key, value in state.items()}
        num_classes = state["heads.weight"].shape[0]
    else:
        num_classes = state["classifier.weight"].shape[0]
    if num_classes < 1000:
        raise ValueError(f"Expected MSMT17 identity classifier, got {num_classes} classes")
    model = build_architecture(name, num_classes)
    if name == "fastreid_bot_r50_ibn":
        for key in ("pixel_mean", "pixel_std"):
            if key in state and not torch.allclose(state.pop(key), getattr(model.model, key)):
                raise ValueError(f"Checkpoint and official preprocessing disagree on {key}")
    model.model.load_state_dict(state, strict=True)
    return model.to(device=device, dtype=torch.float32), num_classes


def preprocess(images, name):
    spec = MODELS[name]
    mode = InterpolationMode.BICUBIC if spec.get("interpolation") == "bicubic" else InterpolationMode.BILINEAR
    resize = Resize(spec["input_shape"][1:], interpolation=mode)
    to_tensor = Compose([resize, PILToTensor()])
    batch = torch.stack([to_tensor(image.convert("RGB")) for image in images]).float()
    if name == "fastreid_bot_r50_ibn":
        return batch
    return Normalize(spec["mean"], spec["std"])(batch.div_(255))


def load_images(paths):
    images = []
    for path in paths:
        with Image.open(path) as image:
            images.append(image.convert("RGB"))
    return images
