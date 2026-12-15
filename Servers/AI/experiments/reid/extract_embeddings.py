"""Extract L2-normalized vectors for one model and an explicit crop list."""
import argparse
from pathlib import Path

from common import DATA, RESULTS, approved_videos, atomic_write, read_csv
from models.adapters import MODELS, load_images, load_model, preprocess


def extract(name, dataset, ids, destination, device, batch_size, consent=None):
    import numpy as np
    import torch

    crops = {row["crop_id"]: row for row in read_csv(dataset / "crop_manifest.csv")}
    if not ids or len(ids) != len(set(ids)) or set(ids) - crops.keys():
        raise ValueError("Expected unique crop IDs from the current manifest")
    consent = consent or dataset / "consented_videos.csv"
    active = approved_videos(consent)
    if any(crops[key]["video"] not in active for key in ids):
        raise ValueError("Embedding extraction requires confirmed video consent")
    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    model, _ = load_model(name, torch.device(device))
    result = []
    with torch.inference_mode():
        for offset in range(0, len(ids), batch_size):
            keys = ids[offset:offset+batch_size]
            active = approved_videos(consent)
            if any(crops[key]["video"] not in active for key in keys):
                raise ValueError("Video consent changed during embedding extraction")
            images = load_images([dataset / crops[key]["crop_path"] for key in keys])
            features = model(preprocess(images, name).to(device)).cpu().numpy()
            if (features.shape[1] != MODELS[name]["embedding_dim"] or not np.isfinite(features).all()
                    or not np.allclose(np.linalg.norm(features, axis=1), 1, atol=1e-5)):
                raise ValueError(f"Invalid embedding batch starting at {offset}")
            result.append(features)
    atomic_write(destination, lambda output: np.savez_compressed(
        output, crop_ids=np.asarray(ids), features=np.concatenate(result)), binary=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, choices=MODELS)
    parser.add_argument("--dataset", type=Path, default=DATA)
    parser.add_argument("--crop-list", type=Path, required=True, help="CSV with crop_id column")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--consent-list", type=Path)
    args = parser.parse_args()
    if args.batch_size < 1:
        parser.error("--batch-size must be positive")
    extract(args.model, args.dataset, [row["crop_id"] for row in read_csv(args.crop_list)],
            args.output or RESULTS / "embeddings" / f"{args.model}.npz", args.device, args.batch_size, args.consent_list)
