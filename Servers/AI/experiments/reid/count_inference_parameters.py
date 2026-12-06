"""Count parameters used by eval forward on CPU without reading checkpoint weights."""
import json

from common import RESULTS, write_csv


def count(candidate):
    import torch
    from torch.utils._pytree import tree_leaves
    from torch.utils._python_dispatch import TorchDispatchMode
    from models.adapters import build_architecture

    class ParameterUse(TorchDispatchMode):
        def __init__(self, parameter_ids):
            super().__init__()
            self.parameter_ids = parameter_ids
            self.used = set()

        def __torch_dispatch__(self, func, types, args=(), kwargs=None):
            kwargs = kwargs or {}
            self.used.update(id(value) for value in tree_leaves((args, kwargs)) if id(value) in self.parameter_ids)
            return func(*args, **kwargs)

    torch.set_num_threads(1)
    name = candidate["model"]
    model = build_architecture(name, candidate["classifier_classes"])
    parameters = {id(parameter): (key, parameter.numel()) for key, parameter in model.named_parameters()}
    total = sum(size for _, size in parameters.values())
    if total != candidate["parameters"]:
        raise ValueError(f"{name} parameter count differs from the prepared architecture")
    audit = ParameterUse(parameters)
    # Zero input exercises the same fixed eval branch and shape without loading a trained checkpoint.
    with torch.inference_mode(), audit:
        features = model(torch.zeros(1, *candidate["input_shape"]))
    if features.shape != (1, candidate["embedding_dim"]):
        raise ValueError(f"{name} eval shape differs from the prepared architecture")
    inference = sum(parameters[key][1] for key in audit.used)
    if not 0 < inference <= total:
        raise ValueError(f"{name} invalid parameter count")
    return dict(model=name, total_parameters=total, inference_parameters=inference,
                parameters_unused_in_eval=total-inference,
                unused_parameter_tensors=";".join(key for identity, (key, _) in parameters.items()
                                                   if identity not in audit.used))


def main():
    path = RESULTS / "model_manifest.json"
    candidates = json.loads(path.read_text(encoding="utf-8"))["models"]
    rows = [count(model) for model in candidates if model["status"] == "verified_smoke_and_benchmark"]
    if not rows:
        raise ValueError("No prepared architectures in the existing model manifest")
    output = RESULTS / "inference_parameters.csv"
    write_csv(output, rows, tuple(rows[0]))
    print(output)


if __name__ == "__main__":
    main()
