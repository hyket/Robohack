#!/usr/bin/env python3
"""Distill MuJoCo demonstrations into the existing Walk These Ways policy."""

import argparse
import hashlib
import json
import os
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F


NETWORKS = {"adaptation": (2100, 256, 128, 2), "body": (2102, 512, 256, 128, 12)}
BASELINE_ID = "v0-ppo-control-200"
BASELINE_SHA256 = "2fb703d36a997c71e07416b62b965eb4e7e716869b773804701e064d9f2eb586"
ACTION_LIMIT = 10.0
SPEED_CENTERS = (0.1, 0.2, 0.3, 0.4, 0.5, 0.6)
SPEED_EDGES = np.array([0.15, 0.25, 0.35, 0.45, 0.55], dtype=np.float32)


@dataclass(frozen=True)
class Experiment:
    description: str
    loss: str = "mse"
    learning_rate: float = 0.0003
    huber_delta: float = 0.5
    weighting: str = "uniform"
    transition_multiplier: float = 1.0
    replay_fraction: float = 0.0
    functional_anchor: float = 0.0
    ridge_lambda: float = 0.0
    first_trainable_layer: int = 3


EXPERIMENTS = {
    "mse": Experiment("Plain action MSE on the demonstration rows."),
    "huber": Experiment("Huber loss on the same demonstration rows.", loss="huber"),
    "speed-balanced": Experiment("Equal total weight for every populated speed bin.", weighting="speed"),
    "speed-episode": Experiment("Equal weight per speed bin and per contributing episode within it.", weighting="speed-episode"),
    "episode-balanced": Experiment("Equal total weight for every demonstration episode.", weighting="episode"),
    "transitions": Experiment("Triple action loss weight during marked transitions.", transition_multiplier=3.0),
    "anchor-replay": Experiment("Reserve 30% of the action loss weight for recorded anchor labels.", replay_fraction=0.3),
    "functional-anchor": Experiment("Match v0's raw predictions on sampled training anchor rows.", functional_anchor=0.5),
    "ridge": Experiment("Solve a speed-balanced final-layer ridge fit shrunk toward v0.", weighting="speed", ridge_lambda=0.1),
    "last-two": Experiment("Use the Huber objective while updating existing body layers 2 and 3.", loss="huber", first_trainable_layer=2),
}


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", type=Path, help=f"original {BASELINE_ID} policy NPZ")
    parser.add_argument("--dataset", type=Path, help="MuJoCo demonstrations NPZ")
    parser.add_argument("--output", type=Path, help="fresh directory for batch.json and policy NPZs")
    parser.add_argument("--experiment", action="append", choices=["all", *EXPERIMENTS], help="repeat to select trials (default: all)")
    parser.add_argument("--list", action="store_true", help="describe all trial variants")
    parser.add_argument("--device", default="cuda", help="PyTorch CUDA or CPU device (default: cuda)")
    parser.add_argument("--epochs", type=int, default=8)
    parser.add_argument("--batch-size", type=int, default=512)
    parser.add_argument("--seed", type=int, default=20261129)
    parser.add_argument("--validation-fraction", type=float, default=0.2)
    args = parser.parse_args()
    if args.list:
        return args
    if None in (args.weights, args.dataset, args.output):
        parser.error("--weights, --dataset and --output are required for training")
    if args.epochs < 1 or args.batch_size < 1 or args.seed < 0:
        parser.error("--epochs and --batch-size must be positive, and --seed must be nonnegative")
    if not (0 < args.validation_fraction < 1):
        parser.error("--validation-fraction must be between 0 and 1")
    return args


def load_policy(path):
    policy = {}
    with np.load(path, allow_pickle=False) as source:
        for network, sizes in NETWORKS.items():
            for index, (inputs, outputs) in enumerate(zip(sizes, sizes[1:])):
                for param, shape in (("weight", (outputs, inputs)), ("bias", (outputs,))):
                    key = f"{network}_{index}_{param}"
                    tensor = source[key]
                    if tensor.shape != shape or tensor.dtype != np.float32 or not np.isfinite(tensor).all():
                        raise ValueError(f"{key} must contain finite float32 values of shape {shape}")
                    policy[key] = tensor
    return policy


def load_dataset(path):
    fields = {
        "history": (np.float32, (2100,)),
        "actions": (np.float32, (12,)),
        "speed": (np.float32, ()),
        "episode": (np.int32, ()),
        "is_anchor": (np.bool_, ()),
        "is_transition": (np.bool_, ()),
    }
    with np.load(path, allow_pickle=False) as source:
        if "split_group" in source:
            fields["split_group"] = (np.int32, ())
        data = {key: source[key] for key in fields}
    size = data["episode"].size
    if not size:
        raise ValueError("The dataset has no rows")
    for key, (dtype, suffix) in fields.items():
        values = data[key]
        if values.shape != (size, *suffix) or values.dtype != dtype:
            raise ValueError(f"{key} must have dtype {np.dtype(dtype)} and shape {(size, *suffix)}")
        if dtype == np.float32:
            for start in range(0, size, 4096):
                if not np.isfinite(values[start:start + 4096]).all():
                    raise ValueError(f"{key} has non-finite values")
    if np.max(np.abs(data["actions"])) > ACTION_LIMIT:
        raise ValueError("Recorded actions must be clipped to [-10, 10] in normalized policy order")
    if "split_group" in data:
        groups = np.unique(np.stack((data["episode"], data["split_group"]), axis=1), axis=0)
        if len(groups) != len(np.unique(data["episode"])):
            raise ValueError("Each episode must belong to exactly one split_group")
    data["speed_bin"] = np.searchsorted(SPEED_EDGES, data["speed"], side="right")
    return data


def split_episodes(data, fraction, seed):
    split_ids = data.get("split_group", data["episode"])
    groups, inverse = np.unique(split_ids, return_inverse=True)
    inverse = inverse.reshape(-1)
    # A stratum records the set of speeds covered by each role in a group.
    # Keep rare, unrepresented-in-validation strata in training when possible.
    bin_count = len(SPEED_CENTERS)
    signatures = np.zeros(len(groups), dtype=np.int32)
    row_bits = 1 << (data["speed_bin"] + bin_count * data["is_anchor"])
    np.bitwise_or.at(signatures, inverse, row_bits)
    has_demonstrations = (signatures & ((1 << bin_count) - 1)) != 0
    has_anchors = (signatures >> bin_count) != 0
    if has_demonstrations.sum() < 2:
        raise ValueError("Whole-episode validation requires demonstrations in at least two split groups")

    rng = np.random.default_rng(seed)
    held_out = np.zeros(len(groups), dtype=bool)
    for signature in np.unique(signatures):
        choices = np.flatnonzero(signatures == signature)
        if len(choices) > 1:
            count = max(1, min(len(choices) - 1, round(len(choices) * fraction)))
            held_out[rng.choice(choices, size=count, replace=False)] = True
    if not (held_out & has_demonstrations).any():
        # Prefer to keep the only available anchor group in training.
        eligible = has_demonstrations.copy()
        if (has_anchors & ~held_out).sum() == 1:
            eligible &= ~has_anchors
        held_out[rng.choice(np.flatnonzero(eligible))] = True
    validation = held_out[inverse]
    strata = []
    for signature in np.unique(signatures):
        in_stratum = signatures == signature
        strata.append({
            "demonstration_speed_bins_mps": [speed for i, speed in enumerate(SPEED_CENTERS) if signature & (1 << i)],
            "anchor_speed_bins_mps": [speed for i, speed in enumerate(SPEED_CENTERS) if signature & (1 << (bin_count + i))],
            "train_groups": int((in_stratum & ~held_out).sum()),
            "validation_groups": int((in_stratum & held_out).sum()),
        })
    return np.flatnonzero(~validation), np.flatnonzero(validation), strata


def layer(inputs, policy, network, index):
    name = f"{network}_{index}"
    return F.linear(inputs, policy[f"{name}_weight"], policy[f"{name}_bias"])


@torch.no_grad()
def extract_features(history, policy, device, batch_size, keep_penultimate_input):
    count = len(history)
    features = {3: torch.empty((count, 128), device=device)}
    if keep_penultimate_input:
        features[2] = torch.empty((count, 256), device=device)
    for start in range(0, count, batch_size):
        rows = slice(start, start + batch_size)
        raw = torch.from_numpy(history[rows]).to(device)
        latent = F.elu(layer(raw, policy, "adaptation", 0))
        latent = F.elu(layer(latent, policy, "adaptation", 1))
        latent = layer(latent, policy, "adaptation", 2)
        hidden = F.elu(layer(torch.cat((raw, latent), dim=1), policy, "body", 0))
        hidden = F.elu(layer(hidden, policy, "body", 1))
        if keep_penultimate_input:
            features[2][rows] = hidden
        features[3][rows] = F.elu(layer(hidden, policy, "body", 2))
    return features


def training_rows(data, train_rows, config):
    anchor_rows = train_rows[data["is_anchor"][train_rows]]
    rows = train_rows[~data["is_anchor"][train_rows]]
    bins = data["speed_bin"][rows]
    episodes = data["episode"][rows]
    weights = np.ones(len(rows), dtype=np.float64)
    if config.weighting in ("episode", "speed-episode"):
        groups = episodes if config.weighting == "episode" else np.stack((bins, episodes), axis=1)
        _, inverse, counts = np.unique(groups, axis=0, return_inverse=True, return_counts=True)
        weights /= counts[inverse.reshape(-1)]
    if config.weighting in ("speed", "speed-episode"):
        weights /= np.bincount(bins, weights=weights)[bins]
    weights[data["is_transition"][rows]] *= config.transition_multiplier
    weights /= weights.sum()
    if config.replay_fraction:
        rows = np.concatenate((rows, anchor_rows))
        weights *= 1.0 - config.replay_fraction
        weights = np.concatenate((weights, np.full(len(anchor_rows), config.replay_fraction / len(anchor_rows))))
    return rows, (weights * len(rows)).astype(np.float32), anchor_rows


def fit_gradient(features, policy, targets, baseline_raw, rows, weights, anchor_rows, config, args):
    device = features.device
    first = config.first_trainable_layer
    names = [f"body_{index}_{param}" for index in range(first, 4) for param in ("weight", "bias")]
    fitted = {name: policy[name].clone().requires_grad_() for name in names}
    optimizer = torch.optim.Adam(fitted.values(), lr=config.learning_rate)
    loss_fn = F.mse_loss if config.loss == "mse" else F.huber_loss
    loss_options = {} if config.loss == "mse" else {"delta": config.huber_delta}
    row_index = torch.as_tensor(rows, device=device)
    row_weights = torch.as_tensor(weights, device=device)
    rng = np.random.default_rng(args.seed)
    anchor_rng = np.random.default_rng(args.seed + 1)
    losses = []
    for epoch in range(1, args.epochs + 1):
        permutation = torch.as_tensor(rng.permutation(len(rows)), device=device)
        epoch_loss = torch.zeros((), device=device)
        for batch in permutation.split(args.batch_size):
            indices = row_index[batch]
            predicted = predict(features[indices], fitted, first)
            data_loss = loss_fn(predicted, targets[indices], reduction="none", **loss_options).mean(dim=1)
            loss = (data_loss * row_weights[batch]).mean()
            if config.functional_anchor:
                sampled = anchor_rng.choice(anchor_rows, size=len(batch), replace=True)
                anchors = torch.as_tensor(sampled, device=device)
                anchor_loss = F.mse_loss(predict(features[anchors], fitted, first), baseline_raw[anchors])
                loss = loss + config.functional_anchor * anchor_loss
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            epoch_loss += loss.detach() * len(batch)
        mean_loss = (epoch_loss / len(rows)).item()
        if not np.isfinite(mean_loss):
            raise RuntimeError(f"Non-finite training loss at epoch {epoch}")
        losses.append(mean_loss)
    return fitted, losses


@torch.no_grad()
def fit_ridge(features, policy, targets, rows, weights, config, batch_size):
    size = features.shape[1] + 1
    device = features.device
    gram = torch.zeros((size, size), device=device, dtype=torch.float64)
    rhs = torch.zeros((size, targets.shape[1]), device=device, dtype=torch.float64)
    start = torch.cat((policy["body_3_weight"], policy["body_3_bias"][:, None]), dim=1).T.double()
    # Solve for the change to both weights and bias, using only training rows.
    for offset in range(0, len(rows), batch_size):
        batch = slice(offset, offset + batch_size)
        indices = torch.as_tensor(rows[batch], device=device)
        design = F.pad(features[indices].double(), (0, 1), value=1.0)
        weighted = design * torch.as_tensor(weights[batch], device=device, dtype=torch.float64)[:, None]
        gram += design.T @ weighted
        rhs += weighted.T @ (targets[indices].double() - design @ start)
    gram.diagonal().add_(config.ridge_lambda * len(rows))
    result = (start + torch.linalg.solve(gram, rhs)).T.float()
    return {"body_3_weight": result[:, :-1], "body_3_bias": result[:, -1]}


def predict(features, policy, first):
    if first == 2:
        features = F.elu(layer(features, policy, "body", 2))
    return layer(features, policy, "body", 3)


def validation_metrics(data, rows, raw, baseline_raw):
    predictions = np.clip(raw, -ACTION_LIMIT, ACTION_LIMIT)
    baseline = np.clip(baseline_raw, -ACTION_LIMIT, ACTION_LIMIT)
    errors = (predictions - data["actions"][rows]).astype(np.float64)
    drift = (predictions - baseline).astype(np.float64)
    episodes = data["episode"][rows]

    def measures(mask):
        if not np.any(mask):
            return {"rows": 0, "episodes": 0, "mae": None, "rmse": None, "episode_mean_mae": None, "v0_drift_rmse": None}
        _, group = np.unique(episodes[mask], return_inverse=True)
        group = group.reshape(-1)
        row_mae = np.abs(errors[mask]).mean(axis=1)
        episode_mae = np.bincount(group, weights=row_mae) / np.bincount(group)
        return {
            "rows": int(mask.sum()),
            "episodes": len(episode_mae),
            "mae": float(row_mae.mean()),
            "rmse": float(np.sqrt(np.square(errors[mask]).mean())),
            "episode_mean_mae": float(episode_mae.mean()),
            "v0_drift_rmse": float(np.sqrt(np.square(drift[mask]).mean())),
        }

    anchors = data["is_anchor"][rows]
    return {
        "demonstrations": measures(~anchors),
        "by_requested_speed_bin_mps": {
            f"{center:.1f}": measures(~anchors & (data["speed_bin"][rows] == index))
            for index, center in enumerate(SPEED_CENTERS)
        },
        "transitions": measures(~anchors & data["is_transition"][rows]),
        "anchors": measures(anchors),
    }


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def tensor_sha256(policy):
    digest = hashlib.sha256()
    for name in sorted(policy):
        digest.update(name.encode("ascii"))
        digest.update(policy[name].astype("<f4", copy=False).tobytes(order="C"))
    return digest.hexdigest()


def atomic_write(path, write):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as temporary:
        staging = Path(temporary.name)
    try:
        with staging.open("wb") as stream:
            write(stream)
        os.replace(staging, path)
    finally:
        staging.unlink(missing_ok=True)


def write_manifest(path, report):
    serialized = json.dumps(report, indent=2, allow_nan=False) + "\n"
    atomic_write(path, lambda stream: stream.write(serialized.encode("utf-8")))


def run(args):
    selected = args.experiment or ["all"]
    names = list(EXPERIMENTS) if "all" in selected else list(dict.fromkeys(selected))
    device = torch.device(args.device)
    if device.type not in ("cpu", "cuda"):
        raise ValueError("Choose a CPU or CUDA device")
    if device.type == "cuda" and not torch.cuda.is_available():
        raise ValueError("CUDA is unavailable in this PyTorch environment. Use --device cpu for a smoke check.")
    torch.manual_seed(args.seed)
    if device.type == "cuda":
        torch.backends.cuda.matmul.allow_tf32 = False

    weights_file = args.weights.resolve()
    dataset_file = args.dataset.resolve()
    weights_sha = sha256(weights_file)
    if weights_sha != BASELINE_SHA256:
        raise ValueError(f"Expected the original {BASELINE_ID} checkpoint with SHA-256 {BASELINE_SHA256}. Got {weights_sha}.")
    dataset_report = {"path": str(dataset_file), "sha256": sha256(dataset_file)}
    collection_report = dataset_file.with_suffix(".json")
    if collection_report.is_file():
        report_bytes = collection_report.read_bytes()
        metadata = json.loads(report_bytes)
        if not isinstance(metadata, dict):
            raise ValueError(f"Expected an object in collection report {collection_report}")
        if "source_sha256" in metadata and metadata["source_sha256"] != weights_sha:
            raise ValueError(f"Collection report {collection_report} lists a different source checkpoint")
        dataset_report["collection_report"] = {
            "path": str(collection_report),
            "sha256": hashlib.sha256(report_bytes).hexdigest(),
        }
    weights = load_policy(weights_file)
    data = load_dataset(dataset_file)
    dataset_report["rows"] = len(data["episode"])
    train_rows, val_rows, strata = split_episodes(data, args.validation_fraction, args.seed)
    if not data["is_anchor"][train_rows].any():
        anchored = [name for name in names if EXPERIMENTS[name].replay_fraction or EXPERIMENTS[name].functional_anchor]
        if anchored:
            raise ValueError(f"Training anchor rows are required by: {', '.join(anchored)}")

    # Reserve a fresh directory so a repeated invocation cannot replace earlier checkpoints.
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    manifest = output / "batch.json"
    with manifest.open("x", encoding="utf-8") as stream:
        stream.write("{}\n")

    checkpoint = {"path": str(weights_file), "sha256": weights_sha, "tensor_sha256": tensor_sha256(weights)}
    report = {
        "schema_version": 1,
        "status": "running",
        "method": "supervised_mujoco_demonstration_distillation",
        "trainer_sha256": sha256(Path(__file__)),
        "baseline": {"model_id": BASELINE_ID, "checkpoint": checkpoint},
        "dataset": dataset_report,
        "device": str(device),
        "torch_version": str(torch.__version__),
        "numpy_version": np.__version__,
        "rng": {"numpy": "PCG64", "split_seed": args.seed, "batch_seed": args.seed, "anchor_seed": args.seed + 1, "torch_seed": args.seed},
        "batch_size": args.batch_size,
        "epochs": args.epochs,
        "validation_split": {
            "group_key": "split_group" if "split_group" in data else "episode",
            "group_strata": "set of populated requested speed bins per demonstration and anchor role",
            "fraction_requested": args.validation_fraction,
            "fraction_of_rows_held_out": len(val_rows) / len(data["episode"]),
            "strata": strata,
            "train_episode_ids": np.unique(data["episode"][train_rows]).tolist(),
            "validation_episode_ids": np.unique(data["episode"][val_rows]).tolist(),
            "train_rows": len(train_rows),
            "validation_rows": len(val_rows),
        },
        "validation_metric_units": "clipped normalized action, from offline demonstration histories",
        "speed_bin_edges_mps": [round(float(edge), 2) for edge in SPEED_EDGES],
        "requested_experiments": names,
        "trials": [],
    }
    if "split_group" in data:
        report["validation_split"]["train_group_ids"] = np.unique(data["split_group"][train_rows]).tolist()
        report["validation_split"]["validation_group_ids"] = np.unique(data["split_group"][val_rows]).tolist()
    write_manifest(manifest, report)

    try:
        policy = {name: torch.from_numpy(value).to(device) for name, value in weights.items()}
        features = extract_features(data.pop("history"), policy, device, args.batch_size, "last-two" in names)
        targets = torch.from_numpy(data["actions"]).to(device)
        baseline_raw = predict(features[3], policy, 3)
        val_idx = torch.as_tensor(val_rows, device=device)
        baseline_val = baseline_raw[val_idx].cpu().numpy()
        if not np.isfinite(baseline_val).all():
            raise RuntimeError("v0 produced non-finite validation predictions")
        report["baseline"]["validation"] = validation_metrics(data, val_rows, baseline_val, baseline_val)
        seen = {checkpoint["tensor_sha256"]: (BASELINE_ID, checkpoint)}
        for name in names:
            config = EXPERIMENTS[name]
            first = config.first_trainable_layer
            rows, row_weights, anchors = training_rows(data, train_rows, config)
            if config.ridge_lambda:
                fitted = fit_ridge(features[first], policy, targets, rows, row_weights, config, args.batch_size)
                epoch, losses = 1, []
            else:
                fitted, losses = fit_gradient(features[first], policy, targets, baseline_raw, rows, row_weights, anchors, config, args)
                epoch = args.epochs

            with torch.no_grad():
                raw = predict(features[first][val_idx], fitted, first).cpu().numpy()
                exported = dict(weights)
                exported.update({key: value.detach().cpu().numpy() for key, value in fitted.items()})
                if not np.isfinite(raw).all() or any(not np.isfinite(exported[key]).all() for key in fitted):
                    raise RuntimeError(f"{name} produced non-finite predictions or weights")
            digest = tensor_sha256(exported)
            proposed_id = f"v6-{name}-{epoch}"
            duplicate = digest in seen
            if not duplicate:
                path = output / f"{proposed_id}.npz"
                if path.exists():
                    raise FileExistsError(f"Checkpoint already exists: {path}")
                atomic_write(path, lambda stream: np.savez(stream, **exported))
                seen[digest] = (proposed_id, {"path": path.name, "sha256": sha256(path), "tensor_sha256": digest})
            model_id, model_checkpoint = seen[digest]
            report["trials"].append({
                "experiment": name,
                "configuration": asdict(config),
                "model_id": model_id,
                "duplicate_policy": duplicate,
                "starting_model_id": BASELINE_ID,
                "checkpoint": model_checkpoint,
                "checkpoint_epoch": epoch,
                "training_rows": len(rows),
                "training_objective_by_epoch": losses,
                "validation": validation_metrics(data, val_rows, raw, baseline_val),
                "mujoco_evaluation": "pending",
            })
            print(f"{name}: {model_id}, validation action MAE {report['trials'][-1]['validation']['demonstrations']['mae']:.4f}", flush=True)
            write_manifest(manifest, report)
    except Exception as error:
        report["status"] = "failed"
        report["error"] = str(error)
        write_manifest(manifest, report)
        raise
    report["status"] = "complete"
    write_manifest(manifest, report)
    print(manifest, flush=True)


def main():
    args = arguments()
    if args.list:
        for name, config in EXPERIMENTS.items():
            print(f"{name:18} {config.description}")
        return
    try:
        run(args)
    except (KeyError, OSError, RuntimeError, ValueError) as error:
        raise SystemExit(str(error)) from None


if __name__ == "__main__":
    main()
