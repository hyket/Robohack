"""Export a numbered WTW checkpoint or plot the onsite PPO training metrics."""

import argparse
import hashlib
import inspect
import json
import math
import pickle
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from textwrap import fill


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def export_checkpoint(checkpoint, output):
    import torch
    from torch import nn

    from T3.policy import NETWORKS

    if output.suffix != ".npz" or output.resolve() == checkpoint.resolve():
        raise ValueError("Export requires a separate .npz output path")
    # PyTorch 1.10 predates weights_only. Only use local, trusted trainer outputs.
    options = {"weights_only": True} if "weights_only" in inspect.signature(torch.load).parameters else {}
    state = torch.load(str(checkpoint), map_location="cpu", **options)
    if not isinstance(state, dict) or not state or not all(
        isinstance(key, str) and isinstance(value, torch.Tensor) for key, value in state.items()
    ):
        raise ValueError("Expected the trainer's plain tensor state dict")

    with TemporaryDirectory(prefix="t3-onsite-jit-") as temporary:
        for network, prefix, filename in (
            ("adaptation", "adaptation_module.", "adaptation_module_latest.jit"),
            ("body", "actor_body.", "body_latest.jit"),
        ):
            sizes = NETWORKS[network]
            layers = []
            for index, (inputs, outputs) in enumerate(zip(sizes, sizes[1:])):
                if index:
                    layers.append(nn.ELU())
                layers.append(nn.Linear(inputs, outputs))
            module = nn.Sequential(*layers).float()
            weights = {key[len(prefix):]: tensor for key, tensor in state.items() if key.startswith(prefix)}
            if any(tensor.dtype != torch.float32 or tensor.layout != torch.strided for tensor in weights.values()):
                raise ValueError(f"Expected dense float32 tensors for {prefix[:-1]}")
            module.load_state_dict(weights, strict=True)
            torch.jit.script(module.eval()).save(str(Path(temporary) / filename))
        subprocess.run(
            [sys.executable, "-m", "T3.checkpoints.convert", temporary, str(output)], check=True,
        )
    print(f"{sha256_file(checkpoint)}  {checkpoint}")
    print(f"{sha256_file(output)}  {output}")


def read_metrics(path):
    records = []
    with path.open(encoding="utf-8") as source:
        for line_number, line in enumerate(source, start=1):
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError as error:
                if not line.endswith("\n"):
                    break  # A running trainer may still be appending this record.
                raise ValueError(f"Invalid JSON in {path} line {line_number}") from error
            iteration = record.get("iteration") if isinstance(record, dict) else None
            if type(iteration) is not int or iteration < 0 or (records and iteration <= records[-1]["iteration"]):
                raise ValueError(f"Invalid iteration in {path} line {line_number}")
            records.append(record)
    if not records:
        raise ValueError(f"No complete metrics records in {path}")
    return records


def plot_panel(axis, iterations, title, ylabel, series):
    axis.set_title(title, loc="left", fontsize=10)
    axis.set_ylabel(ylabel, fontsize=9)
    axis.grid(alpha=0.25)
    for label, style, values in series:
        measured = [type(value) in (int, float) and math.isfinite(value) for value in values]
        if not any(measured):
            continue
        # A line alone cannot display an isolated sample surrounded by gaps.
        isolated = [index for index, valid in enumerate(measured) if valid
                    and not (index > 0 and measured[index - 1])
                    and not (index + 1 < len(measured) and measured[index + 1])]
        axis.plot(iterations, [value if valid else math.nan for value, valid in zip(values, measured)],
                  style, linewidth=1.3, label=label, marker=".", markevery=isolated)
    if not axis.lines:
        axis.text(0.5, 0.5, "No samples recorded", ha="center", va="center", transform=axis.transAxes)
    elif len(series) > 1:
        axis.legend(fontsize=8, loc="best")


def plot_curves(run, output):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.ticker import MaxNLocator

    path = run / "metrics.jsonl"
    if output.suffix != ".png" or output.resolve() == path.resolve():
        raise ValueError("Training curves require a separate .png output path")
    records = read_metrics(path)
    iterations = [record["iteration"] for record in records]
    rewards = [record.get("reward_terms", {}) for record in records]
    if any(not isinstance(terms, dict) for terms in rewards):
        raise ValueError(f"Expected per-step reward term objects in {path}")
    reward_names = sorted({name for terms in rewards for name in terms})
    panels = (
        ("Rollout reward", "Mean reward / step", (("reward_mean", "", "C0-"),)),
        ("Completed episodes", "Mean length (steps)", (("episode_length_mean_steps", "", "C0-"),)),
        ("Forward speed tracking", "m/s", (
            ("forward_velocity_mps", "Measured mean", "C0-"),
            ("commanded_forward_velocity_mps", "Commanded mean", "C1--"),
            ("forward_velocity_rmse_mps", "RMSE", "C2-"),
        )),
        ("Yaw rate tracking", "rad/s", (
            ("yaw_rate_rad_s", "Measured mean", "C0-"),
            ("commanded_yaw_rate_rad_s", "Commanded mean", "C1--"),
            ("yaw_rate_rmse_rad_s", "RMSE", "C2-"),
        )),
    )
    rows = 2 + max(1, math.ceil(len(reward_names) / 3))
    figure = Figure(figsize=(12, 2.5 * rows), layout="constrained")
    FigureCanvasAgg(figure)
    figure.suptitle(f"PPO training · {run.resolve().name}")
    figure.supxlabel("PPO iteration")
    grid = figure.add_gridspec(rows, 6)
    for index, (title, ylabel, fields) in enumerate(panels):
        row, column = divmod(index, 2)
        axis = figure.add_subplot(grid[row, 3 * column:3 * (column + 1)])
        series = [(label, style, [record.get(key) for record in records]) for key, label, style in fields]
        plot_panel(axis, iterations, title, ylabel, series)
    for index, name in enumerate(reward_names):
        row, column = divmod(index, 3)
        axis = figure.add_subplot(grid[row + 2, 2 * column:2 * (column + 1)])
        plot_panel(axis, iterations, fill(name.replace("_", " "), 33), "Weighted reward / step",
                   [("", "C0-", [terms.get(name) for terms in rewards])])
    if not reward_names:
        axis = figure.add_subplot(grid[2, :])
        plot_panel(axis, iterations, "Reward components", "Weighted reward / step", [])
    padding = max(0.5, 0.02 * (iterations[-1] - iterations[0]))
    for axis in figure.axes:
        axis.set_xlim(iterations[0] - padding, iterations[-1] + padding)
        axis.xaxis.set_major_locator(MaxNLocator(nbins=5, integer=True))

    with TemporaryDirectory(dir=output.parent, prefix=".t3-curves-") as temporary:
        staging = Path(temporary) / output.name
        figure.savefig(staging, dpi=150)
        staging.replace(output)
    print(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    export = commands.add_parser("export", help="export a selected numbered checkpoint through the T3 converter")
    export.add_argument("checkpoint", type=Path, help="trusted local ac_weights_NNNNNN.pt from a PPO run")
    export.add_argument("output", type=Path, help="destination .npz path")
    curves = commands.add_parser("curves", help="plot the run's metrics.jsonl")
    curves.add_argument("run", type=Path, help="PPO run directory")
    curves.add_argument("output", type=Path, nargs="?", help="PNG path (defaults to RUN/training_curves.png)")
    args = parser.parse_args()
    try:
        if args.command == "export":
            export_checkpoint(args.checkpoint, args.output)
        else:
            plot_curves(args.run, args.output or args.run / "training_curves.png")
    except (EOFError, ImportError, OSError, RuntimeError, TypeError, ValueError, pickle.UnpicklingError) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")
    except subprocess.CalledProcessError as error:
        parser.exit(error.returncode, f"{parser.prog}: T3 checkpoint conversion failed\n")


if __name__ == "__main__":
    main()
