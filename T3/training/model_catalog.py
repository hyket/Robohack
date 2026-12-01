"""Use the same policy fingerprints and model IDs across T3 training runs."""

import json
import sqlite3
from contextlib import closing
from hashlib import sha256 as sha256_digest
from pathlib import Path

import numpy as np

from policy import NETWORKS, load_network


TRAINING = Path(__file__).resolve().parent
RELEASE_BATCH = TRAINING / "results/t3-night1-20261201T002630Z/gpt/batch.json"
DEFAULT_CATALOG = TRAINING.parents[1] / "output/t3-training/model-catalog/distillation.sqlite3"


def load_policy(path):
    policy = {}
    with np.load(path, allow_pickle=False) as source:
        for network in NETWORKS:
            for index, (weight, bias) in enumerate(load_network(source, network)):
                policy[f"{network}_{index}_weight"] = weight
                policy[f"{network}_{index}_bias"] = bias
    return policy


def sha256(path):
    digest = sha256_digest()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def tensor_sha256(policy):
    digest = sha256_digest()
    for name in sorted(policy):
        digest.update(name.encode("ascii"))
        digest.update(policy[name].astype("<f4", copy=False).tobytes(order="C"))
    return digest.hexdigest()


def register_policy(catalog, digest, feature, epoch):
    """Reserve a model ID, or look up a previously exported policy by its tensors."""
    release = json.loads(RELEASE_BATCH.read_text(encoding="utf-8"))
    known = [(trial["checkpoint"]["tensor_sha256"], trial["model_id"])
             for trial in [release["baseline"], *release["trials"]]]
    catalog.parent.mkdir(parents=True, exist_ok=True)
    with closing(sqlite3.connect(catalog)) as db, db:
        db.execute("BEGIN IMMEDIATE")
        db.execute("CREATE TABLE IF NOT EXISTS policy (digest TEXT PRIMARY KEY, model_id TEXT UNIQUE NOT NULL)")
        db.executemany("INSERT INTO policy VALUES (?, ?) ON CONFLICT(digest) DO NOTHING", known)
        row = db.execute("SELECT model_id FROM policy WHERE digest = ?", (digest,)).fetchone()
        if row is not None:
            return row[0]
        model_id = f"v6-{feature}-{digest[:16]}-{epoch}"
        if db.execute("SELECT 1 FROM policy WHERE model_id = ?", (model_id,)).fetchone() is not None:
            model_id = f"v6-{feature}-{digest}-{epoch}"
        db.execute("INSERT INTO policy VALUES (?, ?)", (digest, model_id))
        return model_id
