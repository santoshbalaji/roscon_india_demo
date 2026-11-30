#!/usr/bin/env python3
"""Train a small conditional Gaussian mixture network with CuPy on CUDA (or explicit NumPy CPU mode).

Input: XYZ + two rotation columns (9 numbers). Output: mixture weights,
joint means, and diagonal standard deviations. Candidates are validated first; bounded DLS corrects only those that need it.
"""

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
import argparse
import json
from pathlib import Path
import numpy as np
import yaml


def logsumexp(values, axis, xp=np):
    maximum = values.max(axis=axis, keepdims=True)
    return maximum + xp.log(xp.exp(values - maximum).sum(axis=axis, keepdims=True))


def loss_and_grad(parameters, x, y, components, xp=np):
    """Mixture negative log likelihood and its ordinary backpropagation gradient."""
    w1, b1, w2, b2 = parameters
    hidden = xp.tanh(x @ w1.T + b1)
    output = hidden @ w2.T + b2
    batch, dof = y.shape
    logits = output[:, :components]
    means = xp.tanh(output[:, components : components + components * dof]).reshape(
        batch, components, dof
    )
    raw_log_std = output[:, components + components * dof :].reshape(
        batch, components, dof
    )
    log_std = xp.clip(raw_log_std, -4.0, 0.5)
    residual = means - y[:, None, :]
    inverse_variance = xp.exp(-2.0 * log_std)
    log_weights = logits - logsumexp(logits, axis=1, xp=xp)
    log_probability = log_weights - (
        log_std + 0.5 * residual**2 * inverse_variance + 0.5 * xp.log(2.0 * xp.pi)
    ).sum(axis=2)
    log_density = logsumexp(log_probability, axis=1, xp=xp)
    loss = -log_density.mean()
    responsibility = xp.exp(log_probability - log_density)
    d_logits = (xp.exp(log_weights) - responsibility) / batch
    d_means = (
        responsibility[:, :, None]
        * residual
        * inverse_variance
        * (1.0 - means**2)
        / batch
    )
    d_std = responsibility[:, :, None] * (1.0 - residual**2 * inverse_variance) / batch
    d_std *= (raw_log_std > -4.0) & (raw_log_std < 0.5)
    d_output = xp.concatenate(
        [d_logits, d_means.reshape(batch, -1), d_std.reshape(batch, -1)], axis=1
    )
    d_hidden = (d_output @ w2) * (1.0 - hidden**2)
    gradients = [
        d_hidden.T @ x,
        d_hidden.sum(axis=0),
        d_output.T @ hidden,
        d_output.sum(axis=0),
    ]
    return float(loss), gradients


def train(args):
    # Keep the training data, parameters, gradients and Adam state on one device.
    xp = np
    if args.device == "cuda":
        import cupy as xp

        if xp.cuda.runtime.getDeviceCount() == 0:
            raise RuntimeError("No CUDA device available for MDN training")
        name = xp.cuda.runtime.getDeviceProperties(0)["name"].decode()
        print(f"MDN training on CUDA: {name}", flush=True)
    else:
        print("MDN training on CPU (explicit selection)", flush=True)
    rng = (
        np.random.default_rng(args.seed)
        if xp is np
        else xp.random.RandomState(args.seed)
    )
    data = np.loadtxt(str(args.data) + ".csv", delimiter=",")
    metadata = yaml.safe_load(Path(str(args.data) + ".yaml").read_text())
    dof = len(metadata["joint_names"])
    if (
        data.ndim != 2
        or data.shape[1] != 9 + dof
        or len(data) < 100
        or not np.isfinite(data).all()
    ):
        raise ValueError("Invalid dataset")
    data = xp.asarray(data)
    data = data[rng.permutation(len(data))]
    split = int(0.9 * len(data))
    mean = data[:split, :9].mean(axis=0)
    scale = xp.maximum(data[:split, :9].std(axis=0), 1e-6)
    x = (data[:, :9] - mean) / scale
    y = data[:, 9:]
    outputs = args.components * (1 + 2 * dof)
    parameters = [
        rng.normal(0, float(np.sqrt(1 / 9)), (args.hidden, 9)),
        xp.zeros(args.hidden),
        rng.normal(0, 0.05, (outputs, args.hidden)),
        xp.zeros(outputs),
    ]
    first_moment = [xp.zeros_like(p) for p in parameters]
    second_moment = [xp.zeros_like(p) for p in parameters]
    initial_loss, _ = loss_and_grad(
        parameters, x[split:], y[split:], args.components, xp=xp
    )
    best_loss = initial_loss
    best = [p.copy() for p in parameters]
    step = 0
    history = []
    for epoch in range(args.epochs):
        order = rng.permutation(split)
        for begin in range(0, split, args.batch):
            rows = order[begin : begin + args.batch]
            loss, gradients = loss_and_grad(
                parameters, x[rows], y[rows], args.components, xp=xp
            )
            if not xp.isfinite(loss):
                raise ValueError("Training diverged; no model written")
            step += 1
            # Adam update; clipping keeps occasional small-variance gradients bounded.
            for p, g, m, v in zip(parameters, gradients, first_moment, second_moment):
                xp.clip(g, -5.0, 5.0, out=g)
                m *= 0.9
                m += 0.1 * g
                v *= 0.999
                v += 0.001 * g * g
                p -= (
                    args.learning_rate
                    * (m / (1 - 0.9**step))
                    / (xp.sqrt(v / (1 - 0.999**step)) + 1e-8)
                )
        validation, _ = loss_and_grad(
            parameters, x[split:], y[split:], args.components, xp=xp
        )
        history.append(validation)
        if validation < best_loss:
            best_loss = validation
            best = [p.copy() for p in parameters]
        if epoch % 10 == 0 or epoch + 1 == args.epochs:
            print(f"Epoch {epoch+1}: held-out NLL {validation:.4f}", flush=True)
    if not best_loss < initial_loss:
        raise ValueError(
            "No held-out improvement; refusing to export an untrained model"
        )
    model = dict(
        metadata,
        format="roscon_mdn_v1",
        components=args.components,
        hidden_size=args.hidden,
        input_mean=mean.tolist(),
        input_scale=scale.tolist(),
        hidden_weights=best[0].tolist(),
        hidden_bias=best[1].tolist(),
        output_weights=best[2].tolist(),
        output_bias=best[3].tolist(),
    )
    # A held-out inference fixture lets C++ tests verify feature order and weights.
    raw_features = data[split, :9]
    output = (
        xp.tanh(((raw_features - mean) / scale) @ best[0].T + best[1]) @ best[2].T
        + best[3]
    )
    means = xp.tanh(
        output[args.components : args.components + args.components * dof]
    ).reshape(args.components, dof)
    ordered = xp.argsort(-output[: args.components], kind="stable")
    lower, upper = xp.asarray(metadata["lower"]), xp.asarray(metadata["upper"])
    model["reference_features"] = raw_features.tolist()
    model["reference_seeds"] = (
        lower + 0.5 * (xp.clip(means[ordered], -0.999, 0.999) + 1) * (upper - lower)
    ).tolist()
    model["training"] = dict(
        device=args.device,
        seed=args.seed,
        epochs=args.epochs,
        batch=args.batch,
        learning_rate=args.learning_rate,
        train_samples=split,
        validation_samples=len(data) - split,
        initial_nll=initial_loss,
        best_nll=best_loss,
        validation_nll=history,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(model, separators=(",", ":"), allow_nan=False) + "\n"
    )
    print(f"Saved {args.output}; held-out NLL {initial_loss:.4f} -> {best_loss:.4f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--data", type=Path, required=True, help="Dataset prefix (without .csv/.yaml)"
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--components", type=int, default=8)
    parser.add_argument("--hidden", type=int, default=96)
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--batch", type=int, default=256)
    parser.add_argument("--learning-rate", type=float, default=0.001)
    parser.add_argument("--device", choices=["cuda", "cpu"], default="cuda")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    if not (
        1 <= args.components <= 32
        and 1 <= args.hidden <= 512
        and args.epochs > 0
        and args.batch > 0
        and np.isfinite(args.learning_rate)
        and args.learning_rate > 0
    ):
        parser.error("Invalid architecture or training settings")
    train(args)


if __name__ == "__main__":
    main()
