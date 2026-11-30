"""Numerical gradient checks prevent training silently exporting an invalid model."""

import importlib.util
from pathlib import Path
import numpy as np

spec = importlib.util.spec_from_file_location(
    "train_mdn", Path(__file__).parents[1] / "scripts/train_mdn.py"
)
training = importlib.util.module_from_spec(spec)
spec.loader.exec_module(training)


def test_mdn_gradients():
    rng = np.random.default_rng(7)
    components, dof, hidden = 2, 3, 4
    parameters = [
        rng.normal(0, 0.1, (hidden, 9)),
        rng.normal(0, 0.1, hidden),
        rng.normal(0, 0.1, (components * (1 + 2 * dof), hidden)),
        rng.normal(0, 0.1, components * (1 + 2 * dof)),
    ]
    x, y = rng.normal(size=(5, 9)), rng.uniform(-1, 1, size=(5, dof))
    loss, gradients = training.loss_and_grad(parameters, x, y, components)
    assert np.isfinite(loss)
    for parameter, gradient in zip(parameters, gradients):
        for index in np.ndindex(parameter.shape):
            original = parameter[index]
            parameter[index] = original + 1e-6
            plus, _ = training.loss_and_grad(parameters, x, y, components)
            parameter[index] = original - 1e-6
            minus, _ = training.loss_and_grad(parameters, x, y, components)
            parameter[index] = original
            np.testing.assert_allclose(
                gradient[index], (plus - minus) / 2e-6, atol=1e-7, rtol=1e-5
            )
