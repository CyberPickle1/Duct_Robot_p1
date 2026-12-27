"""Reading and writing planned routes (compressed NumPy archives)."""

import numpy as np


def save_route(path, route, targets):
    """Save a single-floor route and its targets, both as (N, 2) cell indices."""
    np.savez_compressed(path, route=np.asarray(route, dtype=np.int32),
                        targets=np.asarray(targets, dtype=np.int32))


def load_route(path):
    with np.load(path) as data:
        return data['route'], data['targets']
