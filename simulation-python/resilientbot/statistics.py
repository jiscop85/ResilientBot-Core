"""The few statistics that the evaluation needs."""

from math import comb, sqrt

import numpy as np


def wilson(k, n, z=1.959964):
    """95 % interval of a share."""
    if n == 0:
        return 0.0, 1.0
    p, d = k / n, 1 + z * z / n
    middle, half = (p + z * z / (2 * n)) / d, z / d * sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return max(0.0, middle - half), min(1.0, middle + half)


def mcnemar(a, b):
    """Exact two-sided test whether paired outcomes a and b succeed equally often."""
    a, b = np.asarray(a, bool), np.asarray(b, bool)
    only_a, only_b = int(np.sum(a & ~b)), int(np.sum(b & ~a))
    n = only_a + only_b
    if n == 0:
        return 1.0
    return min(1.0, 2 * sum(comb(n, i) for i in range(min(only_a, only_b) + 1)) / 2**n)


def holm(p):
    """Holm's correction for many tests at once."""
    p = np.asarray(p, float)
    order, out, worst = np.argsort(p), np.empty(len(p)), 0.0
    for rank, i in enumerate(order):
        worst = max(worst, min(1.0, (len(p) - rank) * p[i]))
        out[i] = worst
    return out


def median_ratio(a, b, seed=0, rounds=4000):
    """Median of the paired ratios b / a with a bootstrap interval over the pairs."""
    r = np.log(np.asarray(b, float) / np.asarray(a, float))
    draws = np.random.default_rng(seed).integers(0, len(r), (rounds, len(r)))
    low, high = np.percentile(np.median(r[draws], 1), [2.5, 97.5])
    return float(np.exp(np.median(r))), float(np.exp(low)), float(np.exp(high))
