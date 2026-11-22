"""Estimators for the tracking analysis (NumPy only).

- robust straight-line fits (iteratively reweighted least squares, Tukey biweight
  on a MAD scale) with standard errors;
- a moving-block bootstrap for confidence intervals of autocorrelated series;
- cross-correlation lag with sub-sample refinement;
- a Welch power spectrum, the dominant oscillation and its decay;
- a first-order-plus-delay fit of an input/output pair by grid search.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Sequence

import numpy as np

TUKEY_C = 4.685          # 95 % efficiency at the normal
MAD_TO_SIGMA = 1.4826


def robust_scale(residuals: np.ndarray) -> float:
    r = np.asarray(residuals, float)
    if r.size == 0:
        return float("nan")
    return float(MAD_TO_SIGMA * np.median(np.abs(r - np.median(r))))


@dataclass(frozen=True)
class LineFit:
    slope: float
    intercept: float
    slope_se: float
    intercept_se: float
    residual_std: float     # robust (MAD) scale of the residuals
    n: int                  # samples with non-zero final weight
    x_span: float           # 5-95 % range of x: how well the slope is constrained
    weights: np.ndarray

    def slope_ci(self, z: float = 1.96) -> tuple[float, float]:
        return self.slope - z*self.slope_se, self.slope + z*self.slope_se

    def intercept_ci(self, z: float = 1.96) -> tuple[float, float]:
        return self.intercept - z*self.intercept_se, self.intercept + z*self.intercept_se


def robust_line(x: Sequence[float], y: Sequence[float], *, iterations: int = 50,
                fixed_slope: float | None = None) -> LineFit:
    """Fit y = slope * x + intercept, down-weighting outliers (Tukey biweight)."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    keep = np.isfinite(x) & np.isfinite(y)
    x, y = x[keep], y[keep]
    if x.size < 3:
        raise ValueError("a line fit needs at least 3 finite samples")
    w = np.ones_like(x)
    slope, intercept = (fixed_slope or 0.0), 0.0
    for _ in range(iterations):
        previous = (slope, intercept)
        slope, intercept = _weighted_line(x, y, w, fixed_slope)
        r = y - slope*x - intercept
        scale = robust_scale(r[w > 0]) if np.any(w > 0) else 0.0
        if not scale > 0:
            scale = float(np.sqrt(np.mean(r*r))) or 1e-12
        u = r / (TUKEY_C*scale)
        w = np.where(np.abs(u) < 1, (1 - u*u)**2, 0.0)
        if np.allclose(previous, (slope, intercept), rtol=1e-10, atol=1e-14):
            break
    r = y - slope*x - intercept
    scale = robust_scale(r[w > 0])
    slope_se, intercept_se = _line_errors(x, w, scale, fixed_slope is not None)
    lo, hi = np.percentile(x, [5, 95])
    return LineFit(float(slope), float(intercept), slope_se, intercept_se, scale,
                   int(np.count_nonzero(w)), float(hi - lo), w)


def _weighted_line(x, y, w, fixed_slope):
    sw = w.sum()
    if sw <= 0:
        return (fixed_slope or 0.0), float(np.median(y))
    if fixed_slope is not None:
        return fixed_slope, float(np.sum(w*(y - fixed_slope*x)) / sw)
    mx, my = np.sum(w*x)/sw, np.sum(w*y)/sw
    sxx = np.sum(w*(x - mx)**2)
    if sxx <= 0:
        return 0.0, float(my)
    slope = np.sum(w*(x - mx)*(y - my)) / sxx
    return float(slope), float(my - slope*mx)


def _line_errors(x, w, scale, slope_fixed):
    """Standard errors of a weighted line with the robust residual scale."""
    sw = w.sum()
    if sw <= 0 or not math.isfinite(scale):
        return float("inf"), float("inf")
    n_eff = sw*sw / np.sum(w*w)
    if slope_fixed:
        return 0.0, float(scale / math.sqrt(n_eff))
    mx = np.sum(w*x)/sw
    sxx = np.sum(w*(x - mx)**2) / sw * n_eff
    if sxx <= 0:
        return float("inf"), float(scale / math.sqrt(n_eff))
    return float(scale / math.sqrt(sxx)), float(scale*math.sqrt(1/n_eff + mx*mx/sxx))


def least_squares(columns: Sequence[np.ndarray], y: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """Ordinary least squares y = X b: (coefficients, standard errors, residual std)."""
    X = np.column_stack([np.asarray(c, float) for c in columns])
    y = np.asarray(y, float)
    keep = np.all(np.isfinite(X), axis=1) & np.isfinite(y)
    X, y = X[keep], y[keep]
    if X.shape[0] <= X.shape[1]:
        raise ValueError("least squares needs more samples than unknowns")
    b, *_ = np.linalg.lstsq(X, y, rcond=None)
    r = y - X @ b
    sigma = float(np.sqrt(r @ r / (X.shape[0] - X.shape[1])))
    try:
        covariance = sigma**2 * np.linalg.inv(X.T @ X)
        se = np.sqrt(np.clip(np.diag(covariance), 0, None))
    except np.linalg.LinAlgError:
        se = np.full(X.shape[1], np.inf)
    return b, se, sigma


@dataclass
class RobustFit:
    coefficients: np.ndarray
    se: np.ndarray            # standard errors with the robust residual scale
    scale: float              # robust (MAD) residual scale
    n: int                    # samples with non-zero final weight
    weights: np.ndarray       # per input sample (0 for non-finite rows)


def robust_least_squares(columns: Sequence[np.ndarray], y: np.ndarray, *,
                         iterations: int = 50) -> RobustFit:
    """y = X b with Tukey-biweight reweighting (several regressors; see robust_line)."""
    X = np.column_stack([np.asarray(c, float) for c in columns])
    y = np.asarray(y, float)
    keep = np.all(np.isfinite(X), axis=1) & np.isfinite(y)
    Xk, yk = X[keep], y[keep]
    if Xk.shape[0] <= Xk.shape[1] + 2:
        raise ValueError("robust least squares needs more samples than unknowns")
    w = np.ones(yk.size)
    b = np.zeros(Xk.shape[1])
    scale = 0.0
    for _ in range(iterations):
        previous = b
        sw = np.sqrt(w)
        b, *_ = np.linalg.lstsq(Xk*sw[:, None], yk*sw, rcond=None)
        r = yk - Xk @ b
        scale = robust_scale(r[w > 0]) if np.any(w > 0) else 0.0
        if not scale > 0:
            scale = float(np.sqrt(np.mean(r*r))) or 1e-12
        u = r/(TUKEY_C*scale)
        w = np.where(np.abs(u) < 1, (1 - u*u)**2, 0.0)
        if np.allclose(previous, b, rtol=1e-10, atol=1e-14):
            break
    used = w > 0
    try:   # sandwich: s^2 (X'WX)^-1 (X'W^2X) (X'WX)^-1
        bread = np.linalg.inv((Xk*w[:, None]).T @ Xk)
        meat = (Xk*(w*w)[:, None]).T @ Xk
        covariance = scale**2*bread @ meat @ bread
        se = np.sqrt(np.clip(np.diag(covariance), 0, None))
    except np.linalg.LinAlgError:
        se = np.full(Xk.shape[1], np.inf)
    weights = np.zeros(y.size)
    weights[keep] = w
    return RobustFit(b, se, float(scale), int(np.count_nonzero(used)), weights)


# ------------------------------------------------------------------ bootstrap
def block_bootstrap(statistic: Callable[..., float], arrays: Sequence[np.ndarray], *,
                    block: int, resamples: int = 400, seed: int = 0,
                    level: float = 0.95) -> tuple[float, float]:
    """Moving-block bootstrap confidence interval of `statistic(*arrays)`.

    Blocks of `block` consecutive samples keep the autocorrelation that a plain
    bootstrap would destroy (and so would understate the uncertainty).
    """
    n = len(arrays[0])
    if n < 2*block or block < 1:
        raise ValueError("too few samples for the block bootstrap")
    rng = np.random.default_rng(seed)
    starts_max = n - block + 1
    count = math.ceil(n / block)
    values = []
    offsets = np.arange(block)
    for _ in range(resamples):
        starts = rng.integers(0, starts_max, count)
        index = (starts[:, None] + offsets).ravel()[:n]
        try:
            value = statistic(*(np.asarray(a)[index] for a in arrays))
        except (ValueError, ZeroDivisionError, FloatingPointError):
            continue
        if math.isfinite(value):
            values.append(value)
    if len(values) < resamples // 2:
        raise ValueError("the bootstrap statistic failed on most resamples")
    tail = (1 - level) / 2 * 100
    lo, hi = np.percentile(values, [tail, 100 - tail])
    return float(lo), float(hi)


# ------------------------------------------------------------------ lag
def xcorr_lag(reference: np.ndarray, delayed: np.ndarray, dt: float,
              max_lag_s: float) -> tuple[float, float]:
    """Delay (s) of `delayed` behind `reference`, and the peak correlation.

    Uniformly sampled, equal-length series; the peak is refined with a parabola
    through its neighbours. Positive: `delayed` lags `reference`.
    """
    a = np.asarray(reference, float) - np.mean(reference)
    b = np.asarray(delayed, float) - np.mean(delayed)
    n = a.size
    max_lag = min(int(round(max_lag_s / dt)), n // 2)
    norm = math.sqrt(float(a @ a) * float(b @ b))
    if norm <= 0 or max_lag < 1:
        return float("nan"), float("nan")
    lags = np.arange(-max_lag, max_lag + 1)
    corr = np.array([float(a[:n - l] @ b[l:]) if l >= 0 else float(a[-l:] @ b[:n + l])
                     for l in lags]) / norm
    i = int(np.argmax(corr))
    shift = 0.0
    if 0 < i < lags.size - 1:
        y0, y1, y2 = corr[i - 1], corr[i], corr[i + 1]
        denominator = y0 - 2*y1 + y2
        if denominator < 0:
            shift = 0.5 * (y0 - y2) / denominator
    return float((lags[i] + shift) * dt), float(corr[i])


# ------------------------------------------------------------------ spectrum
def welch(x: np.ndarray, fs: float, segment: int) -> tuple[np.ndarray, np.ndarray]:
    """One-sided power spectral density (units^2/Hz): Hann windows, 50 % overlap,
    each window's linear trend removed (slow drifts would leak into low bins)."""
    x = np.asarray(x, float)
    x = x - np.mean(x)
    segment = min(segment, x.size)
    if segment < 8:
        raise ValueError("too few samples for a spectrum")
    step = segment // 2
    window = np.hanning(segment)
    scale = 1.0 / (fs * np.sum(window**2))
    ramp = np.arange(segment) - (segment - 1)/2
    spectra = []
    for start in range(0, x.size - segment + 1, step):
        piece = x[start:start + segment]
        piece = piece - np.mean(piece)
        piece = piece - ramp*(piece @ ramp)/(ramp @ ramp)
        spectra.append(np.abs(np.fft.rfft(piece * window))**2 * scale)
    psd = np.mean(spectra, axis=0)
    psd[1:-1 if segment % 2 == 0 else None] *= 2
    return np.fft.rfftfreq(segment, 1.0 / fs), psd


@dataclass(frozen=True)
class Oscillation:
    frequency_hz: float
    amplitude: float          # sinusoid amplitude of the dominant band (same units as x)
    band_fraction: float      # share of the variance in the dominant band
    decay_ratio: float        # successive peak ratio of the band-passed signal (1 = sustained)
    log_decrement: float
    peaks: int


def dominant_oscillation(x: np.ndarray, fs: float, *, segment_s: float = 4.0,
                         min_hz: float = 0.3, max_hz: float | None = None) -> Oscillation | None:
    """The strongest spectral peak above `min_hz`, its amplitude and decay."""
    x = np.asarray(x, float)
    if x.size < 16:
        return None
    segment = max(16, min(x.size, int(round(segment_s * fs))))
    freqs, psd = welch(x, fs, segment)
    df = freqs[1] - freqs[0]
    band = (freqs >= min_hz) & (freqs <= (max_hz if max_hz is not None else fs / 2))
    # Only a genuine spectral peak (a local maximum) counts: leakage from slow
    # drifts slopes down from DC and has none.
    peak = np.zeros(psd.size, bool)
    peak[1:-1] = (psd[1:-1] > psd[:-2]) & (psd[1:-1] >= psd[2:])
    band &= peak
    if not band.any():
        return None
    i = int(np.flatnonzero(band)[np.argmax(psd[band])])
    total = float(np.sum(psd[1:]) * df)
    if total <= 0:
        return None
    lo, hi = max(i - 2, 1), min(i + 3, psd.size)
    power = float(np.sum(psd[lo:hi]) * df)
    # Peak frequency refined by the power-weighted centroid of the peak bins.
    frequency = float(np.sum(freqs[lo:hi] * psd[lo:hi]) / np.sum(psd[lo:hi]))
    amplitude = math.sqrt(2 * power)
    filtered = bandpass(x, fs, frequency * 0.7, frequency * 1.3)
    ratio, decrement, count = decay(filtered, fs, frequency)
    return Oscillation(frequency, amplitude, power / total, ratio, decrement, count)


def bandpass(x: np.ndarray, fs: float, lo_hz: float, hi_hz: float) -> np.ndarray:
    """Zero-phase FFT band-pass (rectangular in frequency, with mean removed)."""
    x = np.asarray(x, float) - np.mean(x)
    spectrum = np.fft.rfft(x)
    freqs = np.fft.rfftfreq(x.size, 1.0 / fs)
    spectrum[(freqs < lo_hz) | (freqs > hi_hz)] = 0
    return np.fft.irfft(spectrum, x.size)


def decay(x: np.ndarray, fs: float, frequency_hz: float) -> tuple[float, float, int]:
    """(median successive peak ratio, logarithmic decrement, peaks) of a narrow-band signal."""
    gap = max(1, int(0.6 * fs / frequency_hz))
    peaks = []
    i = 1
    while i < x.size - 1:
        if x[i] > 0 and x[i] >= x[i - 1] and x[i] >= x[i + 1]:
            peaks.append(x[i])
            i += gap
        else:
            i += 1
    peaks = np.array(peaks)
    edge = max(1, peaks.size // 10)          # FFT edge effects at both ends
    inner = peaks[edge:-edge] if peaks.size > 2*edge + 2 else peaks
    if inner.size < 3 or np.any(inner <= 0):
        return float("nan"), float("nan"), int(peaks.size)
    ratios = inner[1:] / inner[:-1]
    ratio = float(np.exp(np.median(np.log(ratios))))
    return ratio, float(-math.log(ratio)), int(peaks.size)


# ------------------------------------------------------------------ plant fit
@dataclass(frozen=True)
class FirstOrderFit:
    delay_s: float
    tau_s: float
    gain: float
    rms: float          # residual rms (output units)
    r2: float           # share of output variance explained
    n: int


def first_order_response(u: np.ndarray, dt: float, delay_steps: int, tau_s: float) -> np.ndarray:
    """Unit-gain discrete first-order lag (exact for a held input) after a delay."""
    u = np.asarray(u, float)
    delayed = np.concatenate([np.full(delay_steps, u[0]), u[:u.size - delay_steps]]) if delay_steps else u
    if tau_s <= 0:
        return delayed.copy()
    # y[n] = a y[n-1] + (1 - a) x[n], started at rest on x[0]: a convolution with
    # the impulse response (1 - a) a^k, truncated where a^k < 1e-12.
    a = math.exp(-dt / tau_s)
    length = max(1, min(delayed.size + 1, int(math.ceil(math.log(1e-12) / math.log(a))) if a > 0 else 1))
    h = (1 - a) * a ** np.arange(length)
    h /= h.sum()
    padded = np.concatenate([np.full(length, delayed[0]), delayed])
    return np.convolve(padded, h)[length:length + delayed.size]


def fit_first_order_delay(u: np.ndarray, y: np.ndarray, dt: float, *,
                          max_delay_s: float = 0.04, max_tau_s: float = 0.2,
                          tau_step_s: float = 0.002, segments: Sequence[slice] | None = None
                          ) -> FirstOrderFit:
    """Grid search of pure delay and time constant; least-squares gain for each.

    `segments` (slices of contiguous samples) let the fit skip gaps; each segment
    starts its filter from its own first sample.
    """
    u, y = np.asarray(u, float), np.asarray(y, float)
    segments = list(segments) if segments is not None else [slice(0, u.size)]
    best = None
    for delay in range(int(round(max_delay_s / dt)) + 1):
        for tau in np.arange(0.0, max_tau_s + 1e-12, tau_step_s):
            modelled, measured = [], []
            for seg in segments:
                if seg.stop - seg.start <= delay + 2:
                    continue
                modelled.append(first_order_response(u[seg], dt, delay, tau)[delay:])
                measured.append(y[seg][delay:])
            if not modelled:
                continue
            m, z = np.concatenate(modelled), np.concatenate(measured)
            mm = float(m @ m)
            if mm <= 0:
                continue
            gain = float(m @ z) / mm
            r = z - gain*m
            sse = float(r @ r)
            if best is None or sse < best[0]:
                best = (sse, delay, float(tau), gain, z)
    if best is None:
        raise ValueError("too few samples for a first-order fit")
    sse, delay, tau, gain, z = best
    variance = float(np.sum((z - z.mean())**2))
    return FirstOrderFit(delay*dt, tau, gain, math.sqrt(sse / z.size),
                         1 - sse/variance if variance > 0 else float("nan"), int(z.size))


def contiguous(mask: np.ndarray, minimum: int = 1) -> list[slice]:
    """Slices of consecutive True values, at least `minimum` long."""
    mask = np.asarray(mask, bool)
    edges = np.diff(np.concatenate([[0], mask.astype(int), [0]]))
    starts, stops = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
    return [slice(int(a), int(b)) for a, b in zip(starts, stops) if b - a >= minimum]
