"""Tracking-analysis estimators on synthetic signals with known answers."""
import math
import unittest

import numpy as np

from eo_debug.analysis import estimators as est


class RobustLine(unittest.TestCase):
    def test_recovers_slope_and_intercept_despite_outliers(self):
        rng = np.random.default_rng(1)
        x = np.linspace(-0.6, 0.6, 600)
        y = 1.37*x + 0.004 + rng.normal(0, 0.001, x.size)
        y[::25] += rng.normal(0, 0.2, y[::25].size)        # 4 % gross outliers
        fit = est.robust_line(x, y)
        self.assertAlmostEqual(fit.slope, 1.37, delta=4*fit.slope_se)
        self.assertAlmostEqual(fit.intercept, 0.004, delta=4*fit.intercept_se)
        self.assertLess(fit.slope_se, 1e-3)
        self.assertAlmostEqual(fit.residual_std, 0.001, delta=0.0002)
        self.assertLess(fit.n, x.size)                      # outliers got zero weight
        lo, hi = fit.slope_ci()
        self.assertTrue(lo < 1.37 < hi)

    def test_negative_slope_and_fixed_slope(self):
        x = np.linspace(-1, 1, 50)
        fit = est.robust_line(x, -0.5*x + 2)
        self.assertAlmostEqual(fit.slope, -0.5, places=9)
        fixed = est.robust_line(x, x + 3, fixed_slope=1.0)
        self.assertAlmostEqual(fixed.intercept, 3.0, places=9)
        with self.assertRaises(ValueError):
            est.robust_line([1, 2], [1, 2])

    def test_least_squares(self):
        rng = np.random.default_rng(2)
        a, b = rng.normal(size=400), rng.normal(size=400)
        y = 0.9*a - 0.2*b + 0.05 + rng.normal(0, 0.01, 400)
        coefficients, se, sigma = est.least_squares([a, b, np.ones(400)], y)
        np.testing.assert_allclose(coefficients, [0.9, -0.2, 0.05], atol=5e-3)
        self.assertTrue(np.all(se < 2e-3))
        self.assertAlmostEqual(sigma, 0.01, delta=0.002)


class Bootstrap(unittest.TestCase):
    def test_block_bootstrap_interval_covers_the_mean_of_an_autocorrelated_series(self):
        rng = np.random.default_rng(3)
        noise = np.convolve(rng.normal(size=3000), np.ones(30)/30, mode='same')
        x = 2.0 + noise
        lo, hi = est.block_bootstrap(np.mean, [x], block=100, resamples=300)
        self.assertTrue(lo < 2.0 < hi)
        naive = 1.96*np.std(x)/math.sqrt(x.size)
        self.assertGreater(hi - lo, 2*naive)     # wider than the independent-sample interval


class Lag(unittest.TestCase):
    def test_lag_of_a_delayed_signal(self):
        dt = 0.008
        t = np.arange(0, 30, dt)
        rng = np.random.default_rng(4)
        reference = np.convolve(rng.normal(size=t.size), np.ones(40)/40, mode='same')
        delayed = np.interp(t - 0.052, t, reference)
        lag, peak = est.xcorr_lag(reference, delayed, dt, 0.3)
        self.assertAlmostEqual(lag, 0.052, delta=0.003)
        self.assertGreater(peak, 0.95)
        lag, _ = est.xcorr_lag(delayed, reference, dt, 0.3)
        self.assertAlmostEqual(lag, -0.052, delta=0.003)


class Spectrum(unittest.TestCase):
    def test_sustained_oscillation_frequency_and_amplitude(self):
        fs = 125.0
        t = np.arange(0, 40, 1/fs)
        rng = np.random.default_rng(5)
        x = 0.003*np.sin(2*math.pi*1.6*t) + rng.normal(0, 0.0005, t.size)
        osc = est.dominant_oscillation(x, fs)
        self.assertAlmostEqual(osc.frequency_hz, 1.6, delta=0.05)
        self.assertAlmostEqual(osc.amplitude, 0.003, delta=0.0004)
        self.assertGreater(osc.band_fraction, 0.8)
        self.assertAlmostEqual(osc.decay_ratio, 1.0, delta=0.05)

    def test_decaying_oscillation(self):
        fs = 125.0
        t = np.arange(0, 10, 1/fs)
        x = np.exp(-0.4*t)*np.sin(2*math.pi*2.0*t)
        osc = est.dominant_oscillation(x, fs, segment_s=10)
        self.assertAlmostEqual(osc.frequency_hz, 2.0, delta=0.15)
        # Per period the envelope falls by exp(-0.4 / 2.0) = 0.819.
        self.assertAlmostEqual(osc.decay_ratio, math.exp(-0.2), delta=0.04)
        self.assertAlmostEqual(osc.log_decrement, 0.2, delta=0.05)

    def test_welch_parseval(self):
        fs = 100.0
        x = np.random.default_rng(6).normal(0, 2.0, 20000)
        freqs, psd = est.welch(x, fs, 512)
        self.assertAlmostEqual(float(np.sum(psd)*(freqs[1]-freqs[0])), 4.0, delta=0.2)


class FirstOrder(unittest.TestCase):
    def test_recovers_delay_tau_and_gain(self):
        dt = 0.008
        rng = np.random.default_rng(7)
        steps = np.repeat(rng.uniform(-1, 1, 60), 50)       # held random steps
        y = 0.85*est.first_order_response(steps, dt, 3, 0.05) + rng.normal(0, 0.002, steps.size)
        fit = est.fit_first_order_delay(steps, y, dt)
        self.assertAlmostEqual(fit.delay_s, 0.024, places=6)
        self.assertAlmostEqual(fit.tau_s, 0.05, delta=0.004)
        self.assertAlmostEqual(fit.gain, 0.85, delta=0.01)
        self.assertGreater(fit.r2, 0.99)

    def test_response_matches_the_recursion(self):
        dt, tau = 0.008, 0.03
        u = np.random.default_rng(8).normal(size=300)
        a = math.exp(-dt/tau)
        state, expected = u[0], []
        for value in u:
            state = a*state + (1-a)*value
            expected.append(state)
        np.testing.assert_allclose(est.first_order_response(u, dt, 0, tau), expected, atol=1e-10)

    def test_segments_and_contiguous(self):
        mask = np.array([0, 1, 1, 1, 0, 1, 1, 0, 1], bool)
        self.assertEqual(est.contiguous(mask), [slice(1, 4), slice(5, 7), slice(8, 9)])
        self.assertEqual(est.contiguous(mask, minimum=2), [slice(1, 4), slice(5, 7)])


if __name__ == '__main__':
    unittest.main()
