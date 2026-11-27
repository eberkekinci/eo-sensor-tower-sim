# Apache ECharts (vendored)

The tracking report (`scripts/analyze_tracking.py`, `report.html`) inlines this
file so reports open offline. Never edit these files by hand: replace them from a
new verified npm tarball and update this README and its hashes together
(`tests/test_third_party.py` checks the SHA-256 below).

| | |
|---|---|
| Package | `echarts` 6.1.0 (npm, published 2026-05-19) |
| Source | https://registry.npmjs.org/echarts/-/echarts-6.1.0.tgz |
| Tarball integrity (npm `dist.integrity`) | `sha512-q0yaFPggC9FUdsWH4blavRWFmxdrIodbkoKNAjJudAI6CA9gNPxHtV2RcZNEepZVlk4yvBYkOkbk6HIVpIyHZA==` |
| Vendored on | 2026-11-22 |
| License | Apache-2.0 (`LICENSE`, `NOTICE`); embedded d3.js parts BSD-3-Clause (`LICENSE-d3`) |

| File | From the tarball | SHA-256 |
|---|---|---|
| `echarts.min.js` | `package/dist/echarts.min.js` | `b66b25aeb4df84e33199dc21694014d336d222cbd9deb0e5a7c14bd6aa0d0fd0` |
| `LICENSE` | `package/LICENSE` | `634293835b43a6dd2094fa39182a3d9a6b9ca43b7fdb9ac354e8037af2a3093a` |
| `NOTICE` | `package/NOTICE` | `d491d358344f842685c1b1585970999db65fe30ecf7ef3867af8814f4016c016` |
| `LICENSE-d3` | `package/licenses/LICENSE-d3` | `e1211892da0b0e0585b7aebe8f98c1274fba15bafe47fa1f4ee8a7a502c06304` |

`.gitattributes` marks these files `-text`, so every checkout keeps the exact bytes.
