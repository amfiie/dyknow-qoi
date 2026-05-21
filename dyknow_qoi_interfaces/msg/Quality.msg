# Quality.msg — Gaussian quality observation from a CU output stream
#
# Published by QualityAggregator on /quality_observations.
# Consumed by ConfigurationManagerExtended to update per-target Kalman filters.
#
# All fields follow de Leng's Gaussian stream constraint: mean + stddev.
# This matches the dyknow_interfaces NormalStochasticMsg convention.

string target_label           # matches QualitySpec::target_label

# Tier 0 — computed automatically from header.stamp and message rate
float64 latency_mean_ms       # end-to-end latency mean (header.stamp delta, ms)
float64 latency_stddev_ms     # jitter (rolling std dev of latency, ms)
float64 throughput_mean_hz    # message rate mean (Hz)
float64 throughput_stddev_hz  # rate stability (std dev of rate, Hz)

# Tier 1 / 2 — filled by registered QualityExtractor (or NaN if unavailable)
float64 accuracy_mean         # normalised quality score [0, 1]; NaN = no extractor
float64 accuracy_stddev       # measurement noise std dev for Kalman R; default 0.1

builtin_interfaces/Time stamp
