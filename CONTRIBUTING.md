# Contributing

Useful contributions are reproducible bug reports, new scenarios with a physical motivation, and stronger baselines.

1. `scripts/build.sh` builds everything, `scripts/test.sh` runs all checks. Both must pass.
2. Tune on development seeds only (`--split dev`). Never use the held-out split to choose a parameter.
3. A change that affects results needs a new run of `scripts/benchmark.sh`, and all numbers in the README have to follow it. Do not change `benchmarks/criteria.json` to improve a result.
4. State what gets worse, too.
