# Contributing

Start with the [repository guide](docs/GUIDE.md) and [software checks](docs/getting-started/README.md).
Keep experiments reproducible with one focused change per commit.

1. Run the relevant tests and the full software suite. Keep hardware-only programs separate from test discovery.
2. For estimator changes, record the base and candidate commits, profile, rig, input, CPU environment and common timestamps. Explain any regression.
3. For a new report, include the problem, hypothesis, math, procedure, before/after results, compute cost, limitations and reproduction commands. Link it from [the experiment index](docs/README.md).
4. Update the guide and command examples with any path or interface change. Exclude personal recordings, keys and generated output.
5. In the pull request describe which checks ran on software, on a laptop with sensors or on the target Pi.

The root [LICENSE](LICENSE) contains Apache 2.0 while the existing
package metadata names MIT. Maintainers need to reconcile that discrepancy.
This reorganization leaves both unchanged.
