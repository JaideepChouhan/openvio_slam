# Repository migration log

Starting point [bb97a1a](https://github.com/JaideepChouhan/openvio_slam/tree/bb97a1a).
Use this snapshot for the exact paths in older notes. Each phase has
its own commit. The estimator, camera calibration and Indoor15 limits
are held fixed throughout this migration.

## Phase 1 · Separate source and generated output

Removed 302 of 503 tracked files from the index. These were colcon build,
install and log trees, Python caches and egg metadata. Local copies
remain available. The ignore rules also cover future local bags and
replay traces. Existing tracked reference data stays versioned.
History is intact, so the change reduces checkout clutter without
shrinking old Git objects.

The pre-migration check uses ROS 2 Jazzy, the recorded December 29
Indoor15 sideways run, the Uno/phone rig, one native math thread,
250 ms replay warmup and map tracing. No real serial port is needed.

## Phase 2 · Collect the learning material

Moved the 22 root reports and guides, five original design files and
seven figures into [the documentation library](README.md). The reference
checkout passed 237 Python tests. Its 72.92 s sideways replay produced
1,039 state samples and 1,172 map admissions with zero resets. The
recording and reference trace remain local.

## Phase 3 · Create a starting point

The [landing page](../README.md) links the [repository guide](GUIDE.md),
installation, live run, offline replay, architecture, math, wiring and
milestones. The previous README is available in the starting revision.
The external camera bridge dependency and inconsistent license metadata
are now explicit. No runtime behavior changed.

## Phase 4 · Group utilities and firmware

The [tool directory](../tools/README.md) lists the four stable commands
and six groups. Supporting commands now include the group in their
filesystem path. Existing flat Python imports still work. The sketch
moved to [firmware](../firmware/README.md) with its guard header.
The two files are byte-identical to the originals. Updated reports point
to current paths. Historical documents retain legacy command examples.

A clean staged checkout passed 237 Python tests, the Node phone scheduler,
both native firmware tests and 14 CLI help checks. No board was flashed.

## Phase 5 · Separate automatic and hardware tests

The [test guide](../tests/README.md) explains unit, integration, regression
and hardware checks. The two copies of the serial probe now share one
implementation. Importing the old tool path no longer opens the Uno.
The [workflow](../.github/workflows/ci.yml) builds on Jazzy, inspects launch
arguments and uses the same software checks as a local checkout.
It needs neither robot access nor private recordings.
