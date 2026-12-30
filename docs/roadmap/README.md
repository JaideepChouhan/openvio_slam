# Milestones and open issues

[Guide](../GUIDE.md) · [Current acceptance criteria](../benchmarks/indoor15/profile.md)

These are proposed milestones. They do not assign release tags.

| Goal | Evidence needed |
|---|---|
| Reliable acquisition | Repeat long IMU and camera runs through movement and power cycles. Retest under motor vibration separately. |
| Calibrated Indoor15 | Validate [scale continuity and fallback](../experiments/11-turns/reacquisition.md) on a fresh live sequence with measured turns, stops and translations. Check how long position keeps correcting after each stop. |
| Consistent odometry | On both moving board runs reach ≤3 cm position RMS, ≤3 cm endpoint error and ≤2° attitude RMS. Test a scene with the board masked from tracking. |
| Pi 5 deployment | Run the complete 15 FPS stack for 15 minutes with one dashboard client. Target two mean cores, below three at p95 and ≤512 MiB PSS without sustained growth or throttling. |
| Reliable mapping | Measure repeatable depth accuracy over distance bands before increasing the point budget or frame rate. |
| Full SLAM | Integrate persistent landmarks, loop verification, pose graph updates and relocalization. Check for false loop matches. |
| Navigation | Validate obstacle sensing, localization loss handling and stopping before supervised powered trials. |

The main blockers are accumulated heading error, inconsistent returns
to the start, latency spikes in natural scenes and unmeasured Pi load.
Keep the current sensor, feature and clone budgets fixed while isolating
one change at a time.
