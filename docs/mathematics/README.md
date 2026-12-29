# Mathematics reading guide

[Repository guide](../GUIDE.md) · [Experiment sequence](../README.md)

| Question | Code | Worked example |
|---|---|---|
| How is the local frame initialized? | [Gravity and bias](../../openvio_slam/imu/initializer.py) | [Static calibration](../experiments/05-imu/calibration.md) |
| How does attitude uncertainty reach the clones? | [Right-error state](../../openvio_slam/estimator/state.py) | [Covariance and Jacobians](../experiments/03-msckf/consistency.md) |
| How do features correct the state? | [MSCKF](../../openvio_slam/estimator/msckf.py) | [Visual updates](../experiments/03-msckf/consistency.md) |
| What can a stop constrain? | [Motion detector](../../openvio_slam/constraints/zupt.py) | [Heading drift](../experiments/10-heading/drift.md) |
| Where does metric scale come from? | [Velocity observer](../../openvio_slam/estimator/visual_velocity.py) | [Scale and motion](../experiments/08-scale/motion.md) |
| When is depth usable? | [Triangulator](../../openvio_slam/map/triangulator.py) | [Depth tests](../benchmarks/indoor15/profile.md) |

The estimator uses a local gravity-aligned frame. Startup yaw is
relative. The board audit aligns the first poses rigidly without
fitting a scale. A velocity observation at rest does not independently
measure heading.

## References

| # | Paper | Role in codebase |
|:---:|:---|:---|
| 1 | Mourikis & Roumeliotis, *MSCKF*, ICRA 2007 · [PDF](https://intra.ece.ucr.edu/~mourikis/tech_reports/TR_MSCKF.pdf) | Core filter — `estimator/msckf.py` |
| 2 | Forster et al., *On-Manifold Preintegration*, TRO 2017 · [arXiv](https://arxiv.org/abs/1512.02363) | IMU integration — `imu/preintegrator.py` |
| 3 | Sola et al., *Micro Lie Theory*, 2018 · [arXiv](https://arxiv.org/abs/1812.01537) | SO(3) math — `utils/so3.py` |
| 4 | Gálvez-López & Tardos, *DBoW2*, TRO 2012 | Loop closure — `loop_closure/vocabulary.py` |
| 5 | Grisetti et al., *Graph-Based SLAM*, ITSM 2010 | Pose graph — `loop_closure/pose_graph.py` |
| 6 | Rublee et al., *ORB*, ICCV 2011 | Features — `frontend/orb_extractor.py` |
| 7 | Hartley & Zisserman, *MVG* Ch.12 | Triangulation — `map/triangulator.py` |
