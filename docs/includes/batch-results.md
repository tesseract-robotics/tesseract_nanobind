### One million inputs per call

| Operation | Inputs | Loop | Batch | Gain | C++ | Δ [Q1, Q3] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `calcFwdKin_each` | 1,000,000 | 3.493 s | 0.625 s | 5.59× | 0.587 s | +1.8% [-9.5, +15.6] |
| `calcJacobian_each` | 1,000,000 | 2.420 s | 0.820 s | 2.95× | 0.802 s | +3.8% [-2.2, +11.4] |
| `calcInvKin_each` one seed | 1,000,000 | 6.588 s | 1.627 s | 4.05× | 1.385 s | +15.4% [+9.2, +42.4] |
| `Isometry3d.apply_points` | 1,000,000 | 0.973 s | 3.34 ms | 291.68× | 2.84 ms | +15.2% [+7.9, +31.4] |

### Kinematics by batch size

| Operation | Inputs | Loop | Batch | Gain | C++ | Δ [Q1, Q3] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `calcFwdKin_each` | 1 | 3.23 µs | 1.75 µs | 1.85× | 0.71 µs | +147.0% [+132.3, +157.7] |
| `calcInvKin_each` one seed | 1 | 6.42 µs | 2.58 µs | 2.48× | 0.92 µs | +177.4% [+175.7, +187.6] |
| `calcJacobian_each` | 1 | 2.56 µs | 1.83 µs | 1.40× | 0.77 µs | +135.9% [+121.8, +146.6] |
| `calcFwdKin_each` | 16 | 41.85 µs | 8.48 µs | 4.94× | 7.29 µs | +16.3% [+15.3, +17.8] |
| `calcInvKin_each` one seed | 16 | 76.21 µs | 16.23 µs | 4.70× | 13.71 µs | +18.1% [+17.5, +19.4] |
| `calcJacobian_each` | 16 | 31.04 µs | 12.17 µs | 2.55× | 10.92 µs | +10.8% [+9.8, +11.6] |
| `calcFwdKin_each` | 128 | 327.62 µs | 59.62 µs | 5.49× | 57.62 µs | +3.5% [+3.1, +4.2] |
| `calcInvKin_each` one seed | 128 | 581.44 µs | 122.75 µs | 4.74× | 113.83 µs | +6.8% [+5.4, +8.4] |
| `calcJacobian_each` | 128 | 241.90 µs | 91.40 µs | 2.65× | 88.71 µs | +2.7% [+2.2, +3.2] |
| `calcFwdKin_each` | 1,000 | 2.57 ms | 461.25 µs | 5.56× | 448.71 µs | +2.5% [+1.6, +4.2] |
| `calcInvKin_each` one seed | 1,000 | 4.88 ms | 1.15 ms | 4.23× | 1.07 ms | +7.3% [+6.3, +8.9] |
| `calcJacobian_each` | 1,000 | 1.88 ms | 692.62 µs | 2.72× | 680.15 µs | +1.7% [+1.3, +2.2] |
| `calcInvKin_each` seed per pose | 1,000 | 4.72 ms | 1.20 ms | 3.95× | 1.08 ms | +10.6% [+8.3, +13.1] |
| `calcJacobian_each` point | 1,000 | 2.95 ms | 1.44 ms | 2.05× | 1.44 ms | +0.6% [+0.2, +1.1] |
| `calcJacobian_each` relative | 1,000 | 4.03 ms | 1.94 ms | 2.08× | 1.92 ms | +0.5% [-14.2, +1.4] |
| `calcJacobian_each` relative point | 1,000 | 3.43 ms | 1.93 ms | 1.78× | 1.90 ms | +0.6% [+0.0, +4.3] |
| `calcManipulabilityVolume_each` | 1,000 | 4.29 ms | 3.91 ms | 1.10× | 3.83 ms | +1.8% [+0.8, +19.5] |
| `link_transforms_batch` | 1,000 | 3.69 ms | 1.18 ms | 3.13× | 1.15 ms | +2.2% [+1.9, +3.1] |

### Rigid transforms and vectors

| Operation | Inputs | Loop | Batch | Gain | C++ | Δ [Q1, Q3] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `Isometry3d.apply_points` | 1,000 | 797.94 µs | 2.17 µs | 368.22× | 0.88 µs | +136.7% [+104.3, +205.0] |
| `Isometry3d.apply_directions` | 1,000 | 801.35 µs | 1.65 µs | 486.85× | 0.83 µs | +97.5% [+74.5, +129.5] |
| `Isometry3d.compose_each` | 1,000 | 1.90 ms | 24.17 µs | 78.51× | 12.46 µs | +90.6% [+86.8, +99.4] |
| `Isometry3d.precompose_each` | 1,000 | 2.00 ms | 24.48 µs | 81.71× | 12.50 µs | +93.4% [+88.4, +107.3] |
| `apply_directions_each` | 1,000 | 2.13 ms | 16.02 µs | 133.15× | 10.35 µs | +50.1% [+45.7, +58.7] |
| `orthonormality_residual_each` | 1,000 | 994.79 µs | 6.60 µs | 150.63× | 4.40 µs | +30.3% [+26.9, +87.6] |
| `rotation_determinant_each` | 1,000 | 915.12 µs | 2.35 µs | 388.67× | 1.60 µs | +42.1% [+15.8, +97.1] |
| `norm_each` | 1,000 | 877.19 µs | 1.42 µs | 619.26× | 0.71 µs | +91.5% [+86.7, +124.8] |

### Signed distance fields

| Operation | Inputs | Loop | Batch | Gain | C++ | Δ [Q1, Q3] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `createDiscreteSignedDistanceField` | 4,096 | 6.07 ms | 125.77 µs | 48.23× | 20.04 µs | +530.2% [+454.7, +642.4] |
| `createSignedDistanceField` | 4,096 | 6.18 ms | 112.69 µs | 54.86× | 15.71 µs | +593.7% [+449.3, +820.1] |

### Contact managers and result arrays

| Operation | Inputs | Loop | Batch | Gain | C++ | Δ [Q1, Q3] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `DiscreteContactManager.setCollisionObjectsTransform` | 8 | 13.46 µs | 2.71 µs | 4.97× | 1.21 µs | +124.1% [+117.0, +133.9] |
| `ContinuousContactManager.setCollisionObjectsTransform` | 8 | 14.35 µs | 2.08 µs | 6.89× | 0.33 µs | +524.7% [+500.6, +549.8] |
| `ContactResultMap.to_arrays` | 478 | — | 20.75 µs | — | 18.52 µs | +11.8% [+10.9, +12.9] |
| `ContactResultVector.to_arrays` | 478 | — | 20.52 µs | — | 18.46 µs | +13.2% [+11.5, +17.0] |
| `DiscreteContactManager.contactTest_each` 1 worker, compact | 256 | 1.58 ms | 850.04 µs | 1.86× | 766.17 µs | +4.8% [-3.7, +11.4] |
| `ContactTestEach.run` 1 worker, compact | 256 | 1.45 ms | 657.00 µs | 2.20× | 634.52 µs | +3.3% [-0.3, +6.5] |
| `DiscreteContactManager.contactTest_each` 1 worker, full | 256 | 1.39 ms | 715.12 µs | 1.95× | 698.73 µs | +1.8% [+0.1, +5.3] |
| `ContactTestEach.run` 1 worker, full | 256 | 1.45 ms | 652.04 µs | 2.22× | 639.48 µs | +1.0% [-1.0, +5.2] |
| `ContinuousContactManager.contactTest_each` 1 worker | 256 | 10.63 ms | 4.78 ms | 2.22× | 4.74 ms | +1.5% [-6.3, +9.6] |
| `DiscreteContactManager.contactTest_each` 4 workers, compact | 256 | 2.37 ms | 1.83 ms | 1.30× | 1.46 ms | +1.6% [-38.7, +86.6] |
| `ContactTestEach.run` 4 workers, compact | 256 | 2.29 ms | 1.18 ms | 1.94× | 1.21 ms | -24.8% [-57.1, +125.9] |
| `DiscreteContactManager.contactTest_each` 4 workers, full | 256 | 2.13 ms | 2.58 ms | 0.83× | 1.74 ms | +46.0% [-31.4, +125.0] |
| `ContactTestEach.run` 4 workers, full | 256 | 1.86 ms | 941.15 µs | 1.97× | 751.25 µs | +23.1% [-11.4, +145.4] |
| `ContinuousContactManager.contactTest_each` 4 workers | 256 | 11.61 ms | 3.76 ms | 3.08× | 3.20 ms | +10.1% [-20.5, +42.7] |

### Joint positions to contacts

| Operation | Inputs | Loop | Batch | Gain | Prepared Python | Prepared C++ | Prepared Δ [Q1, Q3] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `Robot.contacts_each` 1 worker | 256 | 7.77 ms | 1.73 ms | 4.50× | 1.35 ms | 1.24 ms | +8.2% [+4.5, +11.3] |
| `Robot.contacts_each` 4 workers | 256 | 10.89 ms | 2.28 ms | 4.79× | 1.55 ms | 1.70 ms | -4.6% [-25.2, +35.2] |

### Independent planning requests

| Operation | Inputs | Loop | Batch | Gain | Prepared Python | Prepared C++ | Prepared Δ [Q1, Q3] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `TaskComposer.plan_each` TrajOptPipeline | 1 | 0.548 s | 0.547 s | 1.00× | 0.548 s | 0.541 s | -2.1% [-7.1, +9.5] |
| `TaskComposer.plan_each` TrajOptPipeline | 4 | 2.075 s | 0.554 s | 3.74× | 0.535 s | 0.563 s | -6.7% [-12.8, +17.4] |
| `TaskComposer.plan_each` OMPLPipeline | 1 | 0.489 s | 0.488 s | 1.00× | 0.498 s | 0.485 s | +0.3% [-10.3, +11.8] |
| `TaskComposer.plan_each` OMPLPipeline | 4 | 2.103 s | 0.522 s | 4.03× | 0.480 s | 0.496 s | -1.9% [-10.3, +5.5] |
