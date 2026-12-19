# C++ Examples

## 07 · Franka Panda Reactive Visual Gaze + Hard Range Corridor ([`07_panda_gaze_mpc.cpp`](07_panda_gaze_mpc.cpp))

Causal reactive visual tracking of a stochastic 3D target (`PinocchioDynamics` + `CostTerm::Custom` Gauss–Newton optical aiming + hard `HPIPM` nonlinear `[0.28, 0.44] m` stand-off corridor path constraints):

![7-DOF Franka Panda Reactive Gaze & Range Corridor](panda_gaze.gif)

```bash
cmake --preset ct && cmake --build --preset ct --target ct_ex_07_panda_gaze
./build/ct/ct_ex_07_panda_gaze
```
