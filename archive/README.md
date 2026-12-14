# Archived Legacy Control Toolbox (`ct_core` & `ct_optcon`)

This directory holds the retired v3-era fixed-dimension C++ template packages and equivalence test:

- `ct_core/` — superseded by `ct/` (`ct::ct`, runtime-sized Eigen + zero-malloc workspaces + `ct/include/ct/geometry.hpp` + `QuantizationNoise`).
- `ct_optcon/` — superseded by `ct/` (`ct::GNMS`, `ct::GnmsMPC`, `ct::ILQR`, `ct::MPC`, `ct::DmsSolver`, `ct::DisturbanceObserver`, `ct::ExtendedKalmanFilter`, `ct::UnscentedKalmanFilter`).
- `ct_dyn_equivalence_test.cpp` — legacy-vs-v4 numerical equivalence test.

> **Note on `MpcTimeKeeper` / `MpcTimeHorizon`:** Intentionally not ported. Auditing the legacy implementation (`archive/ct_optcon/include/ct/optcon/mpc/`) revealed horizon-mode termination bugs (`FIXED_FINAL_TIME_WITH_MIN_TIME_HORIZON` / `RECEDING_HORIZON_WITH_FIXED_FINAL_TIME`), unguarded timer stops when delay measurement was disabled, and double-counted solve delays. Modern discrete `ct::GnmsMPC` (`Prepare()`/`Feedback()` RTI) and `ct::MPC` supersede continuous-horizon bookkeeping without those failure modes.
