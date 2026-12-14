# Control Toolbox (CT v4)

Follow [AGENTS.md](AGENTS.md) and [skills/control-toolbox/SKILL.md](skills/control-toolbox/SKILL.md) for architecture rules, solver selection, build/test commands, and style guardrails.

Key defaults:
- Target **`ct::ct`** (`ct/include/ct/ct.hpp`, namespace `ct::`) or Python **`import ct`**—do not use legacy `ct_core`, `ct_optcon`, `ct_rbd`, or `ct_models`.
- For offline nonlinear OCPs with unstable dynamics, contacts, or large initial defects, prefer **`ct::GNMS`** (`GNMS::Options::Offline()` = Funnel + 1-step SOC). For online receding-horizon control, prefer **`ct::GnmsMPC`** (`Mpc()` / `MpcRti()`) or **`ct::MPC`**.
- Enforce `-Wall -Wextra -Wpedantic -Wshadow -Werror`, Google C++20 style, and `cmake --build build/ct --target check-format check-tidy`.
