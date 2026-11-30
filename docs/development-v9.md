# v9 cumulative development log

## Baseline audit — 2026-11-30

Starting main: 878ab1886e561607e5a17a0166a76d3d9c8897d8. PR #2 head: 90549ed610be1aeff80e4e570a62bd1ecfaf4df9. The earlier local recovery-stall branch eb6f8a9 is retained but not merged: its recovery improvement was not demonstrated.

PR #2's four rule tests passed on the actual MuJoCo WASM package. Four of five browser tests passed. The default 18s rollout still stood, but approached by only 0.04898m; the existing >0.1m approach assertion failed (main had measured 0.19453m). Therefore PR #2 is not treated as an already validated improvement. Cross-task proposals preserve the candidate budget but change the control trajectory. The v9 work must measure outcomes, not equate transfer candidates with acquired ability.

Implementation route: retain MuJoCo prediction as teacher/fallback; preserve exactly executed prefixes in a shared archive; establish replay reliability with live results; add a sensorimotor transition learner and action distillation; use experience and learning progress for continuing activity selection. Designer-defined objectives, safety constraints, and fatigue/energy variables will be explicitly identified. Contact alone is not manipulation or grasping success.

No changes have been deployed at this checkpoint.
