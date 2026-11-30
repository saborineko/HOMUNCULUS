# v9 cumulative development log

## Baseline audit — 2026-11-30

Starting main: 878ab1886e561607e5a17a0166a76d3d9c8897d8. PR #2 head: 90549ed610be1aeff80e4e570a62bd1ecfaf4df9. The earlier local recovery-stall branch eb6f8a9 is retained but not merged: its recovery improvement was not demonstrated.

PR #2's four rule tests passed on the actual MuJoCo WASM package. Four of five browser tests passed. The default 18s rollout still stood, but approached by only 0.04898m; the existing >0.1m approach assertion failed (main had measured 0.19453m). Therefore PR #2 is not treated as an already validated improvement. Cross-task proposals preserve the candidate budget but change the control trajectory. The v9 work must measure outcomes, not equate transfer candidates with acquired ability.

Implementation route: retain MuJoCo prediction as teacher/fallback; preserve exactly executed prefixes in a shared archive; establish replay reliability with live results; add a sensorimotor transition learner and action distillation; use experience and learning progress for continuing activity selection. Designer-defined objectives, safety constraints, and fatigue/energy variables will be explicitly identified. Contact alone is not manipulation or grasping success.

No changes have been deployed at this checkpoint.

## Implementation and first measurements

Commits 34af035 and 2a71368 added physical experience measurement, shared prefix storage, online transition/action learners, empirical replay, composition proposals and continuing interests. 962f677 integrated the observer UI, complete persistence and v8/v7 read-only migration. The existing body and engine remain unchanged.

A controlled MuJoCo standing experiment used six teacher episodes from an identical saved checkpoint. The later four-segment comparison used 0 prediction rollouts for trained empirical/neural replay, versus 160 with memory disabled or fast execution disabled. Both empirical-only and neural replay remained standing; this does not establish a neural motor advantage. A different hand activity was not allowed to claim successful transfer merely by holding posture.

The first longer iteration exposed a serious failure: stable replay could suppress exploration in new activities. Its 60s run used only 2,120 predictions but mostly remained seated; 147 direct segments were therefore not evidence of developing new abilities. This negative result is preserved in `evidence-v9/iteration2-long-starvation.json`. Fix 3c76138 requires current-activity progress evidence before skipping prediction; the shared archive itself remains global. 2249069 feeds actual failures into selection and excludes negative outcomes from positive progress. Confirmed balance/rest can still use cheap stable replay.

Other corrections during execution: policy confidence was tightened after neural ablation showed no clear initial advantage; a composition test revealed a segment-clock initialization error and was corrected; grasp/hold measurement was tightened to reject external support and to time the same object rather than summing unrelated contacts. The live body is not reset to escape failures.

Current local regression checks: 10 rule/physical tests and six browser tests passed before the last activity-feedback adjustment. Old physical state and motor memories migrate without overwriting the original v7/v8 record. Full matched-initial-condition matrix, network/composition ablations and a 120s autonomous run on source 2249069 are in progress before deployment. Raw results include source hashes; concurrent wall time is not used as an inference-speed claim.
