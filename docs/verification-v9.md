# v9 — measured development and limits

2026-11-30. Actual official MuJoCo WASM 4.0.1, Three.js 0.187.0, Node 22 and Chromium / Playwright 1.65.1 on Windows. No inference API. Raw evidence includes source hashes matching the release motor code; later changes affect persistence, observer behavior and documentation.

## Cold-start comparisons

Each condition executes 9 physical seconds after 0.5s settling, with 20 candidates × two rounds per teacher segment. Six small, nonfactorial conditions cover four poses, three seeds and three object layouts. Memory-on/off begin from the same condition, but proposals change later RNG consumption and trajectories. This is not a statistically conclusive causal study. All 16 matrix/ablation runs remained numerically finite; each used 1,200 prediction rollouts.

| Initial pose / seed / layout | Full: longest standing (s) | Memory off (s) | Full standing at end | Memory off at end |
| --- | ---: | ---: | --- | --- |
| Supine / 42 / 0 | 3.70 | 0 | yes | no |
| Prone / 7 / 1 | 0 | 0 | no | no |
| Side / 123 / −1 | 0 | 0 | no | no |
| Supine / 7 / 1 | 0 | 0 | no | no |
| Standing / 42 / −1 | 6.90 | 7.35 | yes | no |
| Standing / 123 / 1 | 9.00 | 9.00 | yes | yes |

Initially fallen conditions recovered in 1/4 full runs and 0/4 memory-off runs. Initially standing conditions are excluded. Broad recovery is not established. Recovery still uses physics prediction, not fast learned replay.

Full upright path lengths were 1.149m, 0, 0, 0, 0.900m and 0.706m; these include sway/sliding, not established walking. Alternating foot placements were zero in every condition. Full hand/object contact times were 0.15s, 0, 0.20s, 0.10s, 0, 0; foot/object times were 0.20s, 0, 0, 0.80s, 0, 0. In the first full run, per-object total travel was 0.154/0.131/1.148m and contact-associated travel 0.101/0.115/1.122m. Two foot-motion candidates and one hand-motion candidate were detected. Incidental recovery contact is not a reusable manipulation ability. Per-object impulses and trajectories are retained in raw data.

Neural-off was identical to full in cases 0 and 4: the cold network never qualified for direct control. Composition-off retained case 0 recovery; case 4 stood for 8.10s but ended fallen. Full case 4 observed two actual composite chains. This does not prove superior general composition. Transfer counters count tried reuse, not acquired skills. Every run had zero qualifying grasp duration, unsupported hold duration and lift.

[Raw matrix](evidence-v9/matrix.json) · [ablations](evidence-v9/ablations.json)

## Experience and computation

Six actual teacher episodes, each 40 rollouts, repeat the same standing checkpoint. Training loss decreased from 0.000869 to 0.000459; transition-error EMA from 0.000245 to 0.000125, not monotonically at every episode. A later frozen four-segment comparison measured:

| Condition | Prediction rollouts | Actual neural output steps | Standing at end |
| --- | ---: | ---: | --- |
| Trained full | 0 | 24 | yes |
| Trained, neural off | 0 | 0 | yes |
| Trained, memory off | 160 | 0 | yes |
| Trained, fast replay off | 160 | 0 | yes |

Known empirical replay reduced search in this deliberately repeated condition. This does not establish held-out generalization, neural superiority or learned general recovery. Neural output changed actual qpos (maximum difference from empirical replay 0.01993 across joint/position coordinates), but both remained standing. Changing to hand activity required 120 rollouts and achieved no hand/object contact: transfer proposals exist, successful new hand ability was not demonstrated. Saved rollouts are not reinvested; concurrent wall time is not a speed benchmark.

[Raw replay comparison](evidence-v9/replay.json)

## Continuous activity and failed iteration

The default full individual ran 120 physical seconds without body resets. It remained finite, recorded one recovery, longest standing 4.70s, upright path 3.796m and zero alternating steps. It used 15,040 rollouts versus 16,000 if all 400 segments used the teacher: 11 empirical and 13 neural segments replaced search. Neural outputs contributed on 78 control intervals. Seven actual composites were recorded. There were 20 activity changes, including foot, hand, push, lift, recovery and rest, without a terminal contact-complete state.

This is not sustained motor development: hand/object contact was 1.20s and foot/object contact 0.20s, with zero grasp/hold/lift. Later hand/push repetition and low postures persisted; the individual ended fallen. Activity choice continues but does not reliably generate progressively harder abilities.

An earlier 60s version mostly sat while replaying a stable prefix under changing activity labels. Its apparent efficiency was a failure: 147 direct segments and only 2,120 predictions suppressed exploration. The correction requires current-activity outcome evidence before skipping search, feeds failures into choice, and excludes negative gains from positive progress. The corrected result uses more search and still has unresolved repetition. Negative evidence is preserved.

[Final long run](evidence-v9/long.json) · [failed replay-starvation run](evidence-v9/iteration2-long-starvation.json) · [earlier ablations](evidence-v9/iteration2-ablations.json)

## Browser and interpretation

PR #3 merged as `22046efb3b990b44f3b069e6f7b8380e1c01bc53`; GitHub Pages reported that exact commit built. The full suite was repeated against `https://saborineko.github.io/HOMUNCULUS/`: all 10 rule/physical tests and six live browser tests passed. Production index, learning/controller modules and the 11,201,302-byte WASM binary matched local SHA-256 hashes. The [production browser report](evidence-v9/production-browser.json) records actual WASM MIME/status, physical metrics, zero page errors and same-origin requests. All test saves were isolated from the user's profile.

Ten rule/real-physics tests and six isolated-profile browser tests cover actual WASM stepping, online experience, observed composition, contact measurement, complete-state deterministic continuation, periodic autosave, malformed-import rejection, invalid-record protection, v7/v8 read-only migration, retained v5/v6 saves, old-version startup, object containment and desktop/mobile layout. Constructed fixtures verify rules, not autonomously acquired abilities. A 390px viewport checks mobile layout, not physical smartphone performance.

v9 uses separate IndexedDB and retains v5–v8. Physical integration state, network weights, replay, motor archive, interests, RNG and executed-prefix phase are saved. Migration preserves original records. A closed page does not learn. Archives are bounded; this is not unlimited lifelong memory.

Activity vocabulary, scores, support, fatigue/energy and safety priorities are engineered. Experience changes selection statistics, weights and motor contents. State novelty is quantized from posture features, not unrestricted self-created goals. Stable walking, autonomous grasp/hold, broad recovery, superior neural control and reliable cross-activity skill transfer remain open work. No intelligence or subjectivity is inferred.

Historical reports: [v8](verification-v8.md), [v7](verification-v7.md), [v6](verification-v6.md). [Development log](development-v9.md), [reproduction commands](../README.md).
