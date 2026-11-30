# v9: where physical experience changes control

The MuJoCo model and official WASM package are unchanged from v8. There is one live `MjData` and one prediction `MjData`. A prediction never assigns its root or joint positions to the live body.

## Live loop

Physics runs at 0.005s. Every 0.05s the controller observes live sensor features and the exact actuator output held during that interval. The shared motor archive stores six observed outputs (0.3s) plus the initial and final sensor vectors. Online SGD trains a transition predictor on `(features, motor output) -> feature change`, and an action predictor on `(features, activity, object) -> actually executed motor output`. Small replay buffers remain local and are persisted.

The sensor vector contains 100 values: bodily context and joint positions, root location, hand/foot/object relative positions, joint and object velocities, and measured contact summaries. The networks use 32 hidden units each. These sizes are fixed engineering choices, not evidence of development. Meaningful measurements are prediction loss, actual neural contribution to control, physical replay outcome, and ablation results.

## Search, replay and composition

Unfamiliar states use the existing 20-candidate, two-round MuJoCo trajectory search. PR #2's cross-goal prefix proposal is retained and always revalidated. The new archive is shared across activities; it does not split learned motor data into task-specific stores. A single entry accumulates outcomes for multiple activities.

Fast replay requires close bodily features, at least two successful observations, no observed failure for the entry, a small endpoint error, and evidence appropriate to the current activity. Balance/rest can reuse a stable segment; movement/manipulation requires measured positive progress. A stable posture is therefore not automatically a successful hand manipulation. Cross-activity proposals can still be tried in the teacher before they qualify for fast replay.

The current release conservatively keeps recovery under physics prediction even when motor prefixes are remembered. Thus the demonstrated planning reduction is for familiar postural/other eligible segments, not a learned general get-up controller. Relaxing that restriction requires recovery-specific reliability evidence.

When local action prediction error is sufficiently low, the learned action network contributes a bounded correction to the measured prefix. If its prediction differs too much from the prefix, the empirical output is used. The neural contribution is counted only when an actually applied output differs, not merely because the network was evaluated. Large physical deviations interrupt fast execution and return to search; shortened failures are not stored as full executed skills.

Composition first links an observed end state to another observed start state. The resulting candidate is re-evaluated in MuJoCo. It is admitted into the observed composite archive only after both constituent prefixes have actually run consecutively. A predicted successful suffix never becomes certified experience.

Archive capacity is 256 prefixes and 64 composites. Recent transition replay is capped at 128 examples. At capacity, unconfirmed entries are removed first, then low-utility entries, with a bias to retain established upright postural experience. Networks can forget, so neural confidence is not a substitute for the empirical archive. These bounded summaries are a mobile-runtime compromise, not unlimited lifelong recall.

## Activities and designer priors

The activity set, body-risk priorities, task scoring functions, energy/fatigue equations and sampling strategy are designed. They are not goals invented from nothing. Activity scores change through observed visitation, actual state novelty, positive outcome progress, prediction-error improvement and failure rates. Activity histories record ranked candidates and selection reasons. Stagnation puts an activity on cooldown. Rest can restore the designed energy variable; later activities can be selected again.

There is no terminal `complete` state or mandated recover-walk-touch sequence. Low postures can lead to hand/object exploration rather than requiring the original order. Constraints and maximum activity durations remain engineered supports. Unsuccessful body exploration remains possible and is reported.

## Observed effects, not labels

Contact impulses are read from `mj_contactForce`. A kick/push candidate needs contact followed by measurable object displacement and speed, and remains only a candidate. Walking diagnostics require actual foot lift, placement shift, grounded support and alternating feet, not root translation alone. Grasp diagnostics require opposed contacts from a finger and thumb of the same hand. Lift/hold additionally excludes floor, walls, other objects or non-hand supports and requires relative hand/object stability for the same object; a 0.5s episode is distinguished from a brief touch.

Controlled fixtures verify these measurement rules but do not count as autonomous motor acquisition. The live evaluation matrix and longer runs are separate evidence.
