# Verification records

Current release: [v9 measured development, comparisons and limitations](verification-v9.md). The historical v8 report below describes a different controller; it is also preserved in [verification-v8.md](verification-v8.md).

## v8 — next-goal progression verification

2026-11-30, Chromium 159 / Playwright 1.65.1 on Windows. Official MuJoCo WASM 4.0.1, same articulated body, arena, and physics model as v7. [v7 results](verification-v7.md), [v6 results](verification-v6.md).

## Actual controller rollout

Default supine start, seed42, passive settling for 0.5s then 18s of controller execution. No live root force or pose transfer. 60 executed segments and 2,400 prediction rollouts.

- At simulation time 8.0s, actual two-foot standing for 2s caused the transition `recover → approach`.
- Target distance at transition: 1.21222m. Closest later target distance: 1.01769m. Reduction: 0.19453m. Final pelvis/head heights: 0.874m / 1.365m. Longest qualifying standing duration: 11.35s.
- No foot-ball contact was achieved in this rollout; the controller remained in `approach`. This is evidence of automatic goal progression and some upright approach, not established walking, a learned gait, kicking, or complete task success.
- The initial movement variant fell at 11.6s and returned to `recover`. After reducing movement-search variation and rewarding foot approach and slow target-directed velocity, the default rollout above remained upright to 18.5s. This tuning is on the default condition, not a held-out evaluation.
- General recovery remains limited: v7's seed7 supine and prone tests failed to stand within 9s. No new claim of broad recovery ability or memory-caused learning is made.

Machine-readable [offline goal rollout](goals-rollout-evidence.json) and [browser verification](goals-browser-evidence.json).

## Goal rules and fixtures

Three `node:test` tests use deliberately constructed MuJoCo physics fixtures to verify the goal rules. These are branch/integration checks, not learned motor demonstrations:

- Two-foot standing switches to approach only with automatic progression enabled. Measured standing plus proximity maintained for 0.45s switches to touch. Proximity or a prediction alone does not complete contact.
- Actual standing foot-ball contact completes the goal. A manually moved ball invalidates approach/contact achievements. A fallen body returns to recovery without resetting its pose.
- Memory candidates are separated by goal and ball direction; automatic progression can be disabled, and mission state round-trips through persistence.

## Browser and persistence

Five browser tests cover the actual recovery-to-approach rollout above; exact physical/mission/memory restore with deterministic continuation (max qpos difference 0 for 60 repeated steps); object containment and nonpenetrating placements; periodic autosave and invalid-record protection; v5/v6/v7 archive startup; and v7-to-v8 migration.

The migration test writes a real v7 checkpoint with motor memories in an isolated test profile. v8 restores exactly the same physics array and memory entries, saves independently, then reloads. The original v7 IndexedDB record remains exactly unchanged. Automatic-progression preference survives manual retry. No user's browser saves are used by these tests.

v8 uses `HOMUNCULUS.v8.goals`. First startup reads a v7 record only if v8 has no save and the browser supports `indexedDB.databases()`. JSON import also accepts valid v7 saves. Invalid old records are preserved and automatic writing is blocked rather than silently replacing them. A malformed or unsupported import is rejected.

Desktop and 390px mobile layouts were visually inspected; target ring, current goal, distances, contacts, and transition history are visible. Application requests stay on the same origin; no paid API or remote simulation service is used. Rendering target markers do not change any physical state.

## Reproduction and rollback

`npm ci`, `npx playwright install chromium`, `npm test`. Browser tests run in isolated temporary profiles. PowerShell live URL check: `$env:HOMUNCULUS_URL='https://saborineko.github.io/HOMUNCULUS/'; npm test`.

To roll back, copy `v7.html` to `index.html`; its archived asset paths are root-relative already. Preserve all four versioned storage namespaces. v7 has the original recovery-only behavior. No save deletion is required.
