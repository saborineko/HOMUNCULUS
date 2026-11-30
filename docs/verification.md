# v6 verification — 2026-11-30

Baseline: `main` at `9a73914af760f8327719c93ab6f7c14c7db3d09d` (v5).

Local Chromium 159 / Playwright 1.65.1 on Windows. Static files served over HTTP with `application/wasm`. No paid API calls or remote simulation services.

## Smoke test observations

- Actual official MuJoCo 4.0.1 WASM instantiated, MJCF compiled: 27 actuators, 55 position coordinates, 374 integration-state values. `mj_step` advances time and body/object coordinates; nonzero collision contacts are observed.
- Approximately 43 simulated seconds: 33 completed trials, 21 motor memories, 23 replay/mutation selections in one seeded run. Real body/object contact was observed after placing the ball near a palm. These counts establish code execution, not acquired manipulation skill.
- Integration-state snapshot restored exactly. Repeating 240 physics steps from that state produced identical position coordinates (maximum difference 0 in this run). IndexedDB reload restored the complete state and motor memory exactly.
- 190 simulated seconds: support reached zero, all position coordinates remained finite, contacts persisted, 155 trials / 104 motor memories in that run. The unsupported body fell. No claim of learned standing, walking, kicking or grasping.
- Pause stops physical time; resume and speed controls advance it. Desktop and 390px mobile screenshots visually inspected; no horizontal overflow. Humanlike articulated body and ground/object shadows visible.
- No uncaught page errors. All application requests are same-origin static assets. No inference or paid API requests.
- v5 archive has the same Git blob hash as the original `index.html`; archive boots. A sentinel at the v5 localStorage key was unchanged through v6 execution, save, and reload.

The browser suite also covers periodic autosave, JSON file import, rejection of incompatible states without mutation, and preservation of an invalid pre-existing IndexedDB record instead of overwriting it. Test profiles are temporary and isolated from the user's browser saves.

## Reproduction and rollback

Run `npm ci`, `npx playwright install chromium`, then `npm test`. Machine-readable evidence and screenshots are written under ignored `test-results/`. These are smoke tests, not a controlled study of learning or cross-browser certification.

GitHub Pages publishes `main` at repository root. For rollback, copy `v5.html` over `index.html` in a new commit; leave `v5.html`, both storage namespaces, and existing browser data in place. A v6 save cannot be loaded by v5, but remains available when v6 returns.
