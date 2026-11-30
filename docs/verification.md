# v7 recovery and object enclosure verification — 2026-11-30

Baseline: `main` at `048ecc0608bb9b5e017a718d5bee8780193bb1a9` (v6). Previous results: [v6 verification](verification-v6.md).

Local Chromium 159 / Playwright 1.65.1 on Windows. Static files served over HTTP with `application/wasm`. No paid API calls or remote simulation services.

## Smoke test observations

- Actual official MuJoCo 4.0.1 WASM instantiated. The articulated body retains its 27 actuators and free root. All root/external forces were measured as zero throughout the recovery run.
- Supine, seed42, zero initial joint angles: after 0.5s passive settling the pelvis and head were each about 0.13m above the floor. The controller then executed 9s, reaching pelvis 0.917m and head 1.456m. Both feet touched the **floor geom**, with upright orientation and low speed. Longest qualifying standing interval 3.7s; one recovery counted. No live qpos assignment occurs inside the controller; only explicit initialization/retry and object-placement controls write poses.
- 30 executed segments, 1,200 prediction rollouts, 17 memories of measured improvement, 72 memory candidate inclusions. Only 0.3s is actually executed per segment; the remaining proposed trajectory is not counted as executed experience. This is model-based planning with memory reuse, not proof that memory caused the recovery or that neural development occurred.
- Held-out search seed7, same supine start and also prone: neither reached standing in 9s; best standing duration 0 for both. Thus 1/3 tested pose/seed conditions succeeded. The default remains the pre-existing seed42. There is no guarantee for arbitrary falls, object arrangements, repeated retries, or different numerical platforms.
- Integration-state snapshot restored exactly. Repeating 60 physics steps produced identical position coordinates (maximum difference 0). IndexedDB reload restored the complete state and motor memory exactly. Unfinished prediction searches are intentionally replanned.
- Object stress: all three objects launched at translational velocity [15,12,18]m/s and simulated for 10s, with no object wrapping or rescue. None left the enclosure or became nonfinite. Nine hand/feet/central placement operations caused zero penetrating contacts. Wall/ceiling contacts are excluded from standing support. Evidence in [objects](object-enclosure-evidence.json).
- Pause stops physical time; resume auto-starts planning/execution. Desktop and 390px mobile screenshots visually inspected; no horizontal overflow. The recovered body, floor, and translucent physical enclosure are visible.
- No uncaught page errors. All application requests are same-origin static assets. No inference or paid API requests.
- v5 and v6 archives boot. v5 localStorage and a pre-existing v6 IndexedDB sentinel remained unchanged through v7 execution/save/reload. v7 uses its own database.

Four browser tests passed locally. The suite also covers periodic autosave, JSON file import, rejection of incompatible states without mutation, and preservation of an invalid pre-existing v7 IndexedDB record instead of overwriting it. Test profiles are temporary and isolated from the user's browser saves. [Browser recovery evidence](recovery-browser-evidence.json), [unsuccessful alternate conditions](recovery-seed7-evidence.json).

## Reproduction and rollback

Run `npm ci`, `npx playwright install chromium`, then `npm test`. Machine-readable evidence and screenshots are written under ignored `test-results/`. These are smoke tests, not a controlled study of learning or cross-browser certification.

GitHub Pages publishes `main` at repository root. For rollback to v6, copy `v6.html` over `index.html` in a new commit; its archived asset paths are already relative to the repository root. Leave all three storage namespaces in place. The v7 save remains available when v7 returns.
