# Third-party software

## MuJoCo 4.0.1 — Google DeepMind

Canonical official npm package: [`@mujoco/mujoco@4.0.1`](https://www.npmjs.com/package/@mujoco/mujoco/v/4.0.1).
Source and bindings: [google-deepmind/mujoco](https://github.com/google-deepmind/mujoco/tree/4.0.1/wasm).
[Official release](https://github.com/google-deepmind/mujoco/releases/tag/4.0.1).

Copyright 2021 DeepMind Technologies Limited. Licensed under **Apache License 2.0**; full [license](vendor/mujoco/LICENSE) copied from tag 4.0.1. This repository redistributes the unmodified single-threaded `mujoco.js` and `mujoco.wasm` published in that npm package. No external MuJoCo service or API subscription is used. The binding package declares `Apache-2.0` and its official repository points to Google DeepMind. No root NOTICE file is supplied by that upstream tag.

The single-thread build works without SharedArrayBuffer or cross-origin isolation headers, which makes it suitable for GitHub Pages. The upstream JavaScript bindings are still described as work in progress; the specific APIs used here are exercised by browser tests.

## Three.js 0.187.0

Copyright © 2010–2026 three.js authors. Licensed under **MIT**; full [license](vendor/three/LICENSE).
[Source](https://github.com/mrdoob/three.js) · [npm package](https://www.npmjs.com/package/three/v/0.187.0).

Unmodified `three.module.js`, `three.core.js`, and `OrbitControls.js` are included locally.

## Development tools

Playwright (`@playwright/test` 1.65.1, Apache-2.0) is used only for automated browser verification and is not served by the application. Exact dependency versions and npm integrity hashes are recorded in `package-lock.json`.

Third-party license grants apply to their respective files. No new license grant is assigned to the pre-existing HOMUNCULUS application by this update.
