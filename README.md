# @codetoil/unofficial-parry3d-bindings

Unofficial JavaScript/TypeScript bindings for [parry3d](https://parry.rs) 0.31, compiled to WebAssembly with `wasm-bindgen`.

## Build

Requirements: Rust with the `wasm32-unknown-unknown` target, and `wasm-bindgen-cli` **0.2.130** (it must match the crate version).

```sh
rustup target add wasm32-unknown-unknown
cargo install wasm-bindgen-cli --version 0.2.130 --locked
npm run build   # -> pkg/node (ESM for Node) and pkg/web (ESM for browsers)
npm test
```

## Usage

```js
// Node: ready to use straight away.
import { Shape, Pose, Vec3, Ray, distance, contact } from "@codetoil/unofficial-parry3d-bindings";

// Browser: initialize the wasm module first.
// import init, { Shape, ... } from "@codetoil/unofficial-parry3d-bindings";
// await init();

const ball = Shape.ball(1);
const box = Shape.cuboid(1, 1, 1);

distance(Pose.identity(), ball, Pose.fromTranslation(5, 0, 0), box);  // 3
contact(Pose.identity(), ball, Pose.fromTranslation(1.5, 0, 0), box, 0); // Contact | undefined

const ray = new Ray(new Vec3(-5, 0, 0), new Vec3(1, 0, 0));
box.castRayAndGetNormal(Pose.identity(), ray, 100, true); // { timeOfImpact: 4, normal, point }
```

## API overview

| Area | API |
|---|---|
| Math | `Vec3`, `Quat` (`fromAxisAngle`, `fromEuler`), `Pose` (`identity`, `fromTranslation`, `fromRotation`, `mul`, `inverse`, `transformPoint`, …) |
| Primitives | `Shape.ball`, `cuboid`, `roundCuboid`, `capsule`, `capsuleX/Y/Z`, `cylinder`, `cone`, `round*`, `segment`, `triangle`, `halfspace` |
| Meshes | `Shape.convexHull(Float32Array)`, `convexMesh`, `trimesh(Float32Array, Uint32Array)`, `polyline`, `heightfield(nrows, ncols, heights, scale)`, `convexDecomposition` |
| Compound | `new CompoundBuilder()` → `.add(pose, shape)` → `.build()` |
| Per-shape | `shapeType`, `isConvex()`, `computeAabb`, `computeLocalAabb`, `computeBoundingSphere`, `massProperties`, `castRay`, `castRayAndGetNormal`, `intersectsRay`, `projectPoint`, `containsPoint`, `distanceToPoint` |
| Pair queries | `distance`, `intersectionTest`, `contact`, `closestPoints`, `castShapes` |

Notes:
- Mesh inputs are flat typed arrays: `[x0,y0,z0, x1,y1,z1, …]` and `[i0,i1,i2, …]`.
- Heightfield heights are column-major: `heights[row + col * nrows]`.
- Enums such as `shapeType` and status fields are plain strings (`"ball"`, `"withinMargin"`, `"converged"`, …).
- Shape pairs that parry doesn't support (for example halfspace vs halfspace) throw an `Error`.
- Wasm objects are freed by `FinalizationRegistry`. You can call `.free()` to release one sooner.
