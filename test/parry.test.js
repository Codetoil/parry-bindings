import { test } from "node:test";
import assert from "node:assert/strict";
import {
  Vec3, Quat, Pose, Ray, Shape, CompoundBuilder, ShapeCastOptions,
  distance, intersectionTest, contact, closestPoints, castShapes,
} from "@codetoil/unofficial-parry3d-bindings";

const close = (a, b, eps = 1e-4) => assert.ok(Math.abs(a - b) < eps, `${a} != ${b}`);

test("distance between two balls", () => {
  const ball = Shape.ball(1);
  const d = distance(Pose.identity(), ball, Pose.fromTranslation(5, 0, 0), ball);
  close(d, 3);
});

test("intersection test + contact", () => {
  const a = Shape.cuboid(1, 1, 1);
  const b = Shape.ball(0.5);
  const p2 = Pose.fromTranslation(1.25, 0, 0);
  assert.equal(intersectionTest(Pose.identity(), a, p2, b), true);
  const c = contact(Pose.identity(), a, p2, b, 0);
  assert.ok(c);
  close(c.dist, -0.25);
  close(c.normal1.x, 1);
  assert.equal(contact(Pose.identity(), a, Pose.fromTranslation(10, 0, 0), b, 0), undefined);
});

test("closest points", () => {
  const ball = Shape.ball(1);
  const r = closestPoints(Pose.identity(), ball, Pose.fromTranslation(3, 0, 0), ball, 5);
  assert.equal(r.status, "withinMargin");
  close(r.point1.x, 1);
  close(r.point2.x, 2);
  const far = closestPoints(Pose.identity(), ball, Pose.fromTranslation(30, 0, 0), ball, 5);
  assert.equal(far.status, "disjoint");
  assert.equal(far.point1, undefined);
});

test("ray casting", () => {
  const box = Shape.cuboid(1, 1, 1);
  const ray = new Ray(new Vec3(-5, 0, 0), new Vec3(1, 0, 0));
  close(box.castRay(Pose.identity(), ray, 100, true), 4);
  const hit = box.castRayAndGetNormal(Pose.identity(), ray, 100, true);
  close(hit.normal.x, -1);
  close(hit.point.x, -1);
  assert.equal(box.castRay(Pose.identity(), ray, 2, true), undefined);
});

test("point queries", () => {
  const ball = Shape.ball(2);
  const pose = Pose.fromTranslation(0, 10, 0);
  assert.equal(ball.containsPoint(pose, new Vec3(0, 11, 0)), true);
  close(ball.distanceToPoint(pose, new Vec3(0, 15, 0), true), 3);
  const proj = ball.projectPoint(pose, new Vec3(0, 15, 0), true);
  assert.equal(proj.isInside, false);
  close(proj.point.y, 12);
});

test("rotated pose", () => {
  // A long thin box rotated 90° about Z becomes tall along Y.
  const stick = Shape.cuboid(5, 0.1, 0.1);
  const pose = new Pose(new Vec3(0, 0, 0), Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 2));
  const aabb = stick.computeAabb(pose);
  close(aabb.maxs.y, 5);
  close(aabb.maxs.x, 0.1);
});

test("shape cast", () => {
  const ball = Shape.ball(1);
  const hit = castShapes(
    Pose.identity(), new Vec3(1, 0, 0), ball,
    Pose.fromTranslation(10, 0, 0), new Vec3(0, 0, 0), ball,
    new ShapeCastOptions(100),
  );
  close(hit.timeOfImpact, 8);
  assert.equal(hit.status, "converged");
});

test("mesh shapes", () => {
  // Unit cube corners.
  const pts = new Float32Array([
    0,0,0, 1,0,0, 0,1,0, 1,1,0, 0,0,1, 1,0,1, 0,1,1, 1,1,1, 0.5,0.5,0.5,
  ]);
  const hull = Shape.convexHull(pts);
  assert.equal(hull.shapeType, "convexPolyhedron");
  close(hull.massProperties(1).mass, 1);

  const tri = Shape.trimesh(new Float32Array([0,0,0, 1,0,0, 0,0,1]), new Uint32Array([0, 1, 2]));
  assert.equal(tri.shapeType, "trimesh");
  assert.throws(() => Shape.trimesh(new Float32Array([0,0,0]), new Uint32Array([0, 1, 2])), /out of bounds/);

  const hf = Shape.heightfield(3, 3, new Float32Array(9), new Vec3(10, 1, 10));
  assert.equal(hf.shapeType, "heightfield");
});

test("compound", () => {
  const b = new CompoundBuilder();
  b.add(Pose.fromTranslation(-2, 0, 0), Shape.ball(1));
  b.add(Pose.fromTranslation(2, 0, 0), Shape.ball(1));
  const dumbbell = b.build();
  assert.equal(dumbbell.shapeType, "compound");
  // Ray through the middle gap misses along Y, hits along X.
  const down = new Ray(new Vec3(0, 5, 0), new Vec3(0, -1, 0));
  assert.equal(dumbbell.castRay(Pose.identity(), down, 100, true), undefined);
  close(distance(Pose.identity(), dumbbell, Pose.fromTranslation(0, 3, 0), Shape.ball(0.5)), Math.sqrt(13) - 1.5);
});

test("unsupported queries throw", () => {
  const hs = Shape.halfspace(new Vec3(0, 1, 0));
  assert.throws(() => distance(Pose.identity(), hs, Pose.identity(), hs), /not supported/);
});

test("degenerate rotations throw instead of becoming NaN", () => {
  assert.throws(() => new Quat(0, 0, 0, 0), /finite, non-zero length/);
  assert.throws(() => new Quat(NaN, 0, 0, 1), /finite, non-zero length/);
  // Quat fields are writable from JS, so the Pose entry points check too.
  const q = Quat.identity();
  q.w = 0;
  assert.throws(() => new Pose(Vec3.zero(), q), /finite, non-zero length/);
  assert.throws(() => Pose.fromRotation(q), /finite, non-zero length/);
  const pose = Pose.identity();
  assert.throws(() => { pose.rotation = q; }, /finite, non-zero length/);
  // Valid input is still normalized.
  close(new Quat(0, 0, 0, 2).w, 1);
});

test("ray time of impact is in units of the direction's length", () => {
  const box = Shape.cuboid(1, 1, 1);
  const slow = new Ray(new Vec3(-5, 0, 0), new Vec3(2, 0, 0));
  close(box.castRay(Pose.identity(), slow, 100, true), 2); // 4 m / |dir| = 2
});

test("package ships third-party licenses", async () => {
  const { readFile } = await import("node:fs/promises");
  const text = await readFile(new URL("../THIRD_PARTY_LICENSES.txt", import.meta.url), "utf8");
  assert.match(text, /parry3d 0\.31/);
  assert.match(text, /Apache License/);
});

test("arguments are borrowed, not consumed", () => {
  // wasm-bindgen frees structs passed by value; these must stay usable after the call.
  const t = new Vec3(1, 2, 3);
  const r = Quat.fromAxisAngle(new Vec3(0, 1, 0), Math.PI / 2);
  new Pose(t, r);
  close(t.y, 2);
  close(new Pose(t, r).translation.z, 3);

  const ball = Shape.ball(1);
  const options = new ShapeCastOptions(100);
  const cast = () => castShapes(
    Pose.identity(), new Vec3(1, 0, 0), ball,
    Pose.fromTranslation(10, 0, 0), new Vec3(0, 0, 0), ball,
    options,
  );
  close(cast().timeOfImpact, 8);
  close(cast().timeOfImpact, 8);
});

test("struct-typed fields are read-only", () => {
  // A generated setter would take (and free) the assigned object, so these have no setter.
  const ray = new Ray(new Vec3(0, 0, 0), new Vec3(1, 0, 0));
  const v = new Vec3(5, 5, 5);
  assert.throws(() => { ray.origin = v; }, TypeError);
  close(v.x, 5);
  close(ray.origin.x, 0);
  // Scalar fields stay writable.
  v.x = 7;
  close(v.x, 7);
});
