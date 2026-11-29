# BepuPhysics4J porting status (resume file)

This file is the pause and resume point for the port. Read it first when you pick the work back up.
Source of truth for the port: the C# clone at `../bepuphysics2` (commit `ec5082f1`, "Bump Demos.GL to .NET 9").

## Module layout

| Module | Purpose |
|---|---|
| `bepuphysics` | The library (publishable, `maven-publish`, artifact `bepuphysics4j`). JUnit 6 tests live here only. |
| `demos:common` | Renderer-agnostic demo scenes and shared helpers (camera math, scene definitions). |
| `demos:lwjgl` | Raw LWJGL 3 (GLFW + OpenGL legacy pipeline) viewer. |
| `demos:jme` | jMonkeyEngine 3.9 viewer. |
| `demos:libgdx` | libGDX 1.13 viewer. |

Packages: `com.codewalker.bepu.utilities` (BepuUtilities) and `com.codewalker.bepu.physics` (BepuPhysics), with
subpackages that mirror the C# namespaces (`collidables`, `collisiondetection`, `constraints`, `trees`, ...).

Build: `./gradlew build`. The library compiles to `--release 21` (Gradle runs on JDK 25 here).

## Key design decisions (read before porting more code)

1. **Scalar port (lane width 1).** Bepu is written against `Vector<float>` SIMD lanes (`Vector3Wide`, `QuaternionWide`,
   bundles of constraints). The Java port treats every "wide" type as a single lane:
   * `Vector<float>` -> `float`, `Vector<int>` masks -> `boolean` (or `int` -1/0 where bit tricks are used)
   * `Vector3Wide` -> `Vector3`, `QuaternionWide` -> `Quaternion`, `Matrix3x3Wide` -> `Matrix3x3`,
     `Symmetric3x3Wide` -> `Symmetric3x3`, `BodyInertiaWide` -> `BodyInertia`, `BodyVelocityWide` -> `BodyVelocity`
   * `Vector.ConditionalSelect(mask, a, b)` -> `mask ? a : b`
   * Bundles: one constraint per "bundle". `BundleIndexing` is not needed.

   This keeps the code line for line comparable with the C# source. The Java Vector API is still incubating, so it was
   ruled out for a publishable library. If performance matters later, vectorize the hot loops (solver, narrow phase).
2. **Mutable math classes, no value semantics.** `Vector3`, `Quaternion` and friends are mutable classes. Every place
   where C# copies a struct (`var a = b;`, passing by value, `buffer[i] = value`) must become `a.set(b)` or `b.copy()`.
   This is the main source of porting bugs, so check aliasing whenever you port a function. All static helpers are
   written to be safe when the output aliases an input, so the C# `...WithoutOverlap` variants collapse into one method.
3. **Memory: Java arrays and GC instead of BufferPool.** `Buffer<T>`/`BufferPool` are not ported. Collections live in
   `utilities.collections`: `IntList`, `QuickList<T>`, `IndexSet`, `IdPool`, `LongIntMap` (dense open addressing map,
   which replaces `QuickDictionary` for packed keys). Hot structures (the `Tree`) use flat primitive arrays (SoA).
4. **Handles** are Java records (`BodyHandle`, `StaticHandle`, `ConstraintHandle`) in the public API, plain `int`
   internally. `CollidableReference` is a packed int (mobility in the top 2 bits), with a record wrapper for the API.
   `TypedIndex` reserves packed value 0 for "no shape" (`(type + 1) << 24 | index`).
5. **Generic struct callbacks -> interfaces.** `INarrowPhaseCallbacks` and `IPoseIntegratorCallbacks` are Java
   interfaces; `IntegrateVelocity` is called per body (scalar).
6. **Solver integration order.** Bepu embeds pose/velocity integration of constrained bodies in the warm start of the
   first constraint that touches each body ("integration responsibilities"). With a single thread this is the same as
   integrating every constrained body at the start of each substep, before warm starting. The Java solver does that
   (see `Solver.solve`). Order per substep: incremental contact update (substep > 0), kinematic integration,
   constrained body integration (pose if substep > 0, then velocity), warm start, velocity iterations. After all
   substeps, `PoseIntegrator.integrateAfterSubstepping` integrates the last pose step of constrained bodies and fully
   integrates unconstrained ones.
7. **Constraint storage.** Each `TypeBatch` stores its per-constraint data in flat `float[]` arrays with a per-type
   stride (prestep and accumulated impulses), plus `int[]` body references (active-set body indices) and handles.
   `TypeProcessor` subclasses read and write those arrays.

## Status by area

Legend: [x] done, [~] partial, [ ] not started

### BepuUtilities
- [x] Vector2, Vector3, Quaternion (with QuaternionEx), Matrix3x3, Symmetric3x3, BoundingBox, MathHelper, ContainmentType
- [x] Collections: IntList, QuickList, IndexSet, IdPool, LongIntMap
- [ ] Matrix (4x4), AffineTransform, Symmetric2x2/4x4/5x5/6x6 (2x2 friction math is inlined in TangentFriction)
- [ ] ThreadDispatcher / IThreadDispatcher (everything is single-threaded so far)
- [ ] Sorting helpers (Quicksort/radix), TaskScheduling

### BepuPhysics
(This list is kept up to date as work lands; see the "Next steps" section below.)
- [x] RigidPose, BodyVelocity, BodyInertia, BodyActivity(Description), BodyDescription, StaticDescription, handles
- [x] Collidable, CollidableDescription, CollidableReference, CollidablePair, TypedIndex, ContinuousDetection
- [x] Shapes registry, Sphere, Capsule, Box (bounds, inertia, ray tests)
- [x] Tree: add (top-down rotations), removeAt, refit, self overlaps, intertree overlaps, volume query, ray cast, validate
- [ ] Tree: binned builder, refinement (Refine2), cache optimizer, sweep builder, MT queries
- [ ] Shapes: Triangle, Cylinder, ConvexHull, Compound, BigCompound, Mesh

## Next steps
See the bottom of this file; it is updated at the end of every session.
