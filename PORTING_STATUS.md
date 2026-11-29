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
8. **Convex contact constraints are one generalized type.** `ContactConvexTypeProcessor(contactCount, twoBody)` replaces
   bepu's 8 generated types (`Contact1OneBody` ... `Contact4`) and keeps their type ids (`(count - 1) | (twoBody ? 4 : 0)`).
   Prestep layout: `[offsetA.xyz, depth] * count`, `offsetB.xyz` (two body only), `normal.xyz`, friction,
   spring angular frequency, spring twice damping ratio, max recovery velocity. Impulses: `tangent.xy`,
   `penetration[count]`, `twist`. The math lives in `ContactSolverMath` (PenetrationLimit, TangentFriction, TwistFriction).
9. **Narrow phase runs immediately.** There is no CollisionBatcher: each broad phase overlap is tested at once through
   `CollisionTaskRegistry` (testers registered for typeA <= typeB, manifolds flipped otherwise), then the pair cache
   creates, updates or replaces the contact constraint (impulses redistributed by feature id as in
   `NarrowPhase.RedistributeImpulses`). Pairs not refreshed in a frame are removed in `NarrowPhase.flush`.
   `Solver.ConstraintRemovedListener` keeps the pair cache consistent when constraints are removed elsewhere
   (e.g. body removal).
10. **Callbacks with C# `ref` parameters** use `FloatRef` (e.g. the speculative margin in `allowContactGeneration`).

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
- [x] Bodies, BodySet, BodyReference, Statics (active set only; no sleeping sets)
- [x] BroadPhase (active + static trees; active tree rebuilt by reinsertion every 32 frames as a refinement stand-in)
- [x] PoseIntegration / PoseIntegrator (all three AngularIntegrationModes, bounding box prediction, sleep candidacy,
      integrateAfterSubstepping incl. allowSubstepsForUnconstrainedBodies)
- [x] Solver: batches with referenced-handle sets, fallback batch, substepping, velocity iteration scheduler,
      kinematic/dynamic transitions, handle/location bookkeeping
- [x] Constraints: SpringSettings, Helpers.BuildOrthonormalBasis, convex contacts (1-4 contacts, one/two body)
- [ ] Constraints: nonconvex contacts (type ids 8-21), BallSocket, Hinge, Weld, motors, and the rest of `Constraints/`
- [x] Pair testers: sphere-sphere, sphere-capsule, sphere-box, capsule-capsule, capsule-box, box-box
      (with ManifoldCandidateHelper reduction)
- [x] NarrowPhase (convex path), PairCache, CollidableOverlapFinder, CollisionTaskRegistry, PairMaterialProperties,
      INarrowPhaseCallbacks
- [x] Simulation, ITimestepper/DefaultTimestepper, ray casts against convex shapes (`Simulation.rayCast`)
- [ ] Sleeping / IslandSleeper / IslandAwakener (BodyActivity is tracked, but nothing sleeps)
- [ ] Continuous collision detection sweeps (ContinuousDetection.CONTINUOUS falls back to speculative only)
- [ ] Sweep queries, BatchedCollisionTests, compound/mesh children in the narrow phase
- [ ] Multithreading (IThreadDispatcher)

### Tests (library only, `./gradlew :bepuphysics:test`, 29 tests)
- `MathTest`, `LongIntMapTest`, `TreeTest` (brute force comparison of self/intertree/volume queries, add/remove/refit)
- `PairTesterTest` (known configurations, A/B flip consistency for all mixed pairs, random box-box robustness)
- `SimulationTest` (free fall vs analytic, resting sphere/box/capsule, tilted box settling, 8 box stack, mixed pile,
  body removal during simulation, kinematic pushing, kinematic/dynamic toggling, ray casts)

### Demos
- `demos:common`: `DemoHarness` (fixed 60 Hz stepping, scene switching, shooting spheres, shape visitor), `FreeCamera`,
  `DemoCallbacks` (ports of DemoNarrowPhaseCallbacks / DemoPoseIntegratorCallbacks), scenes `PyramidScene`,
  `MixedPileScene`, `TowerScene`, plus `HeadlessBenchmark` (runs all scenes without rendering).
- `demos:lwjgl`, `demos:jme`, `demos:libgdx`: viewers for the shared scenes. Run with `./gradlew :demos:lwjgl:run`
  (or `:demos:jme:run`, `:demos:libgdx:run`). Each supports `-Dbepu.screenshot=<file> -Dbepu.scene=<n>
  -Dbepu.screenshotFrames=<frames>` (via `JAVA_OPTS` on the installDist scripts) to render a fixed number of
  deterministic steps, save a PNG and exit; that is how the viewers were checked.
- Headless timings on the dev machine (600 frames): pyramids 420 boxes ~2.3 ms/step, mixed pile 600 bodies ~0.8 ms,
  plank tower 288 bodies with 4 substeps ~1.5 ms.

## Next steps
Updated at the end of every session. Pick up from the top.

1. **Sleeping (islands).** Port `IslandSleeper`, `IslandAwakener`, `ConstraintGraph` traversal and inactive `BodySet`s.
   `Bodies.sets` already has the slot layout (set 0 = active), `BodyActivity.sleepCandidate` is maintained by
   `PoseIntegrator.predictBoundingBoxes`, and `Simulation.sleep` is the empty hook. Solver/narrow phase code assumes
   set 0 everywhere (`bodies.handleToIndex` lookups); add set checks when sleeping lands.
2. **More constraints.** BallSocket, Hinge, Weld, DistanceServo, AngularMotor ... Follow decision 7: a `TypeProcessor`
   subclass with flat prestep/impulse layouts plus an `IConstraintDescription`. Solver add/remove/batching is generic.
3. **More shapes.** Cylinder and ConvexHull testers (need GJK/MPR style `DepthRefiner`), Triangle, then Compound and
   Mesh (needs the nonconvex manifold path: `NonconvexContactManifold`, contact types 8-21, child callbacks).
4. **Tree quality.** Port the binned builder and `Refine2` to replace `BroadPhase`'s periodic reinsertion rebuild.
5. **CCD.** Port `ContinuousDetection` sweeps (`SweepTaskRegistry`) for `CONTINUOUS` collidables.
6. **Performance.** Profile the solver loop (scratch objects are reused; most cost is in contact solving) and consider
   batching by body for cache locality, or the Java Vector API for the box tester and solver once it leaves incubation.
7. **Publishing.** `bepuphysics` already produces sources/javadoc jars and a `maven-publish` publication
   (`com.codewalker:bepuphysics4j`); add the repository and signing config when ready.

Git: commit `5db69e8` (module setup, math, shapes, tree) is on `master`. Everything after it (bodies, solver,
narrow phase, simulation, tests, demos) is uncommitted in the working tree.
