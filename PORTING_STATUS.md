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
11. **Sleeping islands.** `IslandSleeper` follows bepu's scheduling (1% of active bodies as traversal starts per frame,
    stop after 0.5% slept / 1% traversed) and traverses constraints through all connected bodies, kinematics included,
    so an active and a sleeping body are never constrained together. A sleeping island is:
    - a `BodySet` in `Bodies.sets[setIndex]` (set ids from an `IdPool`, 0 = active), with bodies keeping their handles
      and constraint lists;
    - its collidables moved to the broad phase **static tree** (leaves keep their packed body reference);
    - its constraints moved out of the batches into `Solver.SleepingConstraint` records (handle, type, body handles,
      prestep and impulse copies), `Solver.handleToSetIndex[handle] = setIndex`, handles unchanged;
    - its pair cache entries moved into `NarrowPhase` per-set storage, restored with current freshness on wake.

    `BroadPhase.LeafMoveListener` (installed by `Simulation`) fixes the broad phase index of whatever moved, body in any
    set or static. When the narrow phase wants a **new** constraint between an active and a sleeping body during
    dispatch, it queues the set and the pair; `flush` wakes the sets after traversal and retests those pairs before
    stale removal (bepu's `PendingSetAwakenings`). Wake triggers as in bepu: `BodyReference.setAwake`,
    `Bodies.remove/applyDescription/setShape`, `Solver.add/remove/applyDescription`, and static add/remove/move
    (wakes sleeping bodies overlapping the old/new static bounds). Like bepu, `applyImpulse` does not wake.
13. **Depth refiner and support finders.** `DepthRefiner<A, B>` is a scalar port of bepu's `DepthRefiner` (Tootbird
    search). One implementation always tracks the witness point on A (bepu has a plain and a witness variant with the
    same normal/depth). The normal points from A toward B in A's local space; testers call it with the shapes swapped
    (`refiner.findMinimumDepth(b, a, localOffsetA, rA, ...)`) to get a B-to-A normal in B's space, as bepu does.
    `SupportFinder<T>` replaces `ISupportFinder` (constants `SPHERE`, `CAPSULE`, `BOX`, `CYLINDER`; spheres/capsules
    report their core and a margin). Differences from bepu's wide code: when a lane terminates on an edge the edge
    weights are always recorded (bepu only does so if another lane is still active), and an early exit still adds the
    margins to the depth. Deep penetrations can converge to a local (not global) minimum depth, as in bepu.
12. **Joint/constraint framework.** Every bepu constraint is a description class in `physics.constraints` implementing
    `IConstraintDescription` (`constraintTypeId`, `createTypeProcessor`, `applyDescription`/`buildDescription` against the
    flat prestep array) with a nested `Processor` and bepu's `BatchTypeId` as `TYPE_ID`. Prestep layouts follow the C#
    field order (`Prestep` has put/get helpers for Vector3, Quaternion, SpringSettings, ServoSettings, MotorSettings).
    Processors extend `OneBodyTypeProcessor`, `TwoBodyTypeProcessor` or `MultiBodyTypeProcessor` (3-4 bodies; Area and
    Volume) and implement scalar `warmStart`/`solve` over poses, world inertias and velocities. Shared math is in
    `ConstraintMath` (springiness/motor softness, servo bias clamping, impulse clamping, ball socket helpers).
    Multi-row joints (Weld 6, Hinge 5, SwivelHinge 4 rows) use `JacobianRows`: it builds J M^-1 J^T from explicit rows
    and solves it with an LDL^T factorization instead of bepu's hand-expanded Symmetric4x4/5x5/6x6 inverses (same
    result, far less code). Kinematic bodies have zero world inertia, so joints to kinematic anchors need no special case.
    Deliberate deviations from bepu: `AngularAxisGearMotor.solve` applies the corrective impulse (bepu applies the
    accumulated impulse, which looks like a bug). Kept quirks: `AngularHinge` does not scale its bias by CFM, and the
    vector servo bias ignores `baseSpeed` beyond the overshoot clamp, as in bepu.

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
- [x] Shapes: Cylinder (bounds, inertia, ray test)
- [ ] Shapes: Triangle, ConvexHull, Compound, BigCompound, Mesh
- [x] Bodies, BodySet, BodyReference, Statics (active and sleeping sets)
- [x] BroadPhase (active + static trees; active tree rebuilt by reinsertion every 32 frames as a refinement stand-in)
- [x] PoseIntegration / PoseIntegrator (all three AngularIntegrationModes, bounding box prediction, sleep candidacy,
      integrateAfterSubstepping incl. allowSubstepsForUnconstrainedBodies)
- [x] Solver: batches with referenced-handle sets, fallback batch, substepping, velocity iteration scheduler,
      kinematic/dynamic transitions (removes kinematic-only constraints, as bepu), handle/location bookkeeping,
      sleeping constraint storage
- [x] Constraints: SpringSettings, Helpers.BuildOrthonormalBasis, convex contacts (1-4 contacts, one/two body)
- [x] Constraints: all 30 joint/limit/servo/motor types of bepu (type ids 22-47, 52-55): BallSocket(+Servo/Motor), Hinge,
      AngularHinge, SwivelHinge, AngularSwivelHinge, Weld, AngularServo/Motor, OneBodyLinear/AngularServo/Motor,
      DistanceServo/Limit, CenterDistanceConstraint/Limit, LinearAxisServo/Motor/Limit, PointOnLineServo,
      AngularAxisMotor, AngularAxisGearMotor, SwingLimit, TwistServo/Limit/Motor, AreaConstraint (3 bodies),
      VolumeConstraint (4 bodies). ServoSettings, MotorSettings. See decision 12.
- [ ] Constraints: nonconvex contacts (type ids 8-21)
- [x] Pair testers: sphere-sphere, sphere-capsule, sphere-box, capsule-capsule, capsule-box, box-box
      (with ManifoldCandidateHelper reduction), sphere-cylinder, capsule-cylinder, box-cylinder, cylinder-cylinder
- [x] DepthRefiner (with witness) and SupportFinder for sphere, capsule, box, cylinder (decision 13)
- [x] NarrowPhase (convex path), PairCache, CollidableOverlapFinder, CollisionTaskRegistry, PairMaterialProperties,
      INarrowPhaseCallbacks
- [x] Simulation, ITimestepper/DefaultTimestepper, ray casts against convex shapes (`Simulation.rayCast`)
- [x] Sleeping: IslandSleeper (incl. forced sleep), IslandAwakener (body/constraint/set/bounds), pair cache sleeping
      sets, deferred awakening from the narrow phase (see decision 11)
- [ ] Sleeper: multithreaded traversal, `Simulation.Awakener` fine-grained APIs beyond the above
- [ ] Continuous collision detection sweeps (ContinuousDetection.CONTINUOUS falls back to speculative only)
- [ ] Sweep queries, BatchedCollisionTests, compound/mesh children in the narrow phase
- [ ] Multithreading (IThreadDispatcher)

### Tests (library only, `./gradlew :bepuphysics:test`, 86 tests)
- `MathTest`, `LongIntMapTest`, `TreeTest` (brute force comparison of self/intertree/volume queries, add/remove/refit)
- `PairTesterTest` (known configurations, A/B flip consistency for all mixed pairs, random box-box robustness)
- `SimulationTest` (free fall vs analytic, resting sphere/box/capsule, tilted box settling, 8 box stack, mixed pile,
  body removal during simulation, kinematic pushing, kinematic/dynamic toggling, ray casts)
- `SleepingTest` (resting box sleeps and stays put, wake restores contact, stack sleeps as one island, a dropped body
  wakes a sleeping body in the same frame, removing sleeping bodies/statics, adding statics wakes overlapping bodies,
  forced sleep, 40 independent islands with set id reuse, kinematic-only constraint removal). Every step checks
  handle/set/leaf/constraint consistency and validates both trees.
- `CylinderTest` (bounds tightness, inertia, ray tests, DepthRefiner vs a 20k-direction brute force minimum for
  cylinder/cylinder, cylinder/box, box/capsule, cylinder/sphere, known manifolds for every cylinder pair, A/B flip
  consistency and finiteness over 2000 random pairs) and `CylinderSimulationTest` (upright and lying rest, rolling
  without slipping, a 6 cylinder stack, a 120 body mixed pile in a walled arena).
- `ConstraintTest` and `MoreConstraintsTest` (behavioral checks per joint type: pendulum/chain anchors hold, weld keeps
  relative pose and falls as one body, hinge removes off-axis rotation and conserves momentum about the axis, servos
  converge to targets and respect maximum speed, motors reach target velocities and respect maximum force, limits
  only act outside their range, swing/twist limits bound the angle, area/volume are restored, description round
  trips incl. 3-body constraints, a jointed island sleeps and wakes with its joint intact, joints + contacts stress).

### Demos
- `demos:common`: `DemoHarness` (fixed 60 Hz stepping, scene switching, shooting spheres, shape visitor), `FreeCamera`,
  `DemoCallbacks` (ports of DemoNarrowPhaseCallbacks / DemoPoseIntegratorCallbacks), scenes `PyramidScene`,
  `MixedPileScene` (now including cylinders), `TowerScene`, `JointsScene` (rope bridge of ball sockets carrying crates, hinged motorized
  windmill with a welded cross blade, distance-limit chain with a weight, an elevator driven by LinearAxisServo +
  PointOnLineServo + AngularServo whose target changes every 8 s), plus `HeadlessBenchmark` (runs all scenes without rendering).
- `demos:lwjgl`, `demos:jme`, `demos:libgdx`: viewers for the shared scenes. Run with `./gradlew :demos:lwjgl:run`
  (or `:demos:jme:run`, `:demos:libgdx:run`). Each supports `-Dbepu.screenshot=<file> -Dbepu.scene=<n>
  -Dbepu.screenshotFrames=<frames>` (via `JAVA_OPTS` on the installDist scripts) to render a fixed number of
  deterministic steps, save a PNG and exit; that is how the viewers were checked.
- Sleeping bodies are drawn dimmed; HUDs show total bodies, sleeping bodies and active constraints.
- Headless timings on the dev machine (600 frames, averaged incl. settling): pyramids 420 boxes ~0.34 ms/step (all
  asleep after settling; ~2.3 ms while awake), mixed pile 600 bodies ~0.85 ms (kept awake by the kinematic paddle),
  plank tower 288 bodies ~0.42 ms (asleep after settling; ~1.5 ms while awake), joints 48 bodies / 72 constraints
  ~0.2 ms (kept awake by the windmill motor).
- Known demo quirk: the mixed pile's kinematic paddle sits on the ground (y 0..1), so it crushes bodies caught under
  it into the floor (the benchmark's min y can be ~0).
- Known demo quirk: in the mixed pile, bodies pushed over the walls eventually roll off the 40x40 ground and fall
  forever (happens with sleeping disabled too). Consider removing bodies below some height.

## Next steps
Updated at the end of every session. Pick up from the top.

1. **ConvexHull.** `ConvexHullHelper` (hull construction from points), `ConvexHull` (face/vertex bundles, bounds,
   inertia, ray test, `ConvexHullSupportFinder`), then the testers (sphere/capsule/box/cylinder/hull vs hull; all use
   `DepthRefiner`, already ported). Bepu stores hull points in `Vector3Wide` bundles; a flat `float[]` or `Vector3[]`
   is enough scalar.
2. **Triangle.** Shape + testers (sphere/capsule/box/cylinder/triangle/hull vs triangle), then Mesh and Compound with
   the nonconvex manifold path (`NonconvexContactManifold`, contact types 8-21, child callbacks).
3. **Collision filtering for joints.** Bepu's demos use per-body `CollidableProperty` filters so jointed bodies don't
   collide; the Java demos avoid it with gaps between linked bodies. Port the `SubgroupCollisionFilter` helper (demo
   side) and use it in `INarrowPhaseCallbacks.allowContactGeneration`.
4. **Tree quality.** Port the binned builder and `Refine2` to replace `BroadPhase`'s periodic reinsertion rebuild.
5. **CCD.** Port `ContinuousDetection` sweeps (`SweepTaskRegistry`) for `CONTINUOUS` collidables.
6. **Performance.** Profile the solver loop (scratch objects are reused; most cost is in contact solving) and consider
   batching by body for cache locality, or the Java Vector API for the box tester and solver once it leaves incubation.
   `JacobianRows` re-factorizes per solve call; caching the factorization per substep would help large welded structures.
7. **Publishing.** `bepuphysics` already produces sources/javadoc jars and a `maven-publish` publication
   (`com.codewalker:bepuphysics4j`); add the repository and signing config when ready. `LICENSE` (Apache 2.0) and
   `NOTICE` (credits bepuphysics2) are at the repo root and packaged into every jar's `META-INF`.

Git: on `master`: `5db69e8` (module setup, math, shapes, tree), `9f74519` (stage 1: bodies, solver, narrow phase,
simulation, tests, demos), `ee91a99` (stage 2: sleeping islands, LICENSE/NOTICE), `035743f` (stage 3: joint
constraints, joints demo). Cylinders (shape, DepthRefiner, testers, tests, demo rendering) are uncommitted.
