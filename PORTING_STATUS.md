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
9. **Narrow phase runs immediately.** There are no SIMD collision batches: each broad phase overlap is tested at once through
   `CollisionTaskRegistry` (testers registered for typeA <= typeB, manifolds flipped otherwise), then the pair cache
   creates, updates or replaces the contact constraint (impulses redistributed by feature id as in
   `NarrowPhase.RedistributeImpulses`). Pairs not refreshed in a frame are removed in `NarrowPhase.flush`.
   `Solver.ConstraintRemovedListener` keeps the pair cache consistent when constraints are removed elsewhere
   (e.g. body removal). Pairs involving compounds or meshes go through `CompoundCollisions` instead (decision 16).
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
    `SupportFinder<T>` replaces `ISupportFinder` (constants `SPHERE`, `CAPSULE`, `BOX`, `CYLINDER`, `CONVEX_HULL`; spheres/capsules
    report their core and a margin). Differences from bepu's wide code: when a lane terminates on an edge the edge
    weights are always recorded (bepu only does so if another lane is still active), and an early exit still adds the
    margins to the depth. Deep penetrations can converge to a local (not global) minimum depth, as in bepu.
14. **Convex hulls.** `ConvexHull` stores plain arrays instead of bepu's SIMD bundles: `points` (relative to the center
    of mass; hull vertex index = array index, so bepu's `HullVertexIndex` bundle/inner pairs become ints and feature ids
    match bepu's `bundle << shift + inner`), `boundingPlaneNormals`/`boundingPlaneOffsets` per face, and
    `faceVertexIndices`/`faceToVertexIndicesStart`. `copy()` shares the arrays, like copying the C# struct shares
    buffers. `ConvexHullHelper.computeHull`/`createShape` are scalar ports of the gift wrapping builder (undirected
    edge face counts use a `HashMap<Long, Integer>`). The hull testers use the scalar `ManifoldCandidates.reduceInto`
    (port of the pointer based `ManifoldCandidateHelper.Reduce`) and share setup in `ConvexHullTestHelper`.
    `maximumAngularExpansion` returns the maximum radius, as bepu's `ConvexHullWide.GetBounds` does.
    Deliberate deviation: `CylinderConvexHullTester.projectOntoCap` adds `localNormal * t`; bepu subtracts it, which
    moves hull vertices away from the cap plane (`CylinderPairTester.ProjectOntoCapA`, the same helper, adds it). With a
    tilted normal, bepu's version puts cap contacts in the wrong place with depths beyond the real penetration.
    Known limitation inherited from bepu: for near-coplanar inputs (nearly coincident points, dense or lattice-like
    points on curved surfaces) the builder can emit a face that overlaps an existing nearly coplanar one. Coplanar
    points are grouped with a 1e-4 * radius plane epsilon, but faces merge only when the normals agree within 1e-6, and
    a merged face keeps its original normal. Collisions and ray tests are unaffected; the volume/inertia double count
    the overlapped area's tetrahedra (small).
    The builder reproduces bepu's hulls exactly (same faces, winding and vertex order, hence the same feature ids; 300
    of 300 reference hulls): the farthest-point searches emulate bepu's SIMD tie breaking (per lane of
    `BUNDLE_WIDTH = 8`, then across lanes, as `Vector<float>` on AVX2), and it divides where bepu divides instead of
    multiplying by a reciprocal, because symmetric inputs (box corners, Fibonacci spheres) tie up to the last bit.
15. **Triangles and the bepu reference harness.** `Triangle` (shape id 3) is one sided: the solid side faces along
    `cross(ac, ab)`, rays only hit that side, and every triangle tester rejects shapes behind it
    (`BACKFACE_NORMAL_DOT_REJECTION_THRESHOLD = -1e-2`) or degenerate triangles (`DEGENERATE_TRIANGLE_EPSILON`). This
    holds whichever body is static: a dynamic triangle falls through the ground when its back faces it, as in bepu.
    Testers: sphere, capsule, box, cylinder (depth refiner with `SupportFinder.PRETRANSFORMED_TRIANGLE`), triangle pair
    and hull (depth refiner + `reduceInto`). Contact 0 gets `MeshReduction.FACE_COLLISION_FLAG` when the normal is
    within `MINIMUM_DOT_FOR_FACE_COLLISION` of the face normal, for `MeshReduction` (decision 16). Deliberate deviations:
    - `SphereTriangleTester` compares the local triangle normal with the contact normal transformed into the
      triangle's local space; bepu dots the local normal with the *world* normal, so for a rotated triangle it accepts
      back side contacts and rejects front side ones (about 22% of random rotated cases differ).
      `TriangleTest.oneSidedForAllShapesUnderRotation` fails on bepu's version.
    - `CapsuleTriangleTester.testEdge`: the second fallback normal is normalized by its own length (bepu divides by the
      first fallback's length).
    **Reference harness:** `tools/bepu-reference` is a .NET console app that compiles bepu's sources from
    `../bepuphysics2` (override with `-p:BepuSource=...`) and writes gzipped reference data into
    `bepuphysics/src/test/resources/bepu-reference/`: `convex-pairs.txt.gz` (100 random cases per ordered pair of
    sphere/capsule/box/cylinder/triangle/hull, 3600 in all, run through bepu's real `CollisionBatcher` incl. pair
    flips; triangle cases biased toward the solid side) and `hulls.txt.gz` (300 hulls, a quarter of them Fibonacci
    spheres). Regenerate with `cd tools/bepu-reference && ~/.dotnet/dotnet run -c Release`; `dotnet run -c Release --
    hull x0 y0 z0 x1 ...` prints bepu's hull for a point set. It also writes `trees.txt.gz` (binned builds and
    multi-frame broad phase refinement runs, see `WriteTrees`); `dotnet run -c Release -- trees` regenerates only that. `serialization.txt.gz` holds bepu's serialized meshes and
    trees (`WriteSerialization`; `-- serialize` regenerates only that). `BepuReferenceTest` compares counts, normals, contact
    offsets/depths (2e-3) and feature ids. Closed form testers match to ~1e-7; the iterative depth refiner kinds
    (cylinder pairs, triangle-cylinder) differ by up to ~5e-3 in contact placement and occasionally by one contact
    or feature id at near ties; at most 2 such cases per pair kind are allowed. The deviations above (S-T, Y-H) are
    excused explicitly.
16. **Compounds, meshes and nonconvex contacts.** Shapes: `Compound` (id 6, brute force child queries), `BigCompound`
    (id 7, children in a `Tree`) and `Mesh` (id 8, unscaled `Triangle[]` in a `Tree`, with a scale; `getLocalChild`
    returns the scaled triangle), all `IBoundsQueryableCompound` (`findLocalOverlaps`, `computeBounds`, `rayTest` with
    child indices); `CompoundChild`, `CompoundBuilder` (dynamic/kinematic, with or without recentering),
    `MeshInertiaHelper` (closed and open mesh inertia). BigCompound and Mesh trees are built with the binned builder
    like bepu's, so the trees, and the order in which overlaps are visited, match bepu's.
    **Collision path:** `CompoundCollisions` replaces bepu's compound collision tasks, overlap finders and
    continuations, executed immediately: the pair is put in bepu's task order (lower shape type first), each child of
    the task's A (or the convex A) is bounded in B's local space and expanded by the relative motion
    (`expandLocalBoundingBoxes`, port of `BoundingBoxHelpers.ExpandLocalBoundingBoxes`; the cap is the speculative
    margin unless either collidable's continuity allows more), B's overlapping children are tested with the convex
    testers in the pair's original order through the child callbacks, mesh children are smoothed by `MeshReduction`
    (port of `ReduceManifolds`, brute force below 128 triangles, local queries above, skipped above 1024) once per
    child of A, and `NonconvexReduction` combines the child manifolds: one contributing child gives a
    `ConvexContactManifold`, more give a `NonconvexContactManifold` (up to 4 contacts chosen by bepu's distinctiveness
    heuristic, feature ids `id ^ (childA << 8) ^ (childB << 16)`). `IContactManifold` is the common interface.
    `INarrowPhaseCallbacks.configureContactManifold` takes an `IContactManifold`; bepu's child callbacks are default
    methods (`allowContactGeneration(worker, pair, childA, childB)`, `configureContactManifold(worker, pair, childA,
    childB, ConvexContactManifold)`). `IRayHitHandler.onRayHit` gets bepu's child index, with `allowTest(collidable,
    childIndex)` for children.
    **Constraints:** `ContactNonconvexTypeProcessor(contactCount 2-4, twoBody)` generalizes bepu's 6 nonconvex types and
    keeps their ids (`8 + count - 2`, `+ 7` for two bodies): per contact a penetration limit and tangent friction
    (bounded by friction * that contact's penetration impulse), no twist friction. Prestep: `offsetB.xyz` (two body),
    friction, spring frequency, twice damping ratio, max recovery velocity, then `[offsetA.xyz, depth, normal.xyz]` per
    contact; impulses `[tangent.xy, penetration]` per contact. A nonconvex manifold with one contact uses the convex
    1-contact constraint with that contact's normal, as bepu does. Impulse redistribution reads penetration impulses
    at the index of the old constraint's type.
    **Bounds:** a compound body's bounds merge each child's bounds expanded by the child's own velocity (angular
    contribution clamped to the child's offset), the speculative margin is the children's maximum (port of
    `Compound.AddChildBoundsToBatcher`); mesh bodies use bepu's homogeneous compound estimate from the bounds.
    `Shapes.recursivelyRemoveAndDispose` removes compound children.
    Deliberate deviations: bepu's `ExpandLocalBoundingBoxes` passes `GetAngularBoundsExpansion` its arguments in the
    wrong order for B's rotation (dt in the radius slot), which clamps the expansion to roughly dt; the port passes
    them in the intended order (only matters for spinning compound/mesh Bs). Triangles of child pairs rejected by the
    child callback are still loaded for the mesh reduction (bepu leaves them uninitialized).
    **Reference:** `tools/bepu-reference` also writes `compound-pairs.txt.gz` (60 random cases per ordered pair of
    convex x {Compound, BigCompound, Mesh} and among those three, 2700 in all, with random velocities and expansion caps,
    through `CollisionBatcher.Add` with velocities; angular velocity only on bepu's task A because of the deviation
    above). It also records the order bepu tested child pairs (`AllowCollisionTesting`) and bepu's raw child manifolds
    (`OnChildPairCompleted`). `CompoundReferenceTest` checks that the port visits child pairs in bepu's order in every case
    (the mesh reduction depends on it: the first blocking triangle supplies the corrected normal) and runs with `SphereTriangleTester.referenceBackFaceTest` (bepu's back face test, decision 15).
    The tested child pair sets match bepu exactly in every case; every case whose child manifolds match bepu's gives the
    same final manifold except one (a contact on a vertex shared by several triangles, where a last bit difference flips
    bepu's 1e-6 edge infringement test); 37 cases differ through a child manifold that already differs (hull and
    cylinder refiner divergence, as in `BepuReferenceTest`).
12. **Joint/constraint framework.** Every bepu constraint is a description class in `physics.constraints` implementing
    `IConstraintDescription` (`constraintTypeId`, `createTypeProcessor`, `applyDescription`/`buildDescription` against the
    flat prestep array) with a nested `Processor` and bepu's `BatchTypeId` as `TYPE_ID`. Prestep layouts follow the C#
    field order (`Prestep` has put/get helpers for Vector3, Quaternion, SpringSettings, ServoSettings, MotorSettings).
    Processors extend `OneBodyTypeProcessor`, `TwoBodyTypeProcessor` or `MultiBodyTypeProcessor` (3-4 bodies; Area and
    Volume) and implement scalar `warmStart`/`solve` over poses, world inertias and velocities. Shared math is in
    `ConstraintMath` (springiness/motor softness, servo bias clamping, impulse clamping, ball socket helpers).
    Multi-row joints (Weld 6, Hinge 5, SwivelHinge 4 rows) follow bepu's hand-expanded effective masses (Weld's 6x6
    LDL^T solve, Hinge's 5x5 block inverse, SwivelHinge's 4x4 inverse) written out in scalars; they first used a
    generic `JacobianRows` helper (dense J M^-1 J^T from explicit rows, LDL^T factored), replaced in decision 24. Kinematic bodies have zero world inertia, so joints to kinematic anchors need no special case.
    Deliberate deviations from bepu: `AngularAxisGearMotor.solve` applies the corrective impulse (bepu applies the
    accumulated impulse, which looks like a bug). Kept quirks: `AngularHinge` does not scale its bias by CFM, and the
    vector servo bias ignores `baseSpeed` beyond the overshoot clamp, as in bepu.
17. **Continuous collision detection (sweeps).** Package `physics.collisiondetection.sweeptasks` ports bepu's
    `SweepTask`/`SweepTaskRegistry` (`SweepTaskRegistry.createDefault()` = `DefaultTypes.CreateDefaultSweepTaskRegistry`,
    same pairs, no mesh-mesh) with bepu's flip rules (the filtered sweep flips same-type pairs too).
    `ConvexPairSweepTask` is bepu's conservative advancement root finder with its Unoffset/Offset modifiers; it takes
    `DistanceLanes.COUNT = 8` samples per iteration (`Vector<float>.Count` on AVX2) so it walks through the same samples.
    Distance testers: sphere-sphere/capsule/cylinder/box/triangle, capsule-capsule/box per lane, everything else
    `GJKDistanceTester`, which emulates bepu's 8 SIMD lanes exactly (the lanes are coupled: reduction steps run only
    while some lane needs them, and terminated lanes keep updating their distance). Compound tasks:
    `ConvexCompoundSweepTask` (Compound/BigCompound), `ConvexHomogeneousCompoundSweepTask` (mesh),
    `CompoundPairSweepTask`, `CompoundHomogeneousCompoundSweepTask`; children are found with
    `IBoundsQueryableCompound.findLocalOverlaps(min, max, sweep, maximumT, ...)` (Compound brute force, BigCompound and
    Mesh through the new `Tree.sweep`, an exact port of bepu's sweep traversal) using `SweepBounds` (bepu's
    `GetLocalBoundingBoxForSweep` overloads); the earliest child hit wins.
    **Narrow phase** (port of `AddBatchEntries`): if either collidable is `CONTINUOUS` and a sweep task exists, the pair
    is swept when `(|wA| rA + |wB| rB + |vB - vA|) dt > speculativeMargin` (radii are half the broad phase leaf
    diagonals); the minimum progression and convergence threshold are the smaller of the continuous collidables', with 25
    iterations and the child callback as filter. On a hit the pair is tested at t1 (orientations from the scalar
    `PoseIntegration.integrate`, offset advanced by the relative velocity) and every contact's depth is rewound to the
    frame start (`depth -= dot(wB x (offset - offsetB) - wA x offset + vB - vA, normal) * t1`), as bepu's CCD
    continuation does; otherwise the pair is discrete. `NarrowPhase.sweepTaskRegistry` is public for custom tasks.
    **Fidelity changes made for this** (they change all simulations slightly): `MathHelper.sin/cos/acos` are bepu's
    approximations; `PoseIntegration.integrate` is bepu's scalar form (normalizes by dividing by the length) and
    `integrateHalfDt` the wide form (multiplies by the inverse length), which `PoseIntegrator` now uses as bepu's
    `TypeProcessor` does; `Box.maximumAngularExpansion` uses the smallest half extent (bepu's current version);
    `IConvexShape.computeAngularExpansion` is bepu's `ComputeAngularExpansionData` (differs from the bounds value only
    for hulls: max - min radius).
    **Deliberate deviations:** (a) bepu's overlap finders cast the sweep displacement (relative velocity * dt) with the
    ray range [0, maximumT = dt], so the child query covers only dt of the motion (1/60 at 60 Hz) and continuous
    compounds and meshes still tunnel; confirmed in bepu itself (`tools/bepu-reference ccdcheck`: a continuous compound
    at 300 u/s passes a thin box wall, a sphere passes a mesh wall). The port casts over the whole displacement
    (`SweepBounds.OVERLAP_QUERY_T = 1`). (b) bepu's convex-mesh sweep passes the triangle index to the filter in child A's
    slot when unflipped; the port passes it as the mesh's child index like the other tasks.
    **Behavior to know:** contacts are created at t1 only within the speculative margin, so a compound child trailing the
    first impact by more than the margin gets no contact that frame; the default thresholds (1e-3) let t1 land up to
    1e-3 * speed past first contact; and soft contacts (30 Hz at one substep) leave a few percent of a huge approach
    speed for the next frame, which a zero thickness one sided mesh can't catch. All as in bepu.
    **Reference:** `tools/bepu-reference` writes `sweeps.txt.gz` (1600 random sweeps over all 66 registered ordered type
    pairs incl. compounds and meshes, random linear/angular velocities, both threshold settings, 780 hits; maximumT = 1
    so bepu's overlap queries match the port's). `SweepReferenceTest`: 1597 match bepu bit for bit (hit, t0, t1,
    location, normal); the other 3 are hull cases a few ulps apart.
18. **Queries: Simulation.sweep and CollisionBatcher.** `Simulation.sweep(IConvexShape, pose, velocity, maximumT,
    ISweepHitHandler[, minimumProgression, convergenceThreshold, maximumIterationCount])` ports `Simulation.Sweep`: the
    shape's bounds (expanded for rotation) are swept through the active then the static tree (`BroadPhase.sweep`, one
    shared `Tree.TreeRay` so a maximumT lowered by the handler carries over, as in bepu), and each candidate is swept with
    the registered task, the targets treated as stationary. The short overload estimates the termination conditions
    from the shape size like bepu. `BroadPhase.getOverlaps(min, max, ...)` ports the box query.
    `CollisionBatcher` + `ICollisionCallbacks` port bepu's standalone pair testing API: same signatures (`add` with
    shapes or `TypedIndex`es, with or without velocities and maximum expansion; `flush`), but each pair is tested as it
    is added through the narrow phase's own paths (`CollisionTaskRegistry.test` / `CompoundCollisions.test`) and its
    callbacks run before `add` returns; `flush` does nothing. Bepu only promises results by the end of `flush`, so code
    written for it works unchanged. Because of deviation (a) of decision 17, a sweep against a compound or mesh after
    the handler lowered maximumT below 1 still covers the whole remaining motion in the port, while bepu's child query
    then covers only maximumT^2 of it and can miss the closest hit.
    **Reference:** `tools/bepu-reference simsweeps` writes `simulation-sweeps.txt.gz`: a scene of 27 statics and 14
    kinematic bodies of every shape type (incl. compounds, BigCompounds, meshes) and 300 random convex sweeps through
    it with maximumT = 1, run with an all hits handler and a closest hit handler. `SimulationSweepReferenceTest`: the
    same collidables are hit as in bepu, 188 of 190 hits bit for bit (t, location, normal); the closest hit is the
    earliest of bepu's all hits pass (bepu's own closest pass misses it in 4 sweeps, the maximumT^2 issue above).
19. **Performance notes (single threaded).** Profiled with JFR (execution and allocation samples) over all demo scenes.
    Done: `MeshReduction` is an instance (one per `CompoundCollisions`) whose test triangles and scratch are reused and
    refilled in place with the same arithmetic; `Matrix3x3.multiplyTransposed/multiplyByTransposed` compute directly
    (same operation order, no temporary); `PoseIntegrator` passes a scratch matrix to `rotateInverseInertia`; the
    narrow phase reuses one compound child callback object. Allocation over the benchmark dropped from ~6 GB to
    ~0.8 GB (what remains is mostly the `CollidableReference`/`CollidablePair` records handed to the narrow phase
    callbacks, kept because they are public API values); results are unchanged (all reference tests still bit exact).
    Findings: the ragdoll scene is ~75% solver (convex contacts ~40% of that, then hinge, twist/swing limits, ball
    sockets, angular motors) at ~70 ns per constraint per iteration; the mesh terrain is ~80% narrow phase (a quarter in
    `TrianglePairTester`, from the mesh crates against the terrain, which is legitimate work). Tried without measurable
    gain, so not worth repeating: per type copies of the two body solve loop (the shared loop's call is megamorphic and
    not inlined, but that costs little) and rewriting the contact penetration solve with local floats instead of
    scratch `Vector3` fields (the JIT already keeps them in registers). JFR attributes many solver samples to the first
    prestep read of each constraint (`Prestep.get`); that is sampling skew at the start of the inlined body, not a
    real cost. Remaining levers are structural: multithreading (constraint batches already guarantee no shared bodies,
    as bepu relies on; done, decision 20) and flat body storage instead of per body objects.
20. **Multithreading.** `Simulation.timestep(dt, IThreadDispatcher)` (bepu's signature; `ITimestepper.timestep` takes
    the dispatcher, null means single threaded) spreads the stages over workers and gives **bit identical** results to
    a single threaded step (`MultithreadingTest` steps a mixed scene both ways in lockstep and compares every body
    bitwise; all demo scenes were checked the same way for 300-400 frames at 3, 8 and 32 threads).
    `ThreadDispatcher` (port of bepu's) keeps daemon workers that spin briefly after a dispatch and then park; each
    dispatch is published as one immutable job so a worker left out of one dispatch can't mix it with the next; worker
    exceptions are rethrown on the caller. What runs in parallel:
    - Bounding box prediction and post-solve integration: blocks of 64 bodies, a `PoseIntegrator` copy per worker
      (own scratch, passes its worker index to the callbacks).
    - Solver: one dispatch per solve; workers walk the same stage sequence (substep updates plus constrained kinematic
      integration, then warm start and each velocity iteration batch by batch), claiming blocks of 8-32 constraints
      (about 4 per thread per batch, decision 25), with a spinning barrier between stages. Batch blocks are claimed with
      affinity (decision 26): worker w first takes the w-th slice of each batch through per block claim stamps, then
      steals what's left; substep update blocks come from a shared counter (the last arriver at a barrier resets it). Constrained dynamic bodies are integrated inside the warm start, right before the
      block holding their first constraint (bepu's integration responsibilities, decision 25). Constraints in a
      batch share no dynamic body, so their order doesn't matter. Runs of consecutive single block batches and the
      fallback batch (which may share bodies) are executed by worker 0 in order. Type processors keep scratch in
      fields, so each worker gets copies (`TypeProcessor.createWorkerCopy`, default: the no-argument constructor;
      contact processors override it). Workers per solve = the average number of blocks per batch (at least 2): every
      batch ends in a barrier all workers pass, so more workers only add synchronization.
    - Narrow phase: the overlap finder still traverses the trees on one thread but collects the overlaps;
      `NarrowPhase.handleOverlaps` tests them in parallel (blocks of 16; per worker `PairWorker` with its own
      `CompoundCollisions`, scratch, and copies of the collision and sweep task registries, refreshed when a registry's
      `version` changes) and then applies the results to the pair cache and solver **in overlap order** on the calling
      thread, so constraint handles, batches and island wakeups come out exactly as in the sequential path. Testers and
      sweep tasks copy themselves (`createWorkerCopy`; default reflective no-argument constructor). Tree volume and
      sweep queries take their traversal stacks from a per thread pool (`TraversalStacks`), so a mesh or BigCompound
      can be queried by several workers at once (and nested queries on one thread work).
    - Callbacks must be thread safe (as in bepu): narrow phase and integrator callbacks are called from several workers
      with their worker index.
    - Overlap finding (second pass, decision 22): the active tree's self test and active-vs-static test are split into
      jobs, persistent pairs are updated in place on the workers, and expensive compound/mesh pairs share their child
      tests between workers.
    Not parallel: broad phase refinement (15-40 us/step in the demos), the sleeper (~3 us/step), tree builds (only
    when a mesh or BigCompound is created) and the ordered narrow phase apply of new/removed constraints. Timings
    (ms/step, frames 100-400, best of 3; 1 thread -> 8 threads on a 16 core/32 thread Ryzen 9 5950X, after decision
    22): mixed pile 0.76 -> 0.32, plank tower 0.28 -> 0.11, joints 0.11 -> 0.11 (too small to split), mesh terrain
    2.69 -> 0.60 (0.84 before decision 22), ragdolls 4.08 -> 1.26 (1.49 before), continuous detection 0.31 -> 0.17.
    More threads were slower on that machine
    (ragdolls 1.7 ms at 16, 2.0 at 32, terrain flat): even the single threaded broad phase update got ~30% slower with
    32 workers alive, so it is the machine (SMT siblings, clocks under load, two CCDs) rather than scheduling
    overhead; shorter idle spinning or fewer solver workers didn't change it. Hence `ThreadDispatcher` has no default
    thread count, and the demos use `-Dbepu.threads`, default min(8, processors) (the HUDs show the count).
21. **Publishing.** No third party Gradle plugins: `maven-publish` + `signing` publish to a local `staging` repository
    (`bepuphysics/build/staging-deploy`, cleaned first), `verifyStaging` checks it (release version, main/sources/
    javadoc jars and POM present, every artifact with `.asc`, `.md5`, `.sha1`, POM with name, description, url,
    licenses, developers, scm), `centralBundle` zips it without `maven-metadata*` for the Central Portal, and
    `publishToCentralPortal` posts the bundle to the Portal publisher API (multipart upload with a bearer token,
    `USER_MANAGED` by default so a human presses "Publish"). The version comes from `-PreleaseVersion` (default
    `0.1.0-SNAPSHOT`); releases must be signed (`signingKey`/`signingPassword` in memory, or `-PuseGpgCmd`), snapshots
    are signed only when a key is given. Secrets only come from Gradle properties. The jar manifest has
    `Automatic-Module-Name: com.codewalker.bepu`. Checked with a throwaway key: all signatures and checksums verify,
    unsigned releases and snapshot bundles are refused, the upload task refuses to run without a token, and a separate
    Gradle project resolved the staged 0.1.0 (Gradle module metadata) and ran a multithreaded simulation. Nothing was
    uploaded anywhere. The POM names the developer by GitHub id only (no email).
22. **Multithreading, second pass (narrow phase).** Measured at 8 threads after decision 20, the narrow phase's
    sequential parts dominated the ragdolls (tree traversal 191 us, ordered apply 167 us, parallel tests 143 us per
    step), and on the mesh terrain a few mesh-vs-mesh pairs costing 0.5-1 ms each bounded the parallel tests (570 us
    of the 850 us step). Three changes, all keeping results bit identical (all demo scenes at 3, 8 and 32 threads, and
    `MultithreadingTest`):
    - Parallel overlap finding: `Tree.collectSelfOverlapJobs`/`collectOverlapJobs` walk the top of the same recursion
      as `getSelfOverlaps`/`getOverlaps`, in the same order, and emit an `OverlapJobs` entry wherever a node (or node
      pair) has at most a target number of leaves (active leaves / (threads x 8), at least 16); leaf-vs-subtree and
      leaf pairs become their own jobs. Workers run jobs into per worker buffers; concatenating them in job order is
      exactly the sequential order (`TreeTest` checks this pair for pair, with jobs run in reverse order). Below 256
      active leaves the traversal stays sequential.
    - In place updates: a pair already in the pair cache whose active constraint keeps its type (or that still has no
      constraint and gets none) is updated right on the worker (`NarrowPhase.tryUpdateInPlace`). That writes only the
      pair's own constraint data and cache entry, and nothing moves constraints or cache entries until the ordered
      apply, where a removal that moves the constraint carries the already updated data along. Only new constraints,
      removals, type changes and wakeups remain in the ordered apply (ragdolls: 167 -> 15 us). The contact
      description scratch is per worker (`ConstraintScratch`).
    - Shared child tests: `CompoundCollisions.test` is now `beginPair` (task order, child overlap queries, a
      reduction slot per child pair, per region A child data), `testChild` (one child pair, using the calling
      object's testers and scratch, so any worker can test any child of the pair) and `finishPair` (mesh reductions
      per region, then the nonconvex reduction; reductions only touch their own region, so running them after all
      child tests is identical). A worker whose pair has at least 16 child tests publishes it; it and idle workers
      claim children 4 at a time, and the owner waits for all of them before finishing (a helper's exception is
      rethrown by the owner). Overlap blocks shrank from 16 to 4 pairs for balance. Terrain tests 566 -> ~350 us.
    Not done, on purpose: broad phase refinement, the sleeper and tree builds (see decision 20; too small to matter).
23. **Mesh and tree serialization.** `Tree.serialize`/`getSerializedByteCount`/`deserialize` and the same on `Mesh`
    port bepu's `Serialize`/`GetSerializedByteCount`/`Tree(Span<byte>, BufferPool)`/`Mesh(Span<byte>, BufferPool)`
    in bepu's byte layout, so a mesh saved by either library loads in the other without rebuilding its tree. The
    layout: a mesh is its scale (3 floats), triangle count, unscaled triangles (a, b, c) and its tree; a tree is its
    leaf count, packed leaves, nodes (per child min, index, max, leaf count; 64 bytes) and metanodes (parent, index
    in parent, refine flag; 12 bytes), all little endian whatever the `ByteBuffer`'s order. Methods take a
    `ByteBuffer` (reading or writing at its position and advancing it, so a mesh can sit inside a larger file) or
    `byte[]`. Differences from bepu, all at its edges: bepu's loader assumes leaf count - 1 nodes, so it can't load
    the trees of empty or one triangle meshes it writes itself (it always writes the root); the port reads at least
    the root. Bepu's binned build doesn't write the leaves of a tree with two or fewer leaves (its two triangle mesh
    says both triangles are the root's first child); the port's build writes them and its loader rebuilds them from
    the root. The root's unused child slots, which bepu fills with stale pool memory, are written as zeros. Loaded
    data is checked for size and a tree leaf count matching the triangle count, not for consistency (as in bepu).

24. **Solver, third pass (closed form weld).** Profiled every scene per stage at 1 and 8 threads (scratch timestepper
    timing sleep, bounding boxes, broad phase update, overlaps + narrow phase, solve, integration): the solver
    dominates the big scenes (newts 19 of 20 ms, rope twist 12.8 of 13.1, chain fountain 6.3 of 7.4 at 8 threads);
    broad phase refinement and the sleeper stay under 0.4 ms everywhere, so they remain sequential. In the newts
    (~45k welds, ~32k volume constraints) the generic `JacobianRows` (dense J M^-1 J^T built from 3-vector rows and
    LDL^T factored on every solve) was most of the time, so `Weld` now uses bepu's WeldFunctions as written: the
    jmjtA/jmjtB/jmjtD blocks from skew(offset) and `Symmetric6x6Wide.LDLTSolve` unrolled into scalar locals, and
    bepu's direct ApplyImpulse. Newts solve 117 -> 47 ms on one thread, 19 -> 8.8 ms on eight; plump dancers 9.2 ->
    4.8 ms. The solver's axis-angle (`Weld`, `AngularServo`, `OneBodyAngularServo`) now uses
    `Quaternion.getAxisAngleFromQuaternionWide`, a port of QuaternionWide.GetAxisAngleFromQuaternion with bepu's
    approximate `MathHelper.acos` and (1, 0, 0) fallback axis, as bepu's solver does (no measurable speed change;
    JFR's `StrictMath.acos` samples were skew). Weld results change in the last bits (same math, bepu's operation
    order); all tests pass and results stay bit identical across 1, 3 and 8 threads (joints, newts, plump dancers).
    Flat body storage was then tried and rejected (see below). `Hinge` and `SwivelHinge` followed: bepu's
    HingeFunctions (5x5 inverse in blocks: A 3x3 ball socket, B 2x3 off diagonal, D 2x2 hinge, inverted through D^-1 and
    the Schur complement as in Symmetric5x5Wide.Invert, offsets and axes from Matrix3x3.createFromQuaternion as in
    bepu, B's warm start offset by quaternion as in bepu) and SwivelHingeFunctions (Symmetric4x4Wide.InvertWithoutOverlap)
    in scalars, and `JacobianRows` is gone. Against the old code on 200k random states (random poses, inertias incl.
    kinematic, velocities, impulses; warm start + 2 solves) the velocities and impulses differ by a median relative
    1e-6 (99.9th percentile 4e-4, worst 6e-3 in near singular cases): rounding only. Solve time on one thread: ragdolls
    3.05 -> 2.75 ms, ragdoll tube 6.6 -> 6.1, tanks 3.02 -> 2.84; at 8 threads within noise. Only the seven scenes with
    hinges or swivel hinges change (joints, ragdolls, continuous detection, substepping, ragdoll tube, tanks,
    character), still bit identical across 1 and 8 threads; their divergence is chaotic (ragdolls all asleep by frame
    1500 in both versions; in the new tank run a missed shell flies off the 768 unit terrain and falls forever, which
    bepu's tank demo allows too, since shells are only removed on impact). Rope
    twist (60 substeps, 28 small batches, 3 solver workers) looked barrier bound (~2700 stage barriers per step); decision
    25 shows it was really underparallelized.
    Flat body storage, tried and rejected: the solver kept a flat copy of the active bodies (one 16 float pose and
    velocity record and one 8 float world inertia record per body), filled per body right after its substep
    integration, with the five processor base loops (one, two and multi body, convex and nonconvex contacts) loading
    each constraint's bodies into scratch objects for the unchanged constraint functions and writing the velocities
    back; velocities went back to the objects before each later substep's integration and at the end of the solve.
    Results were bit identical to the object storage (all 32 scenes at 1 and 8 threads), but every solve got slower
    (one thread: newts 48 -> 55 ms, rope twist 24.6 -> 29.9, cloth 9.5 -> 13.6, ragdolls 3.0 -> 3.7; 8 threads
    similar). The copies cost ~10 ns per constraint call and the denser layout (2 cache lines per body instead of ~5
    behind dependent loads) saved about nothing, so body access was not the bottleneck after all: the JFR samples on
    the first pose and prestep reads are skew (decision 19), and the per body objects stay cache resident. A version
    without the copies (every constraint function rewritten to read raw arrays) could at most recover that near zero
    saving, so it isn't worth the rewrite or the public body API change.
25. **Solver, fourth pass (barriers and block sizes).** Rope twist (60 substeps, 28 batches of 2-261 contacts and
    distance constraints) spent ~5 ms of a 13 ms step per worker waiting at ~2700 barriers (~1.9 us each, far above a
    3 thread spin barrier's cost), so most of the wait was idle workers, not synchronization. Two changes:
    - Integration responsibilities as in bepu: `prepare` lists, per block, the constrained dynamic bodies whose first
      constraint (in batch order) it holds, and the warm start integrates them right before warm starting the block;
      sequential stages do the same per batch. Integration touches only the body and no earlier constraint references
      it, so results are bit identical, and the integration stage and its barrier per substep go away. Constrained
      kinematics can appear several times in one batch, so they keep a prepass (as in bepu), merged into the incremental
      contact update stage unless kinematic velocities are integrated (the incremental updates read only velocities);
      otherwise it is a stage of its own (covered by `MultithreadingTest`, which fails if that stage is skipped). This
      alone removed 60 of ~2750 barriers per step and no measurable time.
    - Block sizes per batch: about 4 blocks per thread, clamped to 8-32 constraints (was a fixed 32). Small batches
      now feed all workers (rope twist got 3 workers before, 8 now); large batches keep 32. Fewer barriers made it
      worse: running batches of up to 64/128/200 constraints sequentially cut barriers to 2192/1322/419 but raised the
      step to 13.3/16.9/22.5 ms. A fixed block of 8 helped rope twist as much but cost ragdoll tube and newts 15-30%.
    Step time at 8 threads (before -> after, two runs each): rope twist 12.7 -> 7.7 ms, chain fountain 6.9 -> 6.5,
    ragdolls 1.32 -> 1.07, tanks 2.07 -> 1.89, solver contact enumeration 0.44 -> 0.35; mesh terrain, ragdoll tube,
    newts and sweeps within run to run noise (+-5%). At 4 threads rope twist 12.5 -> 10.5. One thread is unchanged (the
    sequential solve doesn't use blocks). All 32 scenes hash identically to before at 1, 3 and 8 threads.
26. **Solver, fifth pass (dependency tracking tried; block affinity kept).** Per block dependency tracking replaced
    the barriers inside each substep: units (a block of a parallel batch, or a whole sequential stage), per unit the
    previous unit touching each dynamic body (same pass, or the body's last unit of the previous pass), completion
    published per unit as a pass number (release/acquire, one cache line per unit), barriers only at substep
    boundaries. It was bit identical (all scenes, 1/3/8 threads; a mutant ignoring same pass dependencies diverged in
    every tested scene) but not faster: with workers claiming (pass, unit) items in order, rope twist stayed at ~7.5 ms
    and newts/cloth/mesh terrain got 15-25% slower; with static unit ownership, rope twist got slower (8.3 vs 7.4 ms).
    Why: rope twist's passes are 28 batches deep, so its dependency path (~24 units of ~0.8 us plus ~0.2 us cross core
    handoffs per pass, ~2.9 ms per step) is close to its work per worker (~4.5 ms); the graph rebuild each step cost up
    to 1.2-1.6 ms (newts) on one thread; and the 6-20 dependency checks per unit are cross core reads. Not kept (patch
    not in the repo). What it did show: running the same blocks on the same worker every pass cut the work itself by
    20-30% (constraint data stays in that core's cache). That works with barriers too, as in bepu: worker w first
    claims the w-th slice of each batch (per block claim stamps, compare-and-set, no shared counter), then steals the
    remaining blocks in order from its slice's end. Bit identical (blocks of a batch share no dynamic body). Step time
    before -> after, two runs each: at 8 threads newts 10.9 -> 9.2 ms, ragdoll tube 3.1 -> 2.4, chain fountain 6.5 ->
    6.2, rope twist 8.0 -> 7.5; at 4 threads newts 17.5 -> 15.3, cloth 4.1 -> 3.7, ragdoll tube 3.9 -> 3.6, tanks
    2.45 -> 2.3. Small scenes within noise except solver contact enumeration (0.30 -> 0.37 ms at 8 threads).
27. **Memory (garbage per frame and high water buffers).** Demo memory grew over time; measured per scene (live heap
    after GC every 500 frames over 2000 frames, allocated bytes per frame) it was no leak: live memory flattens in
    every scene once buffers reach their working size. The growth was garbage (up to 7.9 MB per frame in plump dancers,
    1-3 MB in dancers, ray casting, chain fountain, ragdoll tube, cloth), which let the uncapped viewer JVMs grow their
    heaps, plus one heavy high water buffer. Fixes, all bit identical (32 scenes at 1, 3 and 8 threads):
    - `CollidableReference.of(packed)`, `BodyHandle.of`, `StaticHandle.of`: shared instances per value (static arrays
      by handle, filled on first use; records are immutable, so sharing across threads and simulations is safe and a
      racing miss only creates an equal duplicate). Used by the narrow phase (two references per pair per frame were
      45-90% of the garbage in contact heavy scenes), broad phase queries, ray casts and `CollidableReference.bodyHandle()`.
    - `PairCache` keeps each pair's `CollidablePair` record (created when the pair enters the cache), so callbacks get
      the same record every frame; only new pairs allocate one.
    - `IslandSleeper` reuses its traversal sets and lists and clears only the bits it set (it allocated two bitsets
      sized to the whole scene for every island it tried).
    - Ray casts: `Tree.rayCast` takes its stack from per thread stacks indexed by nesting depth (a mesh's tree is cast
      from inside the simulation tree's leaf test); `Simulation.rayCast` reuses one leaf tester/child handler (it was
      already not reentrant); `Mesh` overlap, sweep and ray queries use per thread scratch instead of vectors, a matrix
      and capturing lambdas per call.
    - Narrow phase pair results: one slot per overlap held two prebuilt manifolds (~700 bytes in ~30 objects); now a
      small header plus flat float/int arrays, expanded into one reused manifold by the ordered apply.
    Allocation per frame (8 threads): plump dancers 7.9 MB -> 0.18, dancers 2.8 MB -> 0.14, ray casting 1.9 MB -> 15 KB,
    chain fountain 1.06 MB -> 57 KB, ragdoll tube 1.05 MB -> 85 KB, cloth 0.93 MB -> 3 KB, newts 0.77 MB -> 15 KB,
    tanks 285 -> 42 KB. Live memory at frame 2000: newts 113 -> 69 MB, chain fountain 49 -> 26, ragdoll tube 41 -> 24,
    planet 41 -> 24, per body gravity 27 -> 16.5. Viewers: libGDX keeps its instances in a `LongMap` and jME in a
    `LongIntMap` with a parallel entry array (both boxed a `Long` per body per frame, jME also refilled a
    `HashSet<Long>` and made a `Quaternion` per body per frame); all three launchers run with `-Xmx512m
    -XX:G1PeriodicGCInterval=15000` (the largest scenes keep ~100 MB live). Allocated over 900 frames of the dancers
    scene: LWJGL 2089 -> 221 MB, libGDX 2917 -> 293 MB, jME 3910 -> 258 MB.
28. **Versioning and the JitPack release.** The library has its own semantic versions, independent of bepu's: 0.x may
    still change the Java API, 1.0.0 will mark it stable (README, "Versions"). 0.1.0 (tag `v0.1.0`, `c228f4d`) is the
    port as of decision 27, of bepuphysics2 `2.5.0-beta.33` (commit `29ed4668`, 2026-10-10, the revision the reference
    data comes from). It is tagged only: JitPack can't build it (no `jitpack.yml`, so Java 8). 0.1.1 (tag `v0.1.1`,
    `ca64071`) adds the JitPack setup and is the first published release: `jitpack.yml` builds only the library with
    `openjdk21` and `./gradlew :bepuphysics:publishToMavenLocal -PreleaseVersion=$VERSION -x test` (the tag, with its
    `v`, is the version), and `bepuphysics/build.gradle` skips signing when `JITPACK=true` (JitPack has no key and serves
    every build unsigned; Central releases still require a signature). JitPack built it with JDK 21.0.0 in ~15 s, found
    `com.codewalker:bepuphysics4j:v0.1.1` in the local repository and serves it as
    `com.github.codewalkerdan:BepuPhysics4J:v0.1.1` (jar, sources, javadoc, POM, Gradle module metadata) from
    `https://jitpack.io`. A throwaway Gradle project depending only on those coordinates resolved them and loaded the
    library's classes. Later releases only need a pushed tag; JitPack builds it on its first request
    (https://jitpack.io/#codewalkerdan/BepuPhysics4J shows builds and logs). 0.2.0 (tag `v0.2.0`) adds cross-platform
    determinism (decision 29); it is a minor version because custom type processors and testers must now implement
    `createWorkerCopy()`.
29. **Cross-platform determinism.** Java 17+ makes all float arithmetic strict IEEE 754 (no FMA contraction, no wider
    intermediates), `Math.sqrt/abs/min/max/floor/ceil/rint` are exact, the port is scalar (decision 1) and the step's
    trig goes through `MathHelper`'s polynomials, so steps should give the same bits on every CPU, OS and JVM. Only
    `java.lang.Math`'s transcendental functions may differ between platforms (1 ulp, intrinsics), so the library and
    the demo scenes use `StrictMath` (fdlibm, the same bits everywhere) for them: `BroadPhase.log2` (in the step: it
    sets the tree refinement counts through `rint`, so one ulp could change the tree and with it the pair and
    constraint order), the `Quaternion`/`Matrix3x3` axis angle, yaw pitch roll, slerp and angle helpers and the
    `SwingLimit` constructor (scene setup), and all 22 demo scene files. No result changed on this machine (all 32
    scene hashes identical before and after). Game code must follow the same rules: `StrictMath` for transcendental
    functions, seeded `java.util.Random` (its algorithm is specified), no wall clock time or iteration over identity
    hashed collections in anything that feeds the simulation, the same calls in the same order on every peer.
    `DeterminismCheck` (`./gradlew :demos:common:determinismCheck`) runs every demo scene for 300 steps at 1 and 4
    threads (`-PdeterminismThreads`) and compares hashes of all body poses and velocities every 30 steps with
    `demos/common/determinism-reference.txt`, reporting the first diverging step per scene (exit code 1);
    `-PdeterminismWrite` rewrites the reference. Here it matches with JDK 25 and JDK 21, C2 and C1 only, with
    `-XX:UseAVX=0 -XX:UseSSE=2`, and at 1/3/4/8 threads; a corrupted reference is caught at the right scene and step.
    The owner then ran it on other machines, all matching the reference (written on x86-64 with JDK 25): AMD and Intel
    x86-64 with JDK 27, and a Raspberry Pi 4 (ARM64) with JDK 21. GraalVM 21 (21.0.12) matches too, both as a JVM with
    the Graal JIT compiler (`UseJVMCICompiler`, 1 and 4 threads) and as a standalone native image (Substrate VM, run
    without a JDK, 1/4/8 threads, about as fast as the JVM). The native build needed one library change: the per worker
    copies of solver type processors, pair testers and sweep distance testers used to be made through the no-argument
    constructor by reflection (`TypeProcessor.createWorkerCopy`, `WorkerCopies`), which native-image can't follow
    without configuration (it fell back to an image that needs a JDK). `createWorkerCopy()` is now abstract in
    `TypeProcessor`, `ConvexPairTester` (no longer a functional interface) and `PairDistanceTester`, and every class
    constructs its copy explicitly (`WorkerCopies` is gone), so the library has no reflection and needs no
    native-image configuration; custom constraints and testers must implement it (the compiler says so). The demos
    jar lists its mesh resource in `META-INF/native-image/com.codewalker/bepuphysics4j-demos/resource-config.json`.
    A native build of the check: `native-image --no-fallback -cp <demos jar>:<library jar>
    com.codewalker.bepu.demos.DeterminismCheck`, then `determinism-check --check demos/common/determinism-reference.txt`.
    Not yet tested on Android (ART); Java to JavaScript/WebAssembly compilers are unverified too (they emulate `float`
    with `double`).
    Limits: there is no whole simulation snapshot (pair cache, warm start impulses, trees, sleeping sets, free lists),
    so deterministic lockstep works but rollback or a late join needs one built or a replay from the start; the port is
    not bit compatible with C# bepu in every case, so every peer must run this library.

## Status by area

Legend: [x] done, [~] partial, [ ] not started

### BepuUtilities
- [x] Vector2, Vector3, Quaternion (with QuaternionEx), Matrix3x3, Symmetric3x3, BoundingBox, MathHelper, ContainmentType
- [x] Collections: IntList, QuickList, IndexSet, IdPool, LongIntMap
- [x] ThreadDispatcher / IThreadDispatcher (decision 20)

### BepuPhysics
(This list is kept up to date as work lands; see the "Next steps" section below.)
- [x] RigidPose, BodyVelocity, BodyInertia, BodyActivity(Description), BodyDescription, StaticDescription, handles
- [x] Collidable, CollidableDescription, CollidableReference, CollidablePair, TypedIndex, ContinuousDetection
- [x] Shapes registry, Sphere, Capsule, Box (bounds, inertia, ray tests)
- [x] Tree: add (bottom-up rotations, bepu's current `Add`), addWithoutRefinement, removeAt, refit, self overlaps,
      intertree overlaps, volume query (bepu's traversal order), ray cast, validate
- [x] Tree: binned builder (`BinnedBuilder`, single threaded), `Refine2` (root refinement with budgeted stack or
      priority queue, subtree refinements), `Refit2WithCacheOptimization`. All match bepu node for node
      (`TreeReferenceTest`).
- [x] Shapes: Cylinder (bounds, inertia, ray test)
- [x] Shapes: ConvexHull + ConvexHullHelper (hull construction, center of mass, inertia via the closed mesh formula,
      bounds, ray test; decision 14). Not ported: `CreateTransformedCopy` (scaled/sheared hulls), hull data debug steps.
- [x] Shapes: Triangle (bounds, inertia, one sided ray test; decision 15)
- [x] Shapes: Compound, BigCompound, Mesh, CompoundBuilder, MeshInertiaHelper (bounds, inertia, overlap queries, ray
      tests with child indices; decision 16). Sweep overlap queries: decision 17. Mesh and tree serialization in
      bepu's byte layout: decision 23.
- [x] Bodies, BodySet, BodyReference, Statics (active and sleeping sets)
- [x] CollidableProperty (handle indexed per-body/per-static data, e.g. collision filters; stores references, so
      `set` replaces bepu's `Allocate` + `ref` assignment and unset slots read as null)
- [x] BroadPhase (active + static trees; `update` is bepu's single threaded `Update2`: `Refine2` of both trees with
      the default refinement schedulers, then `Refit2WithCacheOptimization` of the active tree; the schedulers are
      replaceable through `activeRefinementSchedule`/`staticRefinementSchedule`)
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
- [x] Constraints: nonconvex contacts (type ids 8-21, decision 16)
- [x] Pair testers: sphere-sphere, sphere-capsule, sphere-box, capsule-capsule, capsule-box, box-box
      (with ManifoldCandidateHelper reduction), sphere-cylinder, capsule-cylinder, box-cylinder, cylinder-cylinder,
      sphere-hull, capsule-hull, box-hull, cylinder-hull, hull-hull, sphere-triangle, capsule-triangle, box-triangle,
      triangle-triangle, triangle-cylinder, triangle-hull (all 21 convex pairs; checked against bepu, decision 15)
- [x] DepthRefiner (with witness) and SupportFinder for sphere, capsule, box, cylinder, convex hull, triangle and
      pretransformed triangle (decision 13)
- [x] NarrowPhase (convex pairs and compound/mesh pairs through `CompoundCollisions`), PairCache,
      CollidableOverlapFinder, CollisionTaskRegistry, PairMaterialProperties, INarrowPhaseCallbacks (incl. child callbacks)
- [x] NonconvexReduction, MeshReduction, NonconvexContactManifold, IContactManifold (decision 16)
- [x] Simulation, ITimestepper/DefaultTimestepper, ray casts (`Simulation.rayCast`, compounds and meshes report the
      child index)
- [x] Demo support hooks (bepu has them too): `DefaultTimestepper.beforeCollisionDetection` (runs after bounding box
      prediction, before collision detection), `Solver.getConstraintData` (a one-constraint copy for sleeping
      constraints), `NarrowPhase.tryExtractSolverContactData` with `SolverContactData` (decodes convex and nonconvex
      contact presteps and impulses). Custom constraint types register through `Solver.register(TypeProcessor)`
      (the character controller's motion constraints, type ids 50/51, live in demos:common).
- [x] Sleeping: IslandSleeper (incl. forced sleep), IslandAwakener (body/constraint/set/bounds), pair cache sleeping
      sets, deferred awakening from the narrow phase (see decision 11)
- [x] Continuous collision detection sweeps for every registered pair, incl. compounds and meshes (decision 17)
- [x] Sweep queries (`Simulation.sweep`, `BroadPhase.sweep`/`getOverlaps`) and standalone pair tests
      (`CollisionBatcher`, unbatched; decision 18)
- [x] Multithreading (IThreadDispatcher): bounding boxes, overlap finding, narrow phase tests (incl. shared child
      tests of expensive compound pairs and in place constraint updates), solver, integration; bit identical to single
      threaded (decisions 20, 22)

### Tests (library only, `./gradlew :bepuphysics:test`, 159 tests)
- `MathTest`, `LongIntMapTest`, `TreeTest` (brute force comparison of self/intertree/volume queries, add/remove/refit,
  overlap jobs reproduce the sequential self/intertree pairs in order for trees of 0 to 900 leaves),
  `TreeBuildRefineTest` (binned builds of 0 to 5000 leaves and degenerate inputs stay valid and query like brute force,
  beat sorted insertion; 200 frames of `refine2` keep leaf indices and get within 10% of a fresh build's cost, and a
  whole-tree root refinement equals it; moving leaves with refine + cache optimizing refit; depth first node order)
  and `TreeReferenceTest` (against bepu's `trees.txt.gz`: 11 binned builds incl. clustered, grid, identical and
  collinear leaves, and 4 multi-frame static/active broad phase refinement runs, compared node for node: topology,
  bounds bits, leaves, parents and the subtree refinement start index)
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
- `ConvexHullTest` (hull validity: every input point inside, outward unit normals, convex counterclockwise faces,
  vertices on their planes, and for well-conditioned inputs closed with unique directed edges and Euler V - E + F = 2;
  interior/coplanar/collinear points dropped; degenerate sets rejected; center and inertia vs `Box`; bounds and 500
  rays vs `Box`; a cube hull collides like the exact `Box` testers for every partner type (same minimum depth; under 2%
  of shallow cases land in a different local minimum of the depth refiner); resting manifolds; A/B flip consistency over
  3000 random pairs incl. a tetrahedron and an ellipsoid-like hull) and `ConvexHullSimulationTest` (cube hull rests
  flat, a tetrahedron settles on a face at the analytic height, an 8 cube-hull stack, 120 mixed bodies with rocks on
  a static rock in a walled arena).
- `BepuReferenceTest` (every convex pair kind against bepu's own output, and hull construction against bepu's builder;
  decision 15), `TriangleTest` (front normal/ray convention, rotated rays, bounds, exact thin plate inertia, one
  sidedness for every shape type in both argument orders under random rotation, degenerate triangles, a resting box's
  four face contacts with the face flag on contact 0 only, contact positions between the surfaces) and
  `TriangleSimulationTest` (five shape types resting on a two triangle floor incl. across the diagonal, bodies
  starting below the floor fall through, an 8 box stack, a dynamic triangle lands only on its solid side).
- `CompoundReferenceTest` (2700 compound/mesh pairs against bepu; decision 16), `CompoundMeshShapeTest` (compound
  inertia vs a single box, builder recentering, bounds under rotation, BigCompound queries and rays vs Compound brute
  force, closed mesh inertia/center vs a box, mesh scale in bounds/queries/rays, recursive removal) and
  `CompoundMeshSimulationTest` (compounds and BigCompounds rest level on the ground, five shape types rest on a scaled
  mesh floor incl. cell edges and corners, a box slides across a fine grid's internal edges without bumping or
  tipping (fails with `MeshReduction` disabled), a compound rests on a mesh, dynamic closed meshes rest on a box and
  on a mesh, a child filter lets one end of a dumbbell sink, ray casts report triangle and child indices).
- `CollisionFilterTest` (CollidableProperty keeps body and static handle spaces apart, grows past the initial handle
  capacity, keeps slots across handle reuse and compaction; a same-group filter skips an overlapping ball-socket pair
  so the joint holds still, while the unfiltered pair gets a contact and a body from another group still collides).
- `ConstraintTest` and `MoreConstraintsTest` (behavioral checks per joint type: pendulum/chain anchors hold, weld keeps
  relative pose and falls as one body, hinge removes off-axis rotation and conserves momentum about the axis, servos
  converge to targets and respect maximum speed, motors reach target velocities and respect maximum force, limits
  only act outside their range, swing/twist limits bound the angle, area/volume are restored, description round
  trips incl. 3-body constraints, a jointed island sleeps and wakes with its joint intact, joints + contacts stress).
  The 10 link chain test checks the lowest point and average height over 900 frames (the chain keeps swinging with
  little damping, so a single snapshot depends on chaotic phase).
- `SweepReferenceTest` (1600 sweeps against bepu; decision 17) and `ContinuousDetectionTest` (head-on sweeps of five
  convex pairs incl. GJK find the analytic time of impact, normal and location; flipped pairs report normals in the
  caller's order; misses and impacts after maximumT; a spinning bar hits a sphere the still bar misses; compound,
  BigCompound, compound pair and mesh sweeps take the earliest child; discrete spheres, boxes and a compound tunnel
  through a thin box wall and a one sided mesh wall while continuous ones stop).
- `SimulationSweepReferenceTest` (300 simulation sweeps against bepu; decision 18), `SimulationQueryTest` (closest
  hit, filtering, maximumT, t = 0 hits, broad phase box query) and `CollisionBatcherTest` (caller order normals, empty
  manifolds, child callbacks filter and observe child pairs, manifolds equal `CompoundCollisions` for every reference
  compound pair).
- `SerializationReferenceTest` (against bepu's `serialization.txt.gz`: 6 meshes, incl. scaled, closed, a triangle
  soup and 1 and 2 triangles, and 4 trees built by adding 0 to 200 leaves; built meshes and trees serialize to
  bepu's bytes, bepu's bytes load and serialize back unchanged with the same queries; round trip through a big
  endian buffer at an offset; short data is rejected; decision 23).
- `MultithreadingTest` (a mixed scene with a mesh, dynamic mesh crates, compounds, kinematic-anchored chains,
  sleeping and CCD bullets, large enough for job split overlap finding and shared child tests, stepped single and
  multithreaded in lockstep, bitwise equal every frame, incl. 3 substeps on 7 threads) and
  `ThreadDispatcherTest` (each worker runs exactly once per dispatch across varying worker counts; exceptions reach
  the caller).

### Demos
- `demos:common`: `DemoHarness` (fixed 60 Hz stepping, scene switching, shooting spheres, shape visitor), `FreeCamera`,
  `DemoCallbacks` (ports of DemoNarrowPhaseCallbacks / DemoPoseIntegratorCallbacks), scenes `PyramidScene`,
  `MixedPileScene` (spheres, capsules, boxes, cylinders and random convex hull rocks), `TowerScene`, `JointsScene` (rope bridge of ball sockets carrying crates, hinged motorized
  windmill with a welded cross blade, distance-limit chain with a weight, an elevator driven by LinearAxisServo +
  PointOnLineServo + AngularServo whose target changes every 8 s), `MeshTerrainScene` (a 48x48 cell heightfield mesh,
  4608 triangles, with convex shapes, compound dumbbells and jacks, BigCompound tables and dynamic closed mesh crates
  dropped onto it), `RagdollScene` (port of bepu's RagdollDemo on a 4x4x4 grid: 64 ragdolls of 16 bodies with ball
  socket/hinge/swivel hinge joints, swing/twist limits, twist servos and damping angular motors),
  `ContinuousDetectionScene` (port of bepu's ContinuousCollisionDetectionDemo: 3 x 100 boxes at 150 u/s with a small
  discrete margin, an unlimited margin and continuous sweeps, and two pairs of thin blades on hinges driven by angular
  motors, their bases moved back and forth by OneBodyLinearServos; the left pair is passive with a 0.2 margin, the
  right pair continuous. With bepu's motor settings (maximum force 10) the blades spin up at only ~4.8 rad/s^2, so they
  reach ~20 rad/s before the bases swing them into each other and they jam; bepu does exactly the same
  (`tools/bepu-reference spincheck` runs bepu's spinners and prints the blade spin, matching the port's to 0.1 rad/s
  until the first contact). Bepu's motor drives B to angular velocity A - target, so the blades spin negatively), `VehicleScene` (port of bepu's
  CarDemo: SimpleCar, SimpleCarController with Ackermann steering, RaceTrack, CarCallbacks with per body friction and
  a subgroup filter per car; the player drives one car while 96 AI cars race around a track of four touching loops
  sunk into a 129 x 129 vertex heightfield, 32768 triangles, with 48 static buildings; bepu uses a 257 vertex plane
  and 384 AI cars. A wheel is a cylinder body on a LinearAxisServo spring, a PointOnLineServo, a steered
  AngularHinge and an AngularAxisMotor. Additions: C switches to a free camera and hands the player's car to the AI,
  and a car left tipped over for 3 s is set back on its wheels. 485 bodies, 1552 constraints, 1.8 ms/step on one
  thread, 0.53 on eight, bit identical across thread counts), plus `HeadlessBenchmark` (runs all scenes without
  rendering).
- Further demo ports (scenes 8-31; `DemoHarness` lists them in order): colosseum, planet, per body gravity, compounds,
  rope stability, substepping, chain fountain, rope twist, friction, bounciness, block chains, ragdoll tube, cloth,
  newts, dancers and plump dancers (`DemoDancers`), ray casting, sweeps, collision queries, contact events
  (`ContactEvents`), collision tracking, solver contact enumeration, tanks (`TankScene`, 100 AI tanks on a 257x257
  terrain) and the character controller (`CharacterControllers`, `CharacterMotionConstraints`, `CharacterScene`; the
  contact analysis runs on one thread). Scaled down from bepu for interactive Java frame rates: planet, per body
  gravity, bounciness, ragdoll tube, cloth, dancers (8x8), ray casting (a quarter of the rays) and sweeps (20 steps).
  Not ported: CustomVoxelCollidableDemo (needs a custom shape type and collision tasks), SponsorDemo (branding/text
  rendering) and SimpleSelfContainedDemo (an API sample; the README covers it). `DemoScene` hooks: `update`,
  `drawLines`, `drawShapes` (cosmetic shapes keyed with simulation index 0xFFF), `keyPressed`, `shoot`,
  `extraSimulations`, `usesDrivingKeys`, `toggleControl`, `cameraFollowTarget` and `threadDispatcher`.
- Scene input: viewers copy held keys (W/S/A/D, left Shift, B) into `DemoHarness.input` (`DemoInput`) every frame and
  forward C to `toggleControl`. While `DemoScene.usesDrivingKeys()` is true WASD stop moving the free camera, and
  `DemoHarness.followCamera` keeps the camera 8 units behind the scene's `cameraFollowTarget` (bepu's car demo
  camera), easing its yaw toward the vehicle's heading; mouse look still works. jME keeps its fly camera and has the
  chase camera override its position. HUDs and titles show `sceneTitle()`, which adds the scene's `controlsText()`.
- Collision filtering: `SubgroupCollisionFilter` (16 bit membership/collidable subgroup masks plus a group id) and
  `SubgroupFilteredCallbacks` (ports of the RagdollDemo helpers) keep connected ragdoll pieces from colliding through
  a `CollidableProperty`. Differences from bepu: a body without a filter collides with everything, and pairs without
  a dynamic body are skipped like `DemoCallbacks`. With four standing ragdolls the filter drops the contact pairs
  from 87 to 31 (the 56 joint-overlapping pairs). Other scenes still keep gaps between linked bodies instead.
- `demos:lwjgl`, `demos:jme`, `demos:libgdx`: viewers for the shared scenes. Run with `./gradlew :demos:lwjgl:run`
  (or `:demos:jme:run`, `:demos:libgdx:run`). Each supports `-Dbepu.screenshot=<file> -Dbepu.scene=<n>
  -Dbepu.screenshotFrames=<frames>` (via `JAVA_OPTS` on the installDist scripts) to render a fixed number of
  deterministic steps, save a PNG and exit; that is how the viewers were checked.
- Hulls, meshes and triangles are drawn flat shaded from `FlatMesh` (demos:common; hull faces fan triangulated, mesh
  scale applied, lone triangles drawn from both sides): LWJGL caches a display list per `FlatMesh.cacheKey` (freed on
  scene change/restart), jME draws every collidable as one `Geometry` under an `InstancedNode` (hardware instancing:
  unit box, sphere and cylinder meshes scaled per instance, capsule meshes shared per quantized size, hull and mesh
  meshes per `FlatMesh.cacheKey`, one `UseInstancing` material per color; 600 colosseum frames took 7.2 s instead of
  10.5 s wall time), libGDX a `ModelBuilder` model (split into parts of 10000 triangles for
  short indices). `DemoHarness.forEachShape` expands compounds into their children with world poses; the visitor key
  is a `long` (packed collidable reference << 32 | child index + 1).
- Sleeping bodies are drawn dimmed; HUDs show total bodies, sleeping bodies and active constraints.
- Headless timings on the dev machine (600 frames, averaged incl. settling): pyramids 420 boxes ~0.34 ms/step (all
  asleep after settling; ~2.3 ms while awake), mixed pile 600 bodies ~1.3 ms with a fifth of them hulls (kept awake by the kinematic paddle),
  plank tower 288 bodies ~0.42 ms (asleep after settling; ~1.5 ms while awake), joints 48 bodies / 72 constraints
  ~0.2 ms (kept awake by the windmill motor), mesh terrain 400 bodies ~3.5 ms while they are still falling and
  settling (nearly all asleep after ~1500 frames), ragdolls 1024 bodies / ~5000 constraints ~4 ms (the collapsed
  pile is one island and sleeps after ~1100 frames), continuous detection 300 boxes + 4 spinners ~0.26 ms (boxes asleep after landing, spinners kept awake by their servos).
- Known demo quirk: the mixed pile's kinematic paddle sits on the ground (y 0..1), so it crushes bodies caught under
  it into the floor (the benchmark's min y can be ~0).
- Known demo quirk: in the mixed pile, bodies pushed over the walls eventually roll off the 40x40 ground and fall
  forever (happens with sleeping disabled too). Consider removing bodies below some height.

## Next steps
Updated at the end of every session. Pick up from the top.

1. **Hull builder robustness (optional, deviates from bepu).** Overlapping nearly coplanar faces (decision 14) could be
   fixed by updating a face's normal after a merge, or merging when a new face's vertices are a subset of an existing
   face's. Only worth it if it shows up in practice; bepu has the same behavior. Skipped so far for that reason.
2. **Performance (optional further work).** Allocation pass (decision 19), multithreading (decisions 20, 22) and
   the closed form weld (decision 24) and the solver scheduling passes (decisions 25, 26) are done. Remaining options,
   none urgent (flat body storage and per block dependency tracking were measured and rejected, decisions 24 and 26):
   the Java Vector API once it leaves incubation. Rope twist is now bound by its dependency depth (28 batches per pass,
   120 passes per step), not by the scheduler.
3. **Publishing.** Released on JitPack as `com.github.codewalkerdan:BepuPhysics4J:v0.2.0` (decision 28). Maven Central
   is set up but not used yet (decision 21): signed staging, `centralBundle` (checked against Central's requirements),
   `publishToCentralPortal` upload, GitHub Packages target. Left for the owner, for Central: pick
   a verifiable group id (`com.codewalker` needs the domain; `io.github.codewalkerdan` works through GitHub), create
   a Portal account and user token, generate and publish a signing key, then release (README, "Releasing"). A CI
   workflow (build + test on push) would be a natural addition.

Git: on `master`: `5db69e8` (module setup, math, shapes, tree), `9f74519` (stage 1: bodies, solver, narrow phase,
simulation, tests, demos), `ee91a99` (stage 2: sleeping islands, LICENSE/NOTICE), `035743f` (stage 3: joint
constraints, joints demo), `1b300dc` (stage 4: cylinders, DepthRefiner, SupportFinder), `21e53f2` (stage 5: convex
hulls, triangles, tools/bepu-reference), `cf466e6` (stage 6: compounds and meshes, decision 16), `cde75ec` (stage 7:
collision filtering, RagdollScene), `0709c5d` (stage 8: tree quality: BinnedBuilder, Refine2, cache optimizing refit,
bepu's current Add, BroadPhase.Update2 scheduling, TreeReferenceTest), `e2b161e` (stage 9: CCD, decision 17: sweep
tasks, narrow phase integration, trig/integration fidelity, SweepReferenceTest, ContinuousDetectionTest,
ContinuousDetectionScene), `44c2df5` (stage 10: queries, decision 18: Simulation.sweep, BroadPhase.sweep/getOverlaps,
CollisionBatcher, SimulationSweepReferenceTest, SimulationQueryTest, CollisionBatcherTest), `06b81f5` (stage 11: CCD
spinners, `tools/bepu-reference spincheck`), `52b3e5a` (stage 12: allocation pass, decision 19); multithreading (decision 20: IThreadDispatcher/ThreadDispatcher, parallel bounding boxes, narrow phase, solver and
integration, MultithreadingTest, demo thread count) is in `3d299c7` (stage 13), publishing (decision 21) in `13460b1`
(stage 14), the checklist cleanup in `93ebc15`, the multithreading second pass (decision 22: parallel overlap finding
with `OverlapJobs`, in place constraint updates, shared child tests) in `4ebd7fc` (stage 15). Mesh and tree serialization
(decision 23, `SerializationReferenceTest`, `tools/bepu-reference serialize`) is in `f9e2815` (stage 16). The vehicle demo is in
`8033af0`, the remaining demo ports (scenes 8-31) and their library hooks in `98d17d5`, jME instancing in `a63f3ad`.
The closed form weld is in `ac688df`, the closed form Hinge and SwivelHinge and the flat body storage write-up in
`809d40c`, the solver scheduling pass (decision 25) in `2be201b`. Block affinity (decision 26) is in `744942e`, the
memory pass (decision 27) in `989a784`, the README version note in `c228f4d` (tag `v0.1.0`) and the JitPack setup in
`ca64071` (tag `v0.1.1`, released on JitPack, decision 28). Cross-platform determinism (decision 29: StrictMath and `DeterminismCheck` in `c2eea76`, the
results in `b23845a`, explicit worker copies and the GraalVM results in `3239e6f`) was merged through pull request #1
(`e842bbd`) and released as 0.2.0 (tag `v0.2.0`).
