package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.IBoundsQueryableCompound;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.RayHit;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.BroadPhase;
import com.codewalker.bepu.physics.collisiondetection.CollidableOverlapFinder;
import com.codewalker.bepu.physics.collisiondetection.CollisionTaskRegistry;
import com.codewalker.bepu.physics.collisiondetection.INarrowPhaseCallbacks;
import com.codewalker.bepu.physics.collisiondetection.NarrowPhase;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepResult;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepTask;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepTaskRegistry;
import com.codewalker.bepu.physics.trees.Tree;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.threading.IThreadDispatcher;

/** Orchestrates the bookkeeping and execution of a full dynamic simulation. Port of BepuPhysics.Simulation (single threaded). */
public final class Simulation {
    public final Shapes shapes;
    public final BroadPhase broadPhase;
    public final Bodies bodies;
    public final Statics statics;
    public final Solver solver;
    public final PoseIntegrator poseIntegrator;
    public final NarrowPhase narrowPhase;
    public final CollidableOverlapFinder overlapFinder;
    public final IslandSleeper sleeper;
    public final IslandAwakener awakener;
    public ITimestepper timestepper;

    /** Initial capacities. Port of BepuPhysics.SimulationAllocationSizes (only the fields that matter without pools). */
    public record AllocationSizes(int bodies, int statics, int constraints) {
        public static final AllocationSizes DEFAULT = new AllocationSizes(4096, 4096, 16384);
    }

    private Simulation(INarrowPhaseCallbacks narrowPhaseCallbacks, IPoseIntegratorCallbacks poseIntegratorCallbacks,
                       SolveDescription solveDescription, ITimestepper timestepper, AllocationSizes sizes) {
        shapes = new Shapes();
        broadPhase = new BroadPhase(sizes.bodies(), sizes.statics());
        bodies = new Bodies(shapes, broadPhase, sizes.bodies());
        statics = new Statics(shapes, broadPhase, sizes.statics());
        solver = new Solver(bodies, solveDescription, sizes.constraints());
        bodies.initialize(solver);
        poseIntegrator = new PoseIntegrator(bodies, shapes, broadPhase, poseIntegratorCallbacks);
        solver.setPoseIntegrator(poseIntegrator);
        narrowPhase = new NarrowPhase(bodies, statics, shapes, solver, narrowPhaseCallbacks, CollisionTaskRegistry.createDefault());
        narrowPhase.setBroadPhase(broadPhase);
        overlapFinder = new CollidableOverlapFinder(narrowPhase, broadPhase);
        sleeper = new IslandSleeper(bodies, solver, broadPhase);
        awakener = new IslandAwakener(bodies, solver, broadPhase);
        sleeper.initialize(narrowPhase);
        awakener.initialize(narrowPhase, sleeper);
        bodies.awakener = awakener;
        bodies.sleeper = sleeper;
        solver.awakener = awakener;
        statics.awakener = awakener;
        narrowPhase.setSetAwakener(awakener::awakenSets);
        // Every leaf in either tree belongs to a body (in any set) or a static; route index fixes to the owner.
        broadPhase.setLeafMoveListener((collidable, newIndex, activeTree) -> {
            int handle = CollidableReference.rawHandleOf(collidable);
            if (CollidableReference.mobilityOf(collidable) == CollidableMobility.STATIC)
                statics.onLeafMoved(handle, newIndex);
            else
                bodies.onLeafMoved(handle, newIndex);
        });
        this.timestepper = timestepper;
    }

    /** Constructs a simulation. Port of Simulation.Create. */
    public static Simulation create(INarrowPhaseCallbacks narrowPhaseCallbacks, IPoseIntegratorCallbacks poseIntegratorCallbacks,
                                    SolveDescription solveDescription, ITimestepper timestepper, AllocationSizes initialAllocationSizes) {
        Simulation simulation = new Simulation(narrowPhaseCallbacks, poseIntegratorCallbacks, solveDescription,
                timestepper == null ? new DefaultTimestepper() : timestepper,
                initialAllocationSizes == null ? AllocationSizes.DEFAULT : initialAllocationSizes);
        // Callbacks are initialized after the simulation is fully constructed, as in bepu.
        poseIntegratorCallbacks.initialize(simulation);
        narrowPhaseCallbacks.initialize(simulation);
        return simulation;
    }

    public static Simulation create(INarrowPhaseCallbacks narrowPhaseCallbacks, IPoseIntegratorCallbacks poseIntegratorCallbacks, SolveDescription solveDescription) {
        return create(narrowPhaseCallbacks, poseIntegratorCallbacks, solveDescription, null, null);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Stages
    // ---------------------------------------------------------------------------------------------------------------

    /** Puts islands of resting bodies to sleep. Port of Simulation.Sleep. */
    public void sleep(float dt) {
        sleeper.update();
    }

    public void predictBoundingBoxes(float dt) {
        predictBoundingBoxes(dt, null);
    }

    public void predictBoundingBoxes(float dt, IThreadDispatcher dispatcher) {
        poseIntegrator.predictBoundingBoxes(dt, dispatcher);
    }

    public void collisionDetection(float dt) {
        collisionDetection(dt, null);
    }

    public void collisionDetection(float dt, IThreadDispatcher dispatcher) {
        broadPhase.update();
        overlapFinder.dispatchOverlaps(dt, dispatcher);
    }

    public void solve(float dt) {
        solve(dt, null);
    }

    public void solve(float dt, IThreadDispatcher dispatcher) {
        solver.solve(dt, dispatcher);
        poseIntegrator.integrateAfterSubstepping(dt, solver.getSubstepCount(), dispatcher);
    }

    /** Incremental cache optimization is unnecessary without the C# memory layout; kept for stage parity. */
    public void incrementallyOptimizeDataStructures() {
    }

    /** Performs one single threaded timestep of the given length (must be positive). */
    public void timestep(float dt) {
        timestep(dt, null);
    }

    /**
     * Performs one timestep of the given length (must be positive), spreading the work over the dispatcher's workers if
     * it isn't null. Multithreaded steps give the same results as single threaded ones. The callbacks must be thread
     * safe: the narrow phase and pose integrator callbacks are called from several workers at once (with their worker
     * index), as in bepu.
     */
    public void timestep(float dt, IThreadDispatcher dispatcher) {
        if (!(dt > 0))
            throw new IllegalArgumentException("Timestep duration must be positive.");
        timestepper.timestep(this, dt, dispatcher);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Queries
    // ---------------------------------------------------------------------------------------------------------------

    private final RayHit rayHit = new RayHit();
    private final float[] treeMaximumT = new float[1];
    private final FloatRef handlerMaximumT = new FloatRef();

    /**
     * Intersects a ray against all bodies and statics. Port of Simulation.RayCast for convex shapes.
     * {@code t} values are in units of the direction's length.
     */
    public void rayCast(Vector3 origin, Vector3 direction, float maximumT, IRayHitHandler handler) {
        handlerMaximumT.value = maximumT;
        treeMaximumT[0] = maximumT;
        rayCastTree(broadPhase.activeTree, broadPhase.activeLeaves, origin, direction, handler);
        treeMaximumT[0] = handlerMaximumT.value;
        rayCastTree(broadPhase.staticTree, broadPhase.staticLeaves, origin, direction, handler);
    }

    private void rayCastTree(Tree tree, int[] leaves, Vector3 origin, Vector3 direction, IRayHitHandler handler) {
        RayTreeTester tester = rayTreeTester;
        tester.leaves = leaves;
        tester.origin = origin;
        tester.direction = direction;
        tester.handler = handler;
        try {
            tree.rayCast(origin, direction, treeMaximumT, tester);
        } finally {
            tester.leaves = null;
            tester.origin = tester.direction = null;
            tester.handler = null;
        }
    }

    /**
     * The leaf tester and compound child handler of {@link #rayCast}, reused across rays instead of a capturing lambda
     * and an anonymous handler per ray and hit ({@code rayCast} already keeps per call state in fields, so it isn't
     * reentrant or thread safe either way).
     */
    private final RayTreeTester rayTreeTester = new RayTreeTester();

    private final class RayTreeTester implements Tree.RayLeafTester, IBoundsQueryableCompound.ChildRayHitHandler {
        int[] leaves;
        Vector3 origin, direction;
        IRayHitHandler handler;
        CollidableReference reference;

        @Override
        public void testLeaf(int leafIndex, float[] maxT) {
            int packed = leaves[leafIndex];
            CollidableReference reference = CollidableReference.of(packed);
            if (!handler.allowTest(reference))
                return;
            RigidPose pose;
            TypedIndex shapeIndex;
            int handle = CollidableReference.rawHandleOf(packed);
            if (CollidableReference.mobilityOf(packed) == CollidableMobility.STATIC) {
                int index = statics.handleToIndex[handle];
                pose = statics.poses[index];
                shapeIndex = statics.shapes[index];
            } else {
                BodySet set = bodies.sets[bodies.handleToSetIndex[handle]];
                int index = bodies.handleToIndex[handle];
                pose = set.poses[index];
                shapeIndex = set.collidables[index].shape;
            }
            IShape shape = shapes.getShape(shapeIndex.type(), shapeIndex.index());
            if (shape instanceof IConvexShape convex) {
                if (convex.rayTest(pose, origin, direction, rayHit) && rayHit.t <= maxT[0]) {
                    handlerMaximumT.value = maxT[0];
                    handler.onRayHit(origin, direction, handlerMaximumT, rayHit.t, rayHit.normal, reference, 0);
                    maxT[0] = Math.min(maxT[0], handlerMaximumT.value);
                }
            } else if (shape instanceof IBoundsQueryableCompound compound) {
                handlerMaximumT.value = maxT[0];
                this.reference = reference;
                compound.rayTest(pose, origin, direction, handlerMaximumT, shapes, this);
                maxT[0] = Math.min(maxT[0], handlerMaximumT.value);
            }
        }

        @Override
        public boolean allowTest(int childIndex) {
            return handler.allowTest(reference, childIndex);
        }

        @Override
        public void onRayHit(int childIndex, float t, Vector3 normal, FloatRef maximumT) {
            handler.onRayHit(origin, direction, maximumT, t, normal, reference, childIndex);
        }
    }

    private final SweepResult sweepResult = new SweepResult();
    private final Vector3 sweepMin = new Vector3(), sweepMax = new Vector3(), sweepTargetOffset = new Vector3(), sweepHitLocation = new Vector3();
    private final FloatRef sweepMaximumT = new FloatRef();
    private final BodyVelocity zeroTargetVelocity = new BodyVelocity();
    private final RigidPose[] lookupPose = new RigidPose[1];

    /** Port of Simulation.GetPoseAndShape: writes the collidable's pose to {@code pose[0]} and returns its shape index. */
    private TypedIndex getPoseAndShape(int packed, RigidPose[] pose) {
        int handle = CollidableReference.rawHandleOf(packed);
        if (CollidableReference.mobilityOf(packed) == CollidableMobility.STATIC) {
            int index = statics.handleToIndex[handle];
            pose[0] = statics.poses[index];
            return statics.shapes[index];
        }
        BodySet set = bodies.sets[bodies.handleToSetIndex[handle]];
        int index = bodies.handleToIndex[handle];
        pose[0] = set.poses[index];
        return set.collidables[index].shape;
    }

    /**
     * Sweeps a convex shape against all bodies and statics, which are treated as stationary. Port of Simulation.Sweep
     * with default termination conditions estimated from the shape's size (leaning towards precision, as in bepu).
     *
     * @param pose     starting pose of the swept shape (it need not be in the simulation or in {@link #shapes})
     * @param velocity velocity of the swept shape; the shape moves along {@code velocity * t}
     * @param maximumT maximum length of the sweep in units of time used to integrate the velocity
     */
    public void sweep(IConvexShape shape, RigidPose pose, BodyVelocity velocity, float maximumT, ISweepHitHandler handler) {
        float maximumRadius = shape.maximumRadius(), maximumAngularExpansion = shape.computeAngularExpansion();
        float minimumRadius = maximumRadius - maximumAngularExpansion;
        float sizeEstimate = Math.max(minimumRadius, maximumRadius * 0.25f);
        float minimumProgressionDistance = .1f * sizeEstimate;
        float convergenceThresholdDistance = 1e-5f * sizeEstimate;
        float tangentVelocity = Math.min(velocity.angular.length() * maximumRadius, maximumAngularExpansion / maximumT);
        float inverseVelocity = 1f / (velocity.linear.length() + tangentVelocity);
        sweep(shape, pose, velocity, maximumT, handler, minimumProgressionDistance * inverseVelocity, convergenceThresholdDistance * inverseVelocity, 25);
    }

    /**
     * Sweeps a convex shape against all bodies and statics, which are treated as stationary. Port of Simulation.Sweep.
     * Hits are reported in traversal order, not sorted by t; lower the handler's maximumT to prune farther candidates.
     * Not reentrant.
     *
     * @param minimumProgression    minimum progress in t of each iterative sweep step
     * @param convergenceThreshold  impact interval width in t at which iterative sweeps may stop
     * @param maximumIterationCount maximum number of iterations of iterative sweeps
     */
    public void sweep(IConvexShape shape, RigidPose pose, BodyVelocity velocity, float maximumT, ISweepHitHandler handler,
                      float minimumProgression, float convergenceThreshold, int maximumIterationCount) {
        float maximumRadius = shape.maximumRadius(), maximumAngularExpansion = shape.computeAngularExpansion();
        shape.computeBounds(pose.orientation, sweepMin, sweepMax);
        float angularExpansion = PoseIntegration.getAngularBoundsExpansion(velocity.angular.length(), maximumT, maximumRadius, maximumAngularExpansion);
        sweepMin.set(sweepMin.x - angularExpansion + pose.position.x, sweepMin.y - angularExpansion + pose.position.y, sweepMin.z - angularExpansion + pose.position.z);
        sweepMax.set(sweepMax.x + angularExpansion + pose.position.x, sweepMax.y + angularExpansion + pose.position.y, sweepMax.z + angularExpansion + pose.position.z);
        SweepTaskRegistry registry = narrowPhase.sweepTaskRegistry;
        broadPhase.sweep(sweepMin, sweepMax, velocity.linear, maximumT, (reference, maxT) -> {
            if (!handler.allowTest(reference))
                return;
            TypedIndex targetShapeIndex = getPoseAndShape(reference.packed(), lookupPose);
            RigidPose targetPose = lookupPose[0];
            SweepTask task = registry.getTask(shape.typeId(), targetShapeIndex.type());
            if (task == null)
                return;
            IShape target = shapes.getShape(targetShapeIndex.type(), targetShapeIndex.index());
            sweepTargetOffset.sub(targetPose.position, pose.position);
            // The target's velocity is treated as zero, as in bepu.
            if (task.sweep(shape, pose.orientation, velocity, target, sweepTargetOffset, targetPose.orientation, zeroTargetVelocity,
                    maxT[0], minimumProgression, convergenceThreshold, maximumIterationCount,
                    (childA, childB) -> handler.allowTest(reference, childB), shapes, registry, sweepResult)) {
                sweepMaximumT.value = maxT[0];
                if (sweepResult.t1 > 0) {
                    sweepHitLocation.add(sweepResult.hitLocation, pose.position);
                    handler.onHit(sweepMaximumT, sweepResult.t1, sweepHitLocation, sweepResult.hitNormal, reference);
                } else {
                    // At t1 == 0 the location and normal are not valid.
                    handler.onHitAtZeroT(sweepMaximumT, reference);
                }
                maxT[0] = sweepMaximumT.value;
            }
        });
    }

    /** Clears all bodies, statics, constraints and pairs (shapes are kept). */
    public void clear() {
        sleeper.clear();
        solver.clear();
        narrowPhase.clear();
        bodies.clear();
        statics.clear();
        broadPhase.clear();
    }
}
