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
import com.codewalker.bepu.physics.trees.Tree;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Vector3;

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
        poseIntegrator.predictBoundingBoxes(dt);
    }

    public void collisionDetection(float dt) {
        broadPhase.update();
        overlapFinder.dispatchOverlaps(dt);
    }

    public void solve(float dt) {
        solver.solve(dt);
        poseIntegrator.integrateAfterSubstepping(dt, solver.getSubstepCount());
    }

    /** Incremental cache optimization is unnecessary without the C# memory layout; kept for stage parity. */
    public void incrementallyOptimizeDataStructures() {
    }

    /** Performs one timestep of the given length (must be positive). */
    public void timestep(float dt) {
        if (!(dt > 0))
            throw new IllegalArgumentException("Timestep duration must be positive.");
        timestepper.timestep(this, dt);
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
        tree.rayCast(origin, direction, treeMaximumT, (leafIndex, maxT) -> {
            int packed = leaves[leafIndex];
            CollidableReference reference = new CollidableReference(packed);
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
                compound.rayTest(pose, origin, direction, handlerMaximumT, shapes, new IBoundsQueryableCompound.ChildRayHitHandler() {
                    @Override
                    public boolean allowTest(int childIndex) {
                        return handler.allowTest(reference, childIndex);
                    }

                    @Override
                    public void onRayHit(int childIndex, float t, Vector3 normal, FloatRef maximumT) {
                        handler.onRayHit(origin, direction, maximumT, t, normal, reference, childIndex);
                    }
                });
                maxT[0] = Math.min(maxT[0], handlerMaximumT.value);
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
