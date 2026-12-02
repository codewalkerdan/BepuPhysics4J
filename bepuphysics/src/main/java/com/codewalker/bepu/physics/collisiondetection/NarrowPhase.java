package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.Bodies;
import com.codewalker.bepu.physics.BodySet;
import com.codewalker.bepu.physics.ConstraintHandle;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Solver;
import com.codewalker.bepu.physics.Statics;
import com.codewalker.bepu.physics.collidables.Collidable;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.TypeBatch;
import com.codewalker.bepu.physics.constraints.contact.ContactConvexDescription;
import com.codewalker.bepu.physics.constraints.contact.ContactConvexTypeProcessor;
import com.codewalker.bepu.physics.constraints.contact.ContactNonconvexDescription;
import com.codewalker.bepu.physics.constraints.contact.ContactNonconvexTypeProcessor;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.collidables.ContinuousDetection;
import com.codewalker.bepu.physics.PoseIntegration;
import com.codewalker.bepu.physics.collidables.ContinuousDetectionMode;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepResult;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepTask;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepTaskRegistry;
import com.codewalker.bepu.physics.trees.Tree;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import com.codewalker.bepu.utilities.collections.IntList;

import java.util.ArrayList;
import java.util.Arrays;

/**
 * Turns broad phase overlaps into contact manifolds and contact constraints. Port of
 * BepuPhysics.CollisionDetection.NarrowPhase&lt;TCallbacks&gt;. Overlaps are handled immediately one by one, or (with
 * {@link #handleOverlaps}) tested in parallel and applied in order.
 * Convex pairs go straight to the {@link CollisionTaskRegistry}; pairs with compounds or meshes go through
 * {@link CompoundCollisions}.
 */
public final class NarrowPhase {
    final Bodies bodies;
    final Statics statics;
    final Shapes shapes;
    final Solver solver;
    public final INarrowPhaseCallbacks callbacks;
    public final CollisionTaskRegistry collisionTaskRegistry;
    /** Sweep tasks used by continuous collision detection ({@link ContinuousDetectionMode#CONTINUOUS}). */
    public final SweepTaskRegistry sweepTaskRegistry;
    private BroadPhase broadPhase;
    public final PairCache pairCache = new PairCache();

    private int frameIndex;
    private long[] constraintToPairKey = new long[256];
    private boolean[] constraintHasPair = new boolean[256];

    private final ContactConvexDescription[] oneBodyDescriptions = new ContactConvexDescription[4];
    private final ContactConvexDescription[] twoBodyDescriptions = new ContactConvexDescription[4];
    private final ContactNonconvexDescription[] oneBodyNonconvexDescriptions = new ContactNonconvexDescription[3];
    private final ContactNonconvexDescription[] twoBodyNonconvexDescriptions = new ContactNonconvexDescription[3];
    private float dt;
    private final BodyVelocity zeroVelocity = new BodyVelocity();
    private final int[] newFeatureIds = new int[4];
    private final float[] oldImpulses = new float[4];
    private final float[] newImpulses = new float[4];
    private final int[] bodyHandles = new int[2];

    /** Pair cache entries whose constraints belong to a sleeping island, by set index. Port of PairCache.SleepingSets. */
    private ArrayList<SleepingPair>[] sleepingPairs = newSleepingArray(4);
    /** Sets that must be woken at the end of overlap dispatch because a new constraint touches them. */
    private final IntList pendingSetAwakenings = new IntList(8);
    /** Pairs (packed A, packed B) deferred until their sleeping sets are woken. */
    private final ArrayList<Long> deferredPairs = new ArrayList<>();
    private boolean dispatching;
    /** Wakes sleeping sets; installed by the Simulation. */
    private java.util.function.Consumer<IntList> setAwakener;

    private record SleepingPair(long pairKey, int constraintHandle, int[] featureIds, int featureCount) {
    }

    @SuppressWarnings("unchecked")
    private static ArrayList<SleepingPair>[] newSleepingArray(int n) {
        return new ArrayList[n];
    }

    public void setSetAwakener(java.util.function.Consumer<IntList> awakener) {
        this.setAwakener = awakener;
    }

    /** Outcomes of {@link PairWorker#test}. */
    private static final int SKIP = 0, UPDATE = 1, WAKE_THEN_UPDATE = 2;

    /**
     * The per worker half of overlap handling: computes a pair's manifold and decides what to do with it, without
     * modifying the pair cache or the solver. Holds the worker's scratch, testers and compound collision state.
     */
    private final class PairWorker {
        final int workerIndex;
        CollisionTaskRegistry collisionTasks;
        SweepTaskRegistry sweepTasks;
        CompoundCollisions compoundCollisions;
        int collisionTasksVersion = -1, sweepTasksVersion = -1;

        private final FloatRef speculativeMargin = new FloatRef();
        private final ConvexContactManifold convexManifold = new ConvexContactManifold();
        private final Vector3 offsetB = new Vector3();
        private final Vector3 relativeLinearVelocityA = new Vector3();
        // Continuous collision detection scratch.
        private final SweepResult sweepResult = new SweepResult();
        private final Quaternion sweptOrientationA = new Quaternion(), sweptOrientationB = new Quaternion();
        private final Vector3 leafMin = new Vector3(), leafMax = new Vector3(), relativeLinearVelocityB = new Vector3();
        private final Vector3 ccdAngularA = new Vector3(), ccdAngularB = new Vector3(), ccdScratchA = new Vector3(), ccdScratchB = new Vector3();
        private final PairChildCallbacks pairChildCallbacks = new PairChildCallbacks();

        // Results of the last test.
        long pairKey;
        boolean twoBodies, allowConstraint;
        int handleA, handleB, sleepingSet;
        IContactManifold manifold;
        final PairMaterialProperties material = new PairMaterialProperties();

        PairWorker(int workerIndex) {
            this.workerIndex = workerIndex;
            pairChildCallbacks.workerIndex = workerIndex;
        }

        /** Makes sure the worker's testers match the narrow phase's registries (copies for workers other than 0). */
        void synchronizeRegistries() {
            if (collisionTasksVersion != collisionTaskRegistry.version()) {
                collisionTasks = workerIndex == 0 ? collisionTaskRegistry : collisionTaskRegistry.createWorkerCopy();
                compoundCollisions = new CompoundCollisions(collisionTasks, shapes);
                collisionTasksVersion = collisionTaskRegistry.version();
            }
            if (sweepTasksVersion != sweepTaskRegistry.version()) {
                sweepTasks = workerIndex == 0 ? sweepTaskRegistry : sweepTaskRegistry.createWorkerCopy();
                sweepTasksVersion = sweepTaskRegistry.version();
            }
        }

        /**
         * Tests the overlap between two packed collidable references. Returns {@link #SKIP} if the pair produces no
         * pair cache update (callbacks rejected it or no tester exists), else the update to apply; the results stay in
         * this worker's fields.
         */
        int test(int packedA, int packedB) {
            long pairKey = sortForPair(packedA, packedB);
            int a = CollidablePair.unpackA(pairKey);
            int b = CollidablePair.unpackB(pairKey);
            boolean twoBodies = CollidableReference.mobilityOf(b) != CollidableMobility.STATIC;
            int handleA = CollidableReference.rawHandleOf(a);
            int handleB = CollidableReference.rawHandleOf(b);
            // One of the bodies may sleep: the active tree is tested against the static tree, which also holds sleeping bodies.
            int setIndexA = bodies.handleToSetIndex[handleA];
            BodySet setA = bodies.sets[setIndexA];
            int indexA = bodies.handleToIndex[handleA];
            Collidable collidableA = setA.collidables[indexA];
            RigidPose poseA = setA.poses[indexA];
            TypedIndex shapeIndexB;
            RigidPose poseB;
            float speculativeMarginB;
            int indexB = -1;
            int setIndexB = 0;
            BodySet setB = null;
            if (twoBodies) {
                setIndexB = bodies.handleToSetIndex[handleB];
                setB = bodies.sets[setIndexB];
                indexB = bodies.handleToIndex[handleB];
                Collidable collidableB = setB.collidables[indexB];
                speculativeMarginB = collidableB.speculativeMargin;
                shapeIndexB = collidableB.shape;
                poseB = setB.poses[indexB];
            } else {
                int staticIndex = statics.handleToIndex[handleB];
                speculativeMarginB = 0;
                shapeIndexB = statics.shapes[staticIndex];
                poseB = statics.poses[staticIndex];
            }
            speculativeMargin.value = collidableA.speculativeMargin + speculativeMarginB;
            CollidableReference referenceA = new CollidableReference(a);
            CollidableReference referenceB = new CollidableReference(b);
            if (!callbacks.allowContactGeneration(workerIndex, referenceA, referenceB, speculativeMargin))
                return SKIP;
            IShape shapeA = shapes.getShape(collidableA.shape.type(), collidableA.shape.index());
            IShape shapeB = shapes.getShape(shapeIndexB.type(), shapeIndexB.index());
            offsetB.sub(poseB.position, poseA.position);
            CollidablePair pair = new CollidablePair(referenceA, referenceB);
            BodyVelocity velocityA = setA.velocities[indexA];
            BodyVelocity velocityB = twoBodies ? setB.velocities[indexB] : zeroVelocity;
            ContinuousDetection continuityB = twoBodies ? setB.collidables[indexB].continuity : statics.continuity[statics.handleToIndex[handleB]];
            // Port of AddBatchEntries' continuous path: a pair whose motion could exceed the speculative margin is swept, and
            // its contacts are generated at the time of impact (t1) and rewound to the start of the frame afterwards.
            Quaternion orientationA = poseA.orientation, orientationB = poseB.orientation;
            float continuousT = -1;
            int broadPhaseIndexB = twoBodies ? setB.collidables[indexB].broadPhaseIndex : statics.broadPhaseIndices[statics.handleToIndex[handleB]];
            if (collidableA.continuity.mode() == ContinuousDetectionMode.CONTINUOUS || continuityB.mode() == ContinuousDetectionMode.CONTINUOUS) {
                continuousT = sweep(pair, shapeA, shapeB, collidableA.continuity, continuityB, setIndexA > 0, !twoBodies || setIndexB > 0,
                        collidableA.broadPhaseIndex, broadPhaseIndexB, poseA, poseB, velocityA, velocityB);
                if (continuousT >= 0) {
                    PoseIntegration.integrate(poseA.orientation, velocityA.angular, continuousT, sweptOrientationA);
                    PoseIntegration.integrate(poseB.orientation, velocityB.angular, continuousT, sweptOrientationB);
                    orientationA = sweptOrientationA;
                    orientationB = sweptOrientationB;
                    relativeLinearVelocityB.sub(velocityB.linear, velocityA.linear);
                    offsetB.set(offsetB.x + relativeLinearVelocityB.x * continuousT, offsetB.y + relativeLinearVelocityB.y * continuousT,
                            offsetB.z + relativeLinearVelocityB.z * continuousT);
                }
            }
            IContactManifold pairManifold;
            if (shapeA instanceof IConvexShape convexA && shapeB instanceof IConvexShape convexB) {
                if (!collisionTasks.test(convexA, convexB, speculativeMargin.value, offsetB, orientationA, orientationB, convexManifold))
                    return SKIP;
                pairManifold = convexManifold;
            } else {
                relativeLinearVelocityA.sub(velocityA.linear, velocityB.linear);
                // Port of NarrowPhase.AddBatchEntries: passive/continuous collidables may expand their child queries beyond the margin.
                boolean allowExpansion = collidableA.continuity.allowExpansionBeyondSpeculativeMargin() || continuityB.allowExpansionBeyondSpeculativeMargin();
                float maximumExpansion = allowExpansion ? Float.MAX_VALUE : speculativeMargin.value;
                pairChildCallbacks.pair = pair;
                pairManifold = compoundCollisions.test(shapeA, shapeB, speculativeMargin.value, offsetB, orientationA, orientationB,
                        relativeLinearVelocityA, velocityA.angular, velocityB.angular, dt, maximumExpansion, pairChildCallbacks);
            }
            if (continuousT >= 0)
                rewindDepths(pairManifold, velocityA, velocityB, continuousT);
            boolean allowConstraint = callbacks.configureContactManifold(workerIndex, pair, pairManifold, material);
            boolean anyDynamic = !Bodies.isKinematic(setA.localInertias[indexA]) || (twoBodies && !Bodies.isKinematic(setB.localInertias[indexB]));
            allowConstraint = allowConstraint && pairManifold.count() > 0 && anyDynamic;
            this.pairKey = pairKey;
            this.twoBodies = twoBodies;
            this.allowConstraint = allowConstraint;
            this.handleA = handleA;
            this.handleB = handleB;
            this.manifold = pairManifold;
            if (allowConstraint && setIndexA != setIndexB && twoBodies) {
                // A new constraint would connect an active body to a sleeping island.
                sleepingSet = setIndexA > 0 ? setIndexA : setIndexB;
                return WAKE_THEN_UPDATE;
            }
            return UPDATE;
        }

        /**
         * Port of the sweep in NarrowPhase.AddBatchEntries. Returns the time of impact t1 if the pair needs a sweep and the
         * sweep hits, or -1 if the pair should be handled discretely.
         */
        private float sweep(CollidablePair pair, IShape shapeA, IShape shapeB, ContinuousDetection continuityA, ContinuousDetection continuityB,
                            boolean aInStaticTree, boolean bInStaticTree, int broadPhaseIndexA, int broadPhaseIndexB,
                            RigidPose poseA, RigidPose poseB, BodyVelocity velocityA, BodyVelocity velocityB) {
            SweepTask sweepTask = sweepTasks.getTask(shapeA.typeId(), shapeB.typeId());
            if (sweepTask == null || broadPhase == null)
                return -1;
            // Not every continuous pair needs a sweep: if no point can approach by more than the speculative margin, the
            // speculative contacts handle it. Shape radii are estimated from the broad phase bounds, like bepu.
            Tree treeA = aInStaticTree ? broadPhase.staticTree : broadPhase.activeTree;
            Tree treeB = bInStaticTree ? broadPhase.staticTree : broadPhase.activeTree;
            treeA.getLeafBounds(broadPhaseIndexA, leafMin, leafMax);
            float maximumRadiusA = leafMax.sub(leafMin).length() * 0.5f;
            treeB.getLeafBounds(broadPhaseIndexB, leafMin, leafMax);
            float maximumRadiusB = leafMax.sub(leafMin).length() * 0.5f;
            relativeLinearVelocityB.sub(velocityB.linear, velocityA.linear);
            if ((velocityA.angular.length() * maximumRadiusA + velocityB.angular.length() * maximumRadiusB + relativeLinearVelocityB.length()) * dt
                    <= speculativeMargin.value)
                return -1;
            boolean continuousA = continuityA.mode() == ContinuousDetectionMode.CONTINUOUS;
            boolean continuousB = continuityB.mode() == ContinuousDetectionMode.CONTINUOUS;
            float minimumSweepTimestepA = continuousA ? continuityA.minimumSweepTimestep() : Float.MAX_VALUE;
            float convergenceThresholdA = continuousA ? continuityA.sweepConvergenceThreshold() : Float.MAX_VALUE;
            float minimumSweepTimestepB = continuousB ? continuityB.minimumSweepTimestep() : Float.MAX_VALUE;
            float convergenceThresholdB = continuousB ? continuityB.sweepConvergenceThreshold() : Float.MAX_VALUE;
            // The smaller thresholds win, so high fidelity collidables get their precision even against low fidelity ones.
            if (sweepTask.sweep(shapeA, poseA.orientation, velocityA, shapeB, offsetB, poseB.orientation, velocityB, dt,
                    Math.min(minimumSweepTimestepA, minimumSweepTimestepB), Math.min(convergenceThresholdA, convergenceThresholdB), 25,
                    (childA, childB) -> callbacks.allowContactGeneration(workerIndex, pair, childA, childB), shapes, sweepTasks, sweepResult))
                return sweepResult.t1;
            return -1;
        }

        /**
         * Port of the continuous case of NarrowPhase's CCD continuation: contacts generated at time t are moved back to the
         * start of the frame by keeping their offsets and undoing the approach along each normal.
         */
        private void rewindDepths(IContactManifold manifold, BodyVelocity velocityA, BodyVelocity velocityB, float t) {
            relativeLinearVelocityB.sub(velocityB.linear, velocityA.linear);
            Vector3 manifoldOffsetB = manifold.getOffsetB();
            for (int i = 0; i < manifold.count(); ++i) {
                Vector3 offset = manifold.getOffset(i);
                ccdAngularA.cross(velocityA.angular, offset);
                ccdScratchA.sub(offset, manifoldOffsetB);
                ccdAngularB.cross(velocityB.angular, ccdScratchA);
                ccdScratchB.set(ccdAngularB.x - ccdAngularA.x + relativeLinearVelocityB.x, ccdAngularB.y - ccdAngularA.y + relativeLinearVelocityB.y,
                        ccdAngularB.z - ccdAngularA.z + relativeLinearVelocityB.z);
                // Convex manifolds report their shared normal for every contact.
                float velocityAtContact = Vector3.dot(ccdScratchB, manifold.getNormal(i));
                manifold.setDepth(i, manifold.getDepth(i) - velocityAtContact * t);
            }
        }
    }

    /** Forwards compound child callbacks of the pair being tested to {@link #callbacks} (one per worker, reused across pairs). */
    private final class PairChildCallbacks implements CompoundCollisions.ChildCallbacks {
        int workerIndex;
        CollidablePair pair;

        @Override
        public boolean allowChild(int childIndexA, int childIndexB) {
            return callbacks.allowContactGeneration(workerIndex, pair, childIndexA, childIndexB);
        }

        @Override
        public boolean configureChild(int childIndexA, int childIndexB, ConvexContactManifold childManifold) {
            return callbacks.configureContactManifold(workerIndex, pair, childIndexA, childIndexB, childManifold);
        }
    }

    private PairWorker[] workers = new PairWorker[0];

    private PairWorker worker(int workerIndex) {
        if (workerIndex >= workers.length)
            workers = Arrays.copyOf(workers, workerIndex + 1);
        PairWorker worker = workers[workerIndex];
        if (worker == null)
            worker = workers[workerIndex] = new PairWorker(workerIndex);
        worker.synchronizeRegistries();
        return worker;
    }

    public NarrowPhase(Bodies bodies, Statics statics, Shapes shapes, Solver solver, INarrowPhaseCallbacks callbacks, CollisionTaskRegistry registry) {
        this(bodies, statics, shapes, solver, callbacks, registry, SweepTaskRegistry.createDefault());
    }

    public NarrowPhase(Bodies bodies, Statics statics, Shapes shapes, Solver solver, INarrowPhaseCallbacks callbacks, CollisionTaskRegistry registry,
                       SweepTaskRegistry sweepTaskRegistry) {
        this.sweepTaskRegistry = sweepTaskRegistry;
        this.bodies = bodies;
        this.statics = statics;
        this.shapes = shapes;
        this.solver = solver;
        this.callbacks = callbacks;
        this.collisionTaskRegistry = registry;
        for (int i = 0; i < 4; ++i) {
            oneBodyDescriptions[i] = new ContactConvexDescription(i + 1, false);
            twoBodyDescriptions[i] = new ContactConvexDescription(i + 1, true);
        }
        for (int i = 0; i < 3; ++i) {
            oneBodyNonconvexDescriptions[i] = new ContactNonconvexDescription(i + 2, false);
            twoBodyNonconvexDescriptions[i] = new ContactNonconvexDescription(i + 2, true);
        }
        solver.setConstraintRemovedListener(this::onConstraintRemoved);
    }

    private void onConstraintRemoved(int handle) {
        if (handle < constraintHasPair.length && constraintHasPair[handle]) {
            constraintHasPair[handle] = false;
            int index = pairCache.indexOf(constraintToPairKey[handle]);
            if (index >= 0 && pairCache.getConstraintHandle(index) == handle)
                pairCache.setConstraintHandle(index, -1);
        }
    }

    private void trackConstraint(int handle, long pairKey) {
        if (handle >= constraintHasPair.length) {
            int n = Math.max(handle + 1, constraintHasPair.length * 2);
            constraintToPairKey = Arrays.copyOf(constraintToPairKey, n);
            constraintHasPair = Arrays.copyOf(constraintHasPair, n);
        }
        constraintToPairKey[handle] = pairKey;
        constraintHasPair[handle] = true;
    }

    /** The broad phase whose leaf bounds estimate shape radii for continuous collision detection. */
    public void setBroadPhase(BroadPhase broadPhase) {
        this.broadPhase = broadPhase;
    }

    /** Begins a new frame of overlap processing. */
    public void prepare(float dt) {
        this.dt = dt;
        ++frameIndex;
        dispatching = true;
    }

    /** Port of NarrowPhase.SortCollidableReferencesForPair: statics go to B, otherwise the lower body handle is A. */
    public static long sortForPair(int a, int b) {
        CollidableMobility aMobility = CollidableReference.mobilityOf(a);
        CollidableMobility bMobility = CollidableReference.mobilityOf(b);
        boolean swap = (aMobility != CollidableMobility.STATIC && bMobility != CollidableMobility.STATIC
                && CollidableReference.rawHandleOf(a) > CollidableReference.rawHandleOf(b)) || aMobility == CollidableMobility.STATIC;
        return swap ? CollidablePair.pack(b, a) : CollidablePair.pack(a, b);
    }

    /** Handles an overlap reported by the broad phase between two packed collidable references. */
    public void handleOverlap(int workerIndex, int packedA, int packedB) {
        PairWorker worker = worker(0);
        int outcome = worker.test(packedA, packedB);
        if (outcome != SKIP)
            apply(outcome, packedA, packedB, worker.pairKey, worker.twoBodies, worker.allowConstraint, worker.handleA, worker.handleB,
                    worker.sleepingSet, worker.manifold, worker.material);
    }

    /** A pair's test result, kept until the ordered apply of a multithreaded dispatch. */
    private static final class PairResult {
        int outcome, packedA, packedB, handleA, handleB, sleepingSet;
        long pairKey;
        boolean twoBodies, allowConstraint, convex;
        final ConvexContactManifold convexManifold = new ConvexContactManifold();
        final NonconvexContactManifold nonconvexManifold = new NonconvexContactManifold();
        final PairMaterialProperties material = new PairMaterialProperties();

        void set(PairWorker worker, int outcome, int packedA, int packedB) {
            this.outcome = outcome;
            this.packedA = packedA;
            this.packedB = packedB;
            if (outcome == SKIP)
                return;
            pairKey = worker.pairKey;
            twoBodies = worker.twoBodies;
            allowConstraint = worker.allowConstraint;
            handleA = worker.handleA;
            handleB = worker.handleB;
            sleepingSet = worker.sleepingSet;
            material.set(worker.material);
            if (worker.manifold instanceof ConvexContactManifold m) {
                convex = true;
                convexManifold.set(m);
            } else {
                convex = false;
                nonconvexManifold.set((NonconvexContactManifold) worker.manifold);
            }
        }
    }

    private PairResult[] results = new PairResult[0];
    /** Overlaps per claimed block in a multithreaded dispatch. */
    private static final int OVERLAP_BLOCK_SIZE = 16;

    /**
     * Handles {@code count} overlaps, each packed as {@code CollidablePair.pack(packedA, packedB)}, spread over the
     * dispatcher's workers. Manifolds are computed in parallel; the pair cache and the solver are then updated in the
     * overlaps' order, so the outcome is the same as handling them one by one with {@link #handleOverlap}.
     */
    public void handleOverlaps(long[] overlaps, int count, com.codewalker.bepu.utilities.threading.IThreadDispatcher dispatcher) {
        int blockCount = (count + OVERLAP_BLOCK_SIZE - 1) / OVERLAP_BLOCK_SIZE;
        int workerCount = dispatcher == null ? 1 : Math.min(dispatcher.threadCount(), blockCount / 2);
        if (workerCount < 2) {
            for (int i = 0; i < count; ++i)
                handleOverlap(0, CollidablePair.unpackA(overlaps[i]), CollidablePair.unpackB(overlaps[i]));
            return;
        }
        if (results.length < count) {
            int oldLength = results.length;
            results = Arrays.copyOf(results, Math.max(count, oldLength * 2));
            for (int i = oldLength; i < results.length; ++i)
                results[i] = new PairResult();
        }
        for (int i = 0; i < workerCount; ++i)
            worker(i);
        PairResult[] results = this.results;
        java.util.concurrent.atomic.AtomicInteger nextBlock = new java.util.concurrent.atomic.AtomicInteger();
        dispatcher.dispatchWorkers(workerIndex -> {
            PairWorker worker = workers[workerIndex];
            int block;
            while ((block = nextBlock.getAndIncrement()) < blockCount) {
                int end = Math.min(count, (block + 1) * OVERLAP_BLOCK_SIZE);
                for (int i = block * OVERLAP_BLOCK_SIZE; i < end; ++i) {
                    int packedA = CollidablePair.unpackA(overlaps[i]), packedB = CollidablePair.unpackB(overlaps[i]);
                    results[i].set(worker, worker.test(packedA, packedB), packedA, packedB);
                }
            }
        }, workerCount);
        for (int i = 0; i < count; ++i) {
            PairResult r = results[i];
            if (r.outcome != SKIP)
                apply(r.outcome, r.packedA, r.packedB, r.pairKey, r.twoBodies, r.allowConstraint, r.handleA, r.handleB, r.sleepingSet,
                        r.convex ? r.convexManifold : r.nonconvexManifold, r.material);
        }
    }

    /** The sequential half of overlap handling: wakes islands if needed and updates the pair cache and the constraint. */
    private void apply(int outcome, int packedA, int packedB, long pairKey, boolean twoBodies, boolean allowConstraint, int handleA, int handleB,
                       int sleepingSet, IContactManifold manifold, PairMaterialProperties material) {
        if (outcome == WAKE_THEN_UPDATE) {
            // The island cannot be woken while the broad phase trees are being traversed, so wake it after dispatch and
            // retest the pair then (bepu's PendingSetAwakenings). Outside dispatch the island can be woken right away.
            if (dispatching) {
                pendingSetAwakenings.add(sleepingSet);
                deferredPairs.add(CollidablePair.pack(packedA, packedB));
                return;
            }
            IntList one = new IntList(1);
            one.add(sleepingSet);
            setAwakener.accept(one);
        }
        bodyHandles[0] = handleA;
        bodyHandles[1] = handleB;
        updateConstraint(pairKey, twoBodies, allowConstraint, manifold, material);
    }

    /** Port of NarrowPhase.RedistributeImpulses. */
    private static void redistributeImpulses(int oldContactCount, int[] oldFeatureIds, int oldFeatureOffset, float[] oldImpulses,
                                             int newContactCount, int[] newFeatureIds, float[] newImpulses) {
        int unmatchedCount = 0;
        for (int i = 0; i < newContactCount; ++i) {
            newImpulses[i] = -1;
            int featureId = newFeatureIds[i];
            for (int j = 0; j < oldContactCount; ++j) {
                if (oldFeatureIds[oldFeatureOffset + j] == featureId) {
                    newImpulses[i] = oldImpulses[j];
                    oldImpulses[j] = 0;
                    break;
                }
            }
            if (newImpulses[i] < 0)
                ++unmatchedCount;
        }
        if (unmatchedCount > 0) {
            float unmatchedImpulse = 0;
            for (int i = 0; i < oldContactCount; ++i)
                unmatchedImpulse += oldImpulses[i];
            float impulsePerUnmatched = unmatchedImpulse / unmatchedCount;
            for (int i = 0; i < newContactCount; ++i)
                if (newImpulses[i] < 0)
                    newImpulses[i] = impulsePerUnmatched;
        }
    }

    /**
     * Port of NarrowPhase.UpdateConstraintForManifold's type selection: convex manifolds (and nonconvex manifolds with a
     * single contact, using that contact's normal) become convex contact constraints, the rest nonconvex ones.
     */
    private com.codewalker.bepu.physics.constraints.IConstraintDescription buildDescription(boolean twoBodies, IContactManifold m, PairMaterialProperties material) {
        int count = m.count();
        if (m.isConvex() || count == 1) {
            ContactConvexDescription description = twoBodies ? twoBodyDescriptions[count - 1] : oneBodyDescriptions[count - 1];
            for (int i = 0; i < count; ++i) {
                description.contacts[i].offsetA.set(m.getOffset(i));
                description.contacts[i].penetrationDepth = m.getDepth(i);
            }
            description.offsetB.set(m.getOffsetB());
            description.normal.set(m.getNormal(0));
            description.frictionCoefficient = material.frictionCoefficient;
            description.springSettings.set(material.contactSpringSettings);
            description.maximumRecoveryVelocity = material.maximumRecoveryVelocity;
            return description;
        }
        ContactNonconvexDescription description = twoBodies ? twoBodyNonconvexDescriptions[count - 2] : oneBodyNonconvexDescriptions[count - 2];
        for (int i = 0; i < count; ++i) {
            ContactNonconvexDescription.Contact c = description.contacts[i];
            c.offsetA.set(m.getOffset(i));
            c.normal.set(m.getNormal(i));
            c.penetrationDepth = m.getDepth(i);
        }
        description.offsetB.set(m.getOffsetB());
        description.frictionCoefficient = material.frictionCoefficient;
        description.springSettings.set(material.contactSpringSettings);
        description.maximumRecoveryVelocity = material.maximumRecoveryVelocity;
        return description;
    }

    /** Index of a contact's penetration impulse within a contact constraint's accumulated impulses. */
    private static int penetrationImpulseIndex(int constraintTypeId, int contactIndex) {
        return ContactNonconvexTypeProcessor.isNonconvexContactType(constraintTypeId)
                ? ContactNonconvexTypeProcessor.penetrationImpulseIndex(contactIndex)
                : ContactConvexTypeProcessor.penetrationImpulseIndex(contactIndex);
    }

    private void writePenetrationImpulses(int constraintHandle, int count) {
        TypeBatch typeBatch = solver.getTypeBatchForConstraint(constraintHandle);
        int typeId = solver.getConstraintTypeId(constraintHandle);
        int base = solver.getIndexInTypeBatch(constraintHandle) * typeBatch.impulseStride;
        for (int i = 0; i < count; ++i)
            typeBatch.accumulatedImpulses[base + penetrationImpulseIndex(typeId, i)] = newImpulses[i];
    }

    private void updateConstraint(long pairKey, boolean twoBodies, boolean allowConstraint, IContactManifold manifold, PairMaterialProperties material) {
        int index = pairCache.indexOf(pairKey);
        int oldHandle = index >= 0 ? pairCache.getConstraintHandle(index) : -1;
        if (!allowConstraint) {
            if (oldHandle >= 0)
                solver.remove(new ConstraintHandle(oldHandle));
            if (index < 0)
                index = pairCache.add(pairKey, -1);
            pairCache.setConstraintHandle(index, -1);
            pairCache.featureCounts[index] = 0;
            pairCache.freshness[index] = frameIndex;
            return;
        }
        int newCount = manifold.count();
        for (int i = 0; i < newCount; ++i)
            newFeatureIds[i] = manifold.getFeatureId(i);
        com.codewalker.bepu.physics.constraints.IConstraintDescription description = buildDescription(twoBodies, manifold, material);
        int newTypeId = description.constraintTypeId();
        int newHandle;
        if (oldHandle >= 0) {
            TypeBatch oldBatch = solver.getTypeBatchForConstraint(oldHandle);
            int oldBase = solver.getIndexInTypeBatch(oldHandle) * oldBatch.impulseStride;
            int oldCount = pairCache.featureCounts[index];
            int oldTypeId = solver.getConstraintTypeId(oldHandle);
            for (int i = 0; i < oldCount; ++i)
                oldImpulses[i] = oldBatch.accumulatedImpulses[oldBase + penetrationImpulseIndex(oldTypeId, i)];
            redistributeImpulses(oldCount, pairCache.featureIds, index * 4, oldImpulses, newCount, newFeatureIds, newImpulses);
            if (solver.getConstraintTypeId(oldHandle) == newTypeId) {
                newHandle = oldHandle;
                solver.applyDescriptionWithoutWaking(oldHandle, description);
                writePenetrationImpulses(newHandle, newCount);
            } else {
                newHandle = solver.add(bodyHandles, twoBodies ? 2 : 1, description).value();
                writePenetrationImpulses(newHandle, newCount);
                solver.remove(new ConstraintHandle(oldHandle));
                trackConstraint(newHandle, pairKey);
            }
        } else {
            Arrays.fill(newImpulses, 0);
            newHandle = solver.add(bodyHandles, twoBodies ? 2 : 1, description).value();
            trackConstraint(newHandle, pairKey);
            if (index < 0)
                index = pairCache.add(pairKey, newHandle);
        }
        // The removal listener may have modified the entry; index stays valid because entries are only removed in flush.
        pairCache.setConstraintHandle(index, newHandle);
        pairCache.featureCounts[index] = newCount;
        for (int i = 0; i < newCount; ++i)
            pairCache.featureIds[index * 4 + i] = newFeatureIds[i];
        pairCache.freshness[index] = frameIndex;
    }

    /** Removes pairs (and their constraints) that were not updated during this frame. Port of PairCache stale removal. */
    public void flush() {
        dispatching = false;
        if (pendingSetAwakenings.count > 0) {
            // Woken pair cache entries are marked fresh, so the stale removal below keeps them.
            setAwakener.accept(pendingSetAwakenings);
            pendingSetAwakenings.clear();
            for (long pair : deferredPairs) {
                handleOverlap(0, CollidablePair.unpackA(pair), CollidablePair.unpackB(pair));
            }
            deferredPairs.clear();
        }
        for (int i = pairCache.count() - 1; i >= 0; --i) {
            if (pairCache.freshness[i] != frameIndex) {
                int handle = pairCache.getConstraintHandle(i);
                if (handle >= 0)
                    solver.remove(new ConstraintHandle(handle));
                pairCache.removeAt(i);
            }
        }
    }

    /**
     * Moves the pair cache entries of the given (still active) constraints into the sleeping set's storage.
     * Port of PairCache.SleepTypeBatchPairs.
     */
    public void sleepPairs(int setIndex, int[] constraintHandles) {
        if (setIndex >= sleepingPairs.length)
            sleepingPairs = Arrays.copyOf(sleepingPairs, Math.max(setIndex + 1, sleepingPairs.length * 2));
        ArrayList<SleepingPair> list = new ArrayList<>(constraintHandles.length);
        for (int handle : constraintHandles) {
            if (handle >= constraintHasPair.length || !constraintHasPair[handle])
                continue; // Not a contact constraint.
            long key = constraintToPairKey[handle];
            int index = pairCache.indexOf(key);
            if (index < 0)
                continue;
            int count = pairCache.featureCounts[index];
            list.add(new SleepingPair(key, handle, Arrays.copyOfRange(pairCache.featureIds, index * 4, index * 4 + 4), count));
            pairCache.removeAt(index);
        }
        sleepingPairs[setIndex] = list;
    }

    /** Restores the pair cache entries of a woken set, marking them fresh for the current frame. */
    public void awakenPairs(int setIndex) {
        if (setIndex >= sleepingPairs.length || sleepingPairs[setIndex] == null)
            return;
        for (SleepingPair pair : sleepingPairs[setIndex]) {
            int index = pairCache.add(pair.pairKey(), pair.constraintHandle());
            System.arraycopy(pair.featureIds(), 0, pairCache.featureIds, index * 4, 4);
            pairCache.featureCounts[index] = pair.featureCount();
            pairCache.freshness[index] = frameIndex;
        }
        sleepingPairs[setIndex] = null;
    }

    /** Number of pair cache entries stored for sleeping sets. */
    public int getSleepingPairCount() {
        int count = 0;
        for (ArrayList<SleepingPair> list : sleepingPairs)
            if (list != null)
                count += list.size();
        return count;
    }

    public void clear() {
        pairCache.clear();
        Arrays.fill(constraintHasPair, false);
        Arrays.fill(sleepingPairs, null);
        pendingSetAwakenings.clear();
        deferredPairs.clear();
        dispatching = false;
    }
}
