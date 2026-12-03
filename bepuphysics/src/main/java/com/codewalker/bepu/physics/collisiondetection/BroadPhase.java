package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.trees.Tree;
import com.codewalker.bepu.utilities.Vector3;

import java.util.Arrays;

/**
 * Manages the bounding volume hierarchies of active and static collidables. Port of BepuPhysics.CollisionDetection.BroadPhase.
 * Leaves store packed {@code CollidableReference} values.
 */
public final class BroadPhase {
    public int[] activeLeaves;
    public int[] staticLeaves;
    public final Tree activeTree;
    public final Tree staticTree;

    /**
     * Decides how much refinement a tree gets in a frame. Port of bepu's {@code BroadPhase.RefinementScheduler}.
     */
    @FunctionalInterface
    public interface RefinementScheduler {
        /**
         * Fills {@code result} with the refinement to run this frame for {@code tree}.
         *
         * @param frameIndex index of the frame as tracked by the broad phase
         */
        void schedule(int frameIndex, Tree tree, RefinementSchedule result);
    }

    /** Sizes and counts of one frame's refinement. */
    public static final class RefinementSchedule {
        /** Size of the root refinement; zero or negative skips it. */
        public int rootRefinementSize;
        /** Number of subtree refinements to perform. */
        public int subtreeRefinementCount;
        /** Target leaf count of each subtree refinement. */
        public int subtreeRefinementSize;
        /** True if the root refinement collects subtrees with a priority queue (larger nodes first). */
        public boolean usePriorityQueue;
    }

    /**
     * Port of bepu's {@code DefaultRefinementScheduler}.
     *
     * @param optimizationFraction     target fraction of the tree to be optimized per frame
     * @param rootRefinementPeriod     period, in frames, of root refinements
     * @param rootRefinementSizeScale  multiplier on the square root of the leaf count for the root refinement size
     * @param subtreeRefinementSizeScale multiplier on the square root of the leaf count for the subtree refinement size
     * @param nonpriorityPeriod        period between non-priority-queue root refinements, in root refinements
     */
    public static void defaultRefinementScheduler(float optimizationFraction, int rootRefinementPeriod, float rootRefinementSizeScale,
                                                  float subtreeRefinementSizeScale, int nonpriorityPeriod, int frameIndex, Tree tree, RefinementSchedule result) {
        boolean refineRoot = frameIndex % rootRefinementPeriod == 0;
        int targetOptimizedLeafCount = (int) Math.ceil(tree.leafCount * optimizationFraction);
        // The square root of the leaf count gets roughly halfway down the tree; refinements must be larger than that so
        // subtrees can exchange nodes through the root refinement.
        float sqrtLeafCount = (float) Math.sqrt(tree.leafCount);
        int targetRootRefinementSize = (int) Math.ceil(sqrtLeafCount * rootRefinementSizeScale);
        int subtreeRefinementSize = (int) Math.ceil(sqrtLeafCount * subtreeRefinementSizeScale);
        // Root refinements cost more (priority queue collection), so they replace some subtree refinements.
        float subtreeRefinementsPerRootRefinementInCost = targetRootRefinementSize * log2(targetRootRefinementSize)
                / (subtreeRefinementSize * log2(subtreeRefinementSize));
        int subtreeRefinementCount = Math.max(0, (int) Math.rint((float) targetOptimizedLeafCount / subtreeRefinementSize
                - (refineRoot ? subtreeRefinementsPerRootRefinementInCost : 0)));
        if (!refineRoot)
            subtreeRefinementCount = Math.max(1, subtreeRefinementCount);
        result.rootRefinementSize = refineRoot ? targetRootRefinementSize : 0;
        result.subtreeRefinementCount = subtreeRefinementCount;
        result.subtreeRefinementSize = subtreeRefinementSize;
        result.usePriorityQueue = (frameIndex / rootRefinementPeriod) % nonpriorityPeriod != 0;
    }

    private static float log2(float x) {
        return (float) (StrictMath.log(x) / StrictMath.log(2));
    }

    /** Bepu's default active tree schedule: a twentieth of the tree per frame, root refinement every other frame. */
    public static void defaultActiveRefinementScheduler(int frameIndex, Tree tree, RefinementSchedule result) {
        defaultRefinementScheduler(1f / 20f, 2, 1, 4, 16, frameIndex, tree, result);
    }

    /** Bepu's default static tree schedule: a hundredth of the tree per frame, root refinement every other frame. */
    public static void defaultStaticRefinementScheduler(int frameIndex, Tree tree, RefinementSchedule result) {
        defaultRefinementScheduler(1f / 100f, 2, 1, 4, 16, frameIndex, tree, result);
    }

    /** Refinement schedule of the active tree. */
    public RefinementScheduler activeRefinementSchedule = BroadPhase::defaultActiveRefinementScheduler;
    /** Refinement schedule of the static tree (statics and sleeping bodies). */
    public RefinementScheduler staticRefinementSchedule = BroadPhase::defaultStaticRefinementScheduler;
    private final RefinementSchedule activeSchedule = new RefinementSchedule(), staticSchedule = new RefinementSchedule();
    private int frameIndex;
    private int activeSubtreeRefinementStartIndex, staticSubtreeRefinementStartIndex;

    public BroadPhase(int initialActiveLeafCapacity, int initialStaticLeafCapacity) {
        activeTree = new Tree(Math.max(1, initialActiveLeafCapacity));
        staticTree = new Tree(Math.max(1, initialStaticLeafCapacity));
        activeLeaves = new int[Math.max(1, initialActiveLeafCapacity)];
        staticLeaves = new int[Math.max(1, initialStaticLeafCapacity)];
    }

    private static int[] ensure(int[] leaves, int index) {
        if (index >= leaves.length)
            return Arrays.copyOf(leaves, Math.max(index + 1, leaves.length * 2));
        return leaves;
    }

    public int addActive(int collidable, Vector3 min, Vector3 max) {
        int leafIndex = activeTree.add(min, max);
        activeLeaves = ensure(activeLeaves, leafIndex);
        activeLeaves[leafIndex] = collidable;
        return leafIndex;
    }

    public int addStatic(int collidable, Vector3 min, Vector3 max) {
        int leafIndex = staticTree.add(min, max);
        staticLeaves = ensure(staticLeaves, leafIndex);
        staticLeaves[leafIndex] = collidable;
        return leafIndex;
    }

    /**
     * Removes the active leaf. If another leaf was moved into the removed slot, the {@link LeafMoveListener} is notified
     * and its packed collidable reference is returned; otherwise returns -1.
     */
    public int removeActiveAt(int index) {
        int movedLeafIndex = activeTree.removeAt(index);
        if (movedLeafIndex >= 0) {
            int moved = activeLeaves[movedLeafIndex];
            activeLeaves[index] = moved;
            if (leafMoveListener != null)
                leafMoveListener.leafMoved(moved, index, true);
            return moved;
        }
        return -1;
    }

    /**
     * Removes the static tree leaf. The static tree holds statics and sleeping bodies. See {@link #removeActiveAt(int)}.
     */
    public int removeStaticAt(int index) {
        int movedLeafIndex = staticTree.removeAt(index);
        if (movedLeafIndex >= 0) {
            int moved = staticLeaves[movedLeafIndex];
            staticLeaves[index] = moved;
            if (leafMoveListener != null)
                leafMoveListener.leafMoved(moved, index, false);
            return moved;
        }
        return -1;
    }

    public void getActiveBounds(int index, Vector3 min, Vector3 max) {
        activeTree.getLeafBounds(index, min, max);
    }

    public void getStaticBounds(int index, Vector3 min, Vector3 max) {
        staticTree.getLeafBounds(index, min, max);
    }

    /** Writes the active leaf bounds without refitting; {@link #update()} refits. */
    public void setActiveBoundsWithoutRefit(int index, Vector3 min, Vector3 max) {
        activeTree.setLeafBoundsWithoutRefit(index, min, max);
    }

    public void updateActiveBounds(int index, Vector3 min, Vector3 max) {
        activeTree.updateBounds(index, min, max);
    }

    public void updateStaticBounds(int index, Vector3 min, Vector3 max) {
        staticTree.updateBounds(index, min, max);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Queries (BroadPhase_Queries.cs)
    // ---------------------------------------------------------------------------------------------------------------

    /** Receives collidables whose bounds a swept box touches. Port of bepu's {@code IBroadPhaseSweepTester}. */
    @FunctionalInterface
    public interface SweepTester {
        /** {@code maximumT[0]} holds the sweep's current maximum and may be lowered to shorten the rest of the sweep. */
        void test(CollidableReference collidable, float[] maximumT);
    }

    /** Receives collidables whose bounds overlap a query box. */
    @FunctionalInterface
    public interface OverlapEnumerator {
        void loopBody(CollidableReference collidable);
    }

    private final Tree.TreeRay sweepRay = new Tree.TreeRay();

    /**
     * Finds every collidable (active tree first, then the static tree, which also holds sleeping bodies) whose bounds the
     * box [min, max] touches while swept along {@code direction} up to {@code maximumT} (in units of the direction's
     * length). The maximum t lowered by the tester carries over to the static tree, as in bepu. Not reentrant.
     */
    public void sweep(Vector3 min, Vector3 max, Vector3 direction, float maximumT, SweepTester tester) {
        // Tree.ConvertBoxToCentroidWithExtent + TreeRay.CreateFrom.
        float halfMinX = 0.5f * min.x, halfMinY = 0.5f * min.y, halfMinZ = 0.5f * min.z;
        float halfMaxX = 0.5f * max.x, halfMaxY = 0.5f * max.y, halfMaxZ = 0.5f * max.z;
        float ex = halfMaxX - halfMinX, ey = halfMaxY - halfMinY, ez = halfMaxZ - halfMinZ;
        Tree.TreeRay ray = sweepRay.set(halfMaxX + halfMinX, halfMaxY + halfMinY, halfMaxZ + halfMinZ, direction, maximumT);
        activeTree.sweep(ex, ey, ez, ray, (leafIndex, maxT) -> tester.test(CollidableReference.of(activeLeaves[leafIndex]), maxT));
        staticTree.sweep(ex, ey, ez, ray, (leafIndex, maxT) -> tester.test(CollidableReference.of(staticLeaves[leafIndex]), maxT));
    }

    /** Reports every collidable whose bounds overlap [min, max], active tree first. Port of bepu's {@code GetOverlaps}. */
    public void getOverlaps(Vector3 min, Vector3 max, OverlapEnumerator enumerator) {
        activeTree.getOverlaps(min, max, leafIndex -> enumerator.loopBody(CollidableReference.of(activeLeaves[leafIndex])));
        staticTree.getOverlaps(min, max, leafIndex -> enumerator.loopBody(CollidableReference.of(staticLeaves[leafIndex])));
    }

    /**
     * Listener notified when a leaf changes index (removal of another leaf), so the owner of the
     * collidable (a body in any set, or a static) can update its broad phase index. Installed by the Simulation.
     */
    public interface LeafMoveListener {
        void leafMoved(int collidable, int newIndex, boolean activeTree);
    }

    private LeafMoveListener leafMoveListener;

    public void setLeafMoveListener(LeafMoveListener listener) {
        this.leafMoveListener = listener;
    }

    /**
     * Incrementally refines both trees, then refits the active tree (whose leaf bounds were written without refitting)
     * while reordering its nodes for cache coherence. Port of bepu's single threaded {@code BroadPhase.Update2}: the
     * refinement runs on the previous frame's internal bounds, as in bepu. Leaf indices never change.
     */
    public void update() {
        activeRefinementSchedule.schedule(frameIndex, activeTree, activeSchedule);
        staticRefinementSchedule.schedule(frameIndex, staticTree, staticSchedule);
        staticSubtreeRefinementStartIndex = staticTree.refine2(staticSchedule.rootRefinementSize, staticSubtreeRefinementStartIndex,
                staticSchedule.subtreeRefinementCount, staticSchedule.subtreeRefinementSize, staticSchedule.usePriorityQueue);
        activeSubtreeRefinementStartIndex = activeTree.refine2(activeSchedule.rootRefinementSize, activeSubtreeRefinementStartIndex,
                activeSchedule.subtreeRefinementCount, activeSchedule.subtreeRefinementSize, activeSchedule.usePriorityQueue);
        activeTree.refit2WithCacheOptimization();
        frameIndex = frameIndex == Integer.MAX_VALUE ? 0 : frameIndex + 1;
    }

    public void clear() {
        activeTree.clear();
        staticTree.clear();
    }
}
