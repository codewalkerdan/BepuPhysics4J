package com.codewalker.bepu.physics.collisiondetection;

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
     * Number of frames between full rebuilds of the active tree. Bepu refines incrementally every frame; that refinement is
     * not yet ported, so the Java version periodically rebuilds the active tree by reinsertion to keep query quality up.
     * Set to 0 to disable.
     */
    public int activeTreeRebuildPeriod = 32;
    private int framesSinceRebuild;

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
     * Removes the active leaf. If another leaf was moved into the removed slot, returns its packed collidable reference
     * (the caller must update that collidable's broad phase index to {@code index}); otherwise returns -1.
     */
    public int removeActiveAt(int index) {
        int movedLeafIndex = activeTree.removeAt(index);
        if (movedLeafIndex >= 0) {
            int moved = activeLeaves[movedLeafIndex];
            activeLeaves[index] = moved;
            return moved;
        }
        return -1;
    }

    /** See {@link #removeActiveAt(int)}. */
    public int removeStaticAt(int index) {
        int movedLeafIndex = staticTree.removeAt(index);
        if (movedLeafIndex >= 0) {
            int moved = staticLeaves[movedLeafIndex];
            staticLeaves[index] = moved;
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

    /** Listener notified when a leaf moves during a rebuild, so owners can update their broad phase indices. */
    public interface LeafMoveListener {
        void activeLeafMoved(int collidable, int newIndex);
    }

    private LeafMoveListener leafMoveListener;

    public void setLeafMoveListener(LeafMoveListener listener) {
        this.leafMoveListener = listener;
    }

    /** Refits the active tree after bounds updates and occasionally rebuilds it. */
    public void update() {
        activeTree.refit();
        if (activeTreeRebuildPeriod > 0 && ++framesSinceRebuild >= activeTreeRebuildPeriod && activeTree.leafCount > 2 && leafMoveListener != null) {
            framesSinceRebuild = 0;
            rebuildActiveTree();
        }
    }

    private void rebuildActiveTree() {
        int count = activeTree.leafCount;
        float[] bounds = new float[count * 6];
        int[] references = Arrays.copyOf(activeLeaves, count);
        Vector3 min = new Vector3(), max = new Vector3();
        for (int i = 0; i < count; ++i) {
            activeTree.getLeafBounds(i, min, max);
            bounds[i * 6] = min.x;
            bounds[i * 6 + 1] = min.y;
            bounds[i * 6 + 2] = min.z;
            bounds[i * 6 + 3] = max.x;
            bounds[i * 6 + 4] = max.y;
            bounds[i * 6 + 5] = max.z;
        }
        activeTree.clear();
        // Insert in a shuffled but deterministic order to avoid degenerate sequential insertion patterns.
        int[] order = new int[count];
        for (int i = 0; i < count; ++i) order[i] = i;
        long seed = 0x9E3779B97F4A7C15L;
        for (int i = count - 1; i > 0; --i) {
            seed = seed * 6364136223846793005L + 1442695040888963407L;
            int j = (int) ((seed >>> 33) % (i + 1));
            int t = order[i];
            order[i] = order[j];
            order[j] = t;
        }
        for (int k = 0; k < count; ++k) {
            int i = order[k];
            min.set(bounds[i * 6], bounds[i * 6 + 1], bounds[i * 6 + 2]);
            max.set(bounds[i * 6 + 3], bounds[i * 6 + 4], bounds[i * 6 + 5]);
            int leaf = activeTree.add(min, max);
            activeLeaves[leaf] = references[i];
            leafMoveListener.activeLeafMoved(references[i], leaf);
        }
    }

    public void clear() {
        activeTree.clear();
        staticTree.clear();
    }
}
