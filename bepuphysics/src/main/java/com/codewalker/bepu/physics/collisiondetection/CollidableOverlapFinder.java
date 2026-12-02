package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.utilities.threading.IThreadDispatcher;

import java.util.Arrays;

/**
 * Finds broad phase overlaps and dispatches them to the narrow phase. Port of CollidableOverlapFinder. The tree
 * traversals are single threaded; with a dispatcher, the overlaps are collected first and handed to
 * {@link NarrowPhase#handleOverlaps} to be tested in parallel.
 */
public final class CollidableOverlapFinder {
    private final NarrowPhase narrowPhase;
    private final BroadPhase broadPhase;
    private long[] overlaps = new long[256];
    private int overlapCount;

    public CollidableOverlapFinder(NarrowPhase narrowPhase, BroadPhase broadPhase) {
        this.narrowPhase = narrowPhase;
        this.broadPhase = broadPhase;
    }

    public void dispatchOverlaps(float dt) {
        dispatchOverlaps(dt, null);
    }

    public void dispatchOverlaps(float dt, IThreadDispatcher dispatcher) {
        narrowPhase.prepare(dt);
        if (dispatcher == null || dispatcher.threadCount() == 1) {
            broadPhase.activeTree.getSelfOverlaps((a, b) -> narrowPhase.handleOverlap(0, broadPhase.activeLeaves[a], broadPhase.activeLeaves[b]));
            broadPhase.activeTree.getOverlaps(broadPhase.staticTree, (a, b) -> narrowPhase.handleOverlap(0, broadPhase.activeLeaves[a], broadPhase.staticLeaves[b]));
        } else {
            overlapCount = 0;
            broadPhase.activeTree.getSelfOverlaps((a, b) -> addOverlap(broadPhase.activeLeaves[a], broadPhase.activeLeaves[b]));
            broadPhase.activeTree.getOverlaps(broadPhase.staticTree, (a, b) -> addOverlap(broadPhase.activeLeaves[a], broadPhase.staticLeaves[b]));
            narrowPhase.handleOverlaps(overlaps, overlapCount, dispatcher);
        }
        narrowPhase.flush();
    }

    private void addOverlap(int packedA, int packedB) {
        if (overlapCount == overlaps.length)
            overlaps = Arrays.copyOf(overlaps, overlapCount * 2);
        overlaps[overlapCount++] = CollidablePair.pack(packedA, packedB);
    }
}
