package com.codewalker.bepu.physics.collisiondetection;

/** Finds broad phase overlaps and dispatches them to the narrow phase. Port of CollidableOverlapFinder (single threaded). */
public final class CollidableOverlapFinder {
    private final NarrowPhase narrowPhase;
    private final BroadPhase broadPhase;

    public CollidableOverlapFinder(NarrowPhase narrowPhase, BroadPhase broadPhase) {
        this.narrowPhase = narrowPhase;
        this.broadPhase = broadPhase;
    }

    public void dispatchOverlaps(float dt) {
        narrowPhase.prepare(dt);
        broadPhase.activeTree.getSelfOverlaps((a, b) -> narrowPhase.handleOverlap(0, broadPhase.activeLeaves[a], broadPhase.activeLeaves[b]));
        broadPhase.activeTree.getOverlaps(broadPhase.staticTree, (a, b) -> narrowPhase.handleOverlap(0, broadPhase.activeLeaves[a], broadPhase.staticLeaves[b]));
        narrowPhase.flush();
    }
}
