package com.codewalker.bepu.physics.collidables;

/** Collision state of a body or static. Port of BepuPhysics.Collidables.Collidable. */
public final class Collidable {
    public TypedIndex shape = TypedIndex.NONE;
    public ContinuousDetection continuity = ContinuousDetection.DISCRETE;
    public float minimumSpeculativeMargin;
    public float maximumSpeculativeMargin;
    /** Automatically computed size of the margin around the surface within which contacts will be generated. */
    public float speculativeMargin;
    /** Index of the collidable in the broad phase. Only meaningful if the shape exists. */
    public int broadPhaseIndex = -1;

    public Collidable set(Collidable other) {
        shape = other.shape;
        continuity = other.continuity;
        minimumSpeculativeMargin = other.minimumSpeculativeMargin;
        maximumSpeculativeMargin = other.maximumSpeculativeMargin;
        speculativeMargin = other.speculativeMargin;
        broadPhaseIndex = other.broadPhaseIndex;
        return this;
    }
}
