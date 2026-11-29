package com.codewalker.bepu.physics.collidables;

/** Port of BepuPhysics.Collidables.CollidableDescription. */
public record CollidableDescription(TypedIndex shape, float minimumSpeculativeMargin, float maximumSpeculativeMargin, ContinuousDetection continuity) {

    /** Passive collidable with a minimum margin of 0 and unbounded maximum margin (bepu's implicit TypedIndex conversion). */
    public CollidableDescription(TypedIndex shape) {
        this(shape, 0, Float.MAX_VALUE, ContinuousDetection.PASSIVE);
    }

    public CollidableDescription(TypedIndex shape, float maximumSpeculativeMargin, ContinuousDetection continuity) {
        this(shape, 0, maximumSpeculativeMargin, continuity);
    }

    public CollidableDescription(TypedIndex shape, float maximumSpeculativeMargin) {
        this(shape, 0, maximumSpeculativeMargin, ContinuousDetection.DISCRETE);
    }

    public CollidableDescription(TypedIndex shape, float minimumSpeculativeMargin, float maximumSpeculativeMargin) {
        this(shape, minimumSpeculativeMargin, maximumSpeculativeMargin, ContinuousDetection.DISCRETE);
    }

    public CollidableDescription(TypedIndex shape, ContinuousDetection continuity) {
        this(shape, 0, Float.MAX_VALUE, continuity);
    }
}
