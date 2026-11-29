package com.codewalker.bepu.physics;

/** Describes how a body should go to sleep. Port of BepuPhysics.BodyActivityDescription. */
public record BodyActivityDescription(float sleepThreshold, int minimumTimestepCountUnderThreshold) {
    public BodyActivityDescription(float sleepThreshold) {
        this(sleepThreshold, 32);
    }

    /** Default used by bepu's implicit conversion from float: threshold 0.01 and 32 timesteps. */
    public static BodyActivityDescription defaults() {
        return new BodyActivityDescription(0.01f, 32);
    }
}
