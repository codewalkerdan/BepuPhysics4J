package com.codewalker.bepu.physics;

/** Runtime sleep state of a body. Port of BepuPhysics.BodyActivity. */
public final class BodyActivity {
    /** Threshold of squared velocity under which the body is allowed to go to sleep. */
    public float sleepThreshold;
    /** Number of time steps the body must be under the threshold before going to sleep (0-255). */
    public int minimumTimestepsUnderThreshold;
    public int timestepsUnderThresholdCount;
    public boolean sleepCandidate;

    public BodyActivity set(BodyActivity other) {
        sleepThreshold = other.sleepThreshold;
        minimumTimestepsUnderThreshold = other.minimumTimestepsUnderThreshold;
        timestepsUnderThresholdCount = other.timestepsUnderThresholdCount;
        sleepCandidate = other.sleepCandidate;
        return this;
    }
}
