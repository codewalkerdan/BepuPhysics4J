package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.utilities.Vector3;

/**
 * Output of a sweep test: the impact interval [t0, t1] (t0 is a conservative time of no contact, t1 a time of
 * intersection), and the hit location (relative to A's position at time zero) and normal (from B to A).
 */
public final class SweepResult {
    public float t0, t1;
    public final Vector3 hitLocation = new Vector3();
    public final Vector3 hitNormal = new Vector3();

    public SweepResult set(SweepResult other) {
        t0 = other.t0;
        t1 = other.t1;
        hitLocation.set(other.hitLocation);
        hitNormal.set(other.hitNormal);
        return this;
    }

    @Override
    public String toString() {
        return "SweepResult(t0=" + t0 + ", t1=" + t1 + ", location=" + hitLocation + ", normal=" + hitNormal + ")";
    }
}
