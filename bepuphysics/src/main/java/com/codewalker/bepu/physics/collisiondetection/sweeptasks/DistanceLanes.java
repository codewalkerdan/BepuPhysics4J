package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * The samples of one sweep iteration, in the layout of bepu's {@code Vector<float>} wide types. Bepu's sweep root finder
 * samples {@code Vector<float>.Count} times per iteration, which is 8 on x64 with AVX2; the port uses that width so the
 * root finder converges through the same samples (and GJK, whose lanes interact, behaves identically).
 */
public final class DistanceLanes {
    public static final int COUNT = 8;

    /** Inputs: offset from A to B and the orientations of A and B at each sample. */
    public final Vector3[] offsetB = vectors();
    public final Quaternion[] orientationA = quaternions(), orientationB = quaternions();
    /** Outputs: whether the shapes intersect, their distance, the closest point on A (relative to A) and the normal from B to A. */
    public final boolean[] intersected = new boolean[COUNT];
    public final float[] distance = new float[COUNT];
    public final Vector3[] closestA = vectors(), normal = vectors();

    static Vector3[] vectors() {
        Vector3[] v = new Vector3[COUNT];
        for (int i = 0; i < COUNT; ++i)
            v[i] = new Vector3();
        return v;
    }

    static Quaternion[] quaternions() {
        Quaternion[] q = new Quaternion[COUNT];
        for (int i = 0; i < COUNT; ++i)
            q[i] = new Quaternion();
        return q;
    }
}
