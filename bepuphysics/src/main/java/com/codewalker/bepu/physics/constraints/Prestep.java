package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Helpers for reading and writing structured values in the flat {@code float[]} prestep storage of a type batch. */
public final class Prestep {
    private Prestep() {
    }

    public static int put(float[] p, int o, Vector3 v) {
        p[o] = v.x;
        p[o + 1] = v.y;
        p[o + 2] = v.z;
        return o + 3;
    }

    public static Vector3 get(float[] p, int o, Vector3 result) {
        return result.set(p[o], p[o + 1], p[o + 2]);
    }

    public static int put(float[] p, int o, Quaternion q) {
        p[o] = q.x;
        p[o + 1] = q.y;
        p[o + 2] = q.z;
        p[o + 3] = q.w;
        return o + 4;
    }

    public static Quaternion get(float[] p, int o, Quaternion result) {
        return result.set(p[o], p[o + 1], p[o + 2], p[o + 3]);
    }

    /** 2 floats: angular frequency, twice damping ratio. */
    public static int put(float[] p, int o, SpringSettings s) {
        p[o] = s.angularFrequency;
        p[o + 1] = s.twiceDampingRatio;
        return o + 2;
    }

    public static SpringSettings get(float[] p, int o, SpringSettings result) {
        result.angularFrequency = p[o];
        result.twiceDampingRatio = p[o + 1];
        return result;
    }

    /** 3 floats: maximum speed, base speed, maximum force. */
    public static int put(float[] p, int o, ServoSettings s) {
        p[o] = s.maximumSpeed;
        p[o + 1] = s.baseSpeed;
        p[o + 2] = s.maximumForce;
        return o + 3;
    }

    public static ServoSettings get(float[] p, int o, ServoSettings result) {
        result.maximumSpeed = p[o];
        result.baseSpeed = p[o + 1];
        result.maximumForce = p[o + 2];
        return result;
    }

    /** 2 floats: maximum force, damping. */
    public static int put(float[] p, int o, MotorSettings s) {
        p[o] = s.maximumForce;
        p[o + 1] = s.damping;
        return o + 2;
    }

    public static MotorSettings get(float[] p, int o, MotorSettings result) {
        result.maximumForce = p[o];
        result.damping = p[o + 1];
        return result;
    }

    static void checkType(TypeBatch batch, int expectedTypeId) {
        if (batch.typeId != expectedTypeId)
            throw new IllegalArgumentException("Type batch " + batch.typeId + " does not match description type " + expectedTypeId);
    }
}
