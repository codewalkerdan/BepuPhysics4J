package com.codewalker.bepu.utilities;

/** Port of BepuUtilities.MathHelper (scalar portions). */
public final class MathHelper {
    private MathHelper() {
    }

    public static final float PI = (float) Math.PI;
    public static final float TWO_PI = (float) (Math.PI * 2);
    public static final float PI_OVER_TWO = (float) (Math.PI / 2);
    public static final float PI_OVER_FOUR = (float) (Math.PI / 4);

    public static float clamp(float value, float min, float max) {
        if (value < min) return min;
        if (value > max) return max;
        return value;
    }

    public static int clamp(int value, int min, int max) {
        if (value < min) return min;
        if (value > max) return max;
        return value;
    }

    public static float toRadians(float degrees) {
        return degrees * (PI / 180f);
    }

    public static float toDegrees(float radians) {
        return radians * (180f / PI);
    }

    /** Returns -1 if the value is negative and 1 otherwise. */
    public static float binarySign(float x) {
        return x < 0 ? -1 : 1;
    }

    public static float sin(float x) {
        return (float) Math.sin(x);
    }

    public static float cos(float x) {
        return (float) Math.cos(x);
    }

    /** Acos that clamps the input to [-1, 1] to avoid NaNs from numerical drift. */
    public static float acos(float x) {
        return (float) Math.acos(clamp(x, -1, 1));
    }

    public static float sqrt(float x) {
        return (float) Math.sqrt(x);
    }

    /** Computes the signed difference b - a wrapped into [-pi, pi]. */
    public static float getSignedAngleDifference(float a, float b) {
        float half = b - a;
        float x = half / TWO_PI;
        float wrapped = (x - (float) Math.floor(x + 0.5f)) * TWO_PI;
        return wrapped;
    }

    /** Smallest power of 2 greater than or equal to i (i must be positive). */
    public static int getContainingPowerOf2(int i) {
        if (i <= 1) return 1;
        return Integer.highestOneBit(i - 1) << 1;
    }

    /** Exponent of the smallest power of 2 greater than or equal to i. */
    public static int getContainingPowerOf2Exponent(int i) {
        if (i <= 1) return 0;
        return 32 - Integer.numberOfLeadingZeros(i - 1);
    }
}
