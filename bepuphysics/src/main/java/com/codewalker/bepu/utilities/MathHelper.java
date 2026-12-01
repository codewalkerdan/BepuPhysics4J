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

    // Bepu's MathHelper.Sin/Cos/Acos are rational approximations shared by its scalar and SIMD paths (pose integration,
    // hinge and twist constraints). They are ported exactly so integrated orientations match bepu's bit for bit.

    private static final float BEPU_PI_OVER_2 = 1.570796326794896619f;
    private static final float BEPU_PI_3_OVER_2 = 3 * BEPU_PI_OVER_2;
    private static final float INVERSE_TWO_PI = (float) (0.5 / Math.PI);

    /**
     * Port of bepu's MathHelper.Cos: a rational approximation (maximum error a little below 8e-7 over [-2 pi, 2 pi]).
     */
    public static float cos(float x) {
        float periodCount = x * INVERSE_TWO_PI;
        float periodFraction = periodCount - (float) Math.floor(periodCount);
        float periodX = periodFraction * TWO_PI;
        float y = periodX > BEPU_PI_3_OVER_2 ? TWO_PI - periodX : periodX > PI ? periodX - PI : periodX > BEPU_PI_OVER_2 ? PI - periodX : periodX;
        float numerator = ((((-0.003436308368583229f * y + 0.021317031205957775f) * y + 0.06955843390178032f) * y - 0.4578088075324152f) * y - 0.15082367674208508f) * y + 1f;
        float denominator = ((((-0.00007650398834677185f * y + 0.0007451378206294365f) * y - 0.00585321045829395f) * y + 0.04219116713777847f) * y - 0.15082367538305258f) * y + 1f;
        float result = numerator / denominator;
        return periodX > BEPU_PI_OVER_2 && periodX < BEPU_PI_3_OVER_2 ? -result : result;
    }

    /**
     * Port of bepu's MathHelper.Sin: a rational approximation (maximum error a little below 5e-7 over [-2 pi, 2 pi]).
     */
    public static float sin(float x) {
        float periodCount = x * INVERSE_TWO_PI;
        float periodFraction = periodCount - (float) Math.floor(periodCount);
        float periodX = periodFraction * TWO_PI;
        float y = periodX > BEPU_PI_3_OVER_2 ? TWO_PI - periodX : periodX > PI ? periodX - PI : periodX > BEPU_PI_OVER_2 ? PI - periodX : periodX;
        float numerator = ((((0.0040507708755727605f * y - 0.006685815219853882f) * y - 0.13993701695343166f) * y + 0.06174562337697123f) * y + 1.00000000151466040f) * y;
        float denominator = ((((0.00009018370615921334f * y + 0.0001700784176413186f) * y + 0.003606014457152456f) * y + 0.02672943625500751f) * y + 0.061745651499203795f) * y + 1f;
        float result = numerator / denominator;
        return periodX > PI ? -result : result;
    }

    /**
     * Port of bepu's MathHelper.Acos: a rational approximation (maximum error below 5.17e-7). Inputs outside [-1, 1] are
     * clamped.
     */
    public static float acos(float x) {
        boolean negativeInput = x < 0;
        x = Math.min(1f, Math.abs(x));
        float numerator = (float) Math.sqrt(1f - x) * (62.95741097600742f + x * (69.6550664543659f + x * (17.54512349463405f + x * 0.6022076120669532f)));
        float denominator = 40.07993264439811f + x * (49.81949855726789f + x * (15.703851745284796f + x));
        float result = numerator / denominator;
        return negativeInput ? PI - result : result;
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
