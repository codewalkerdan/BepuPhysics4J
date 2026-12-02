package com.codewalker.bepu.physics;

/** Unique identifier of a body. Port of BepuPhysics.BodyHandle. */
public record BodyHandle(int value) {
    private static BodyHandle[] cache = new BodyHandle[0];

    /** Returns a shared handle for the value (equal to {@code new BodyHandle(value)}); see CollidableReference.of. */
    public static BodyHandle of(int value) {
        BodyHandle[] c = cache;
        if (value >= 0 && value < c.length) {
            BodyHandle cached = c[value];
            if (cached != null)
                return cached;
        }
        BodyHandle handle = new BodyHandle(value);
        if (value >= 0 && value < 1 << 24)
            store(value, handle);
        return handle;
    }

    private static synchronized void store(int value, BodyHandle handle) {
        BodyHandle[] c = cache;
        if (value >= c.length)
            cache = c = java.util.Arrays.copyOf(c, Math.max(64, Math.max(value + 1, c.length * 2)));
        c[value] = handle;
    }
    @Override
    public String toString() {
        return Integer.toString(value);
    }
}
