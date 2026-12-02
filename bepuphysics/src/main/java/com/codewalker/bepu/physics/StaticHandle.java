package com.codewalker.bepu.physics;

/** Unique identifier of a static. Port of BepuPhysics.StaticHandle. */
public record StaticHandle(int value) {
    private static StaticHandle[] cache = new StaticHandle[0];

    /** Returns a shared handle for the value (equal to {@code new StaticHandle(value)}); see CollidableReference.of. */
    public static StaticHandle of(int value) {
        StaticHandle[] c = cache;
        if (value >= 0 && value < c.length) {
            StaticHandle cached = c[value];
            if (cached != null)
                return cached;
        }
        StaticHandle handle = new StaticHandle(value);
        if (value >= 0 && value < 1 << 24)
            store(value, handle);
        return handle;
    }

    private static synchronized void store(int value, StaticHandle handle) {
        StaticHandle[] c = cache;
        if (value >= c.length)
            cache = c = java.util.Arrays.copyOf(c, Math.max(64, Math.max(value + 1, c.length * 2)));
        c[value] = handle;
    }
    @Override
    public String toString() {
        return Integer.toString(value);
    }
}
