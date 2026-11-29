package com.codewalker.bepu.utilities.collections;

import java.util.Arrays;

/** Bitset over non-negative integers. Port of BepuUtilities.Collections.IndexSet. */
public final class IndexSet {
    public long[] flags;

    public IndexSet() {
        this(64);
    }

    public IndexSet(int initialCapacity) {
        flags = new long[Math.max(1, (initialCapacity + 63) >>> 6)];
    }

    public boolean contains(int index) {
        int bundle = index >>> 6;
        return bundle < flags.length && (flags[bundle] & (1L << (index & 63))) != 0;
    }

    public void add(int index) {
        int bundle = index >>> 6;
        if (bundle >= flags.length)
            flags = Arrays.copyOf(flags, Math.max(bundle + 1, flags.length * 2));
        flags[bundle] |= 1L << (index & 63);
    }

    public void remove(int index) {
        int bundle = index >>> 6;
        if (bundle < flags.length)
            flags[bundle] &= ~(1L << (index & 63));
    }

    public void clear() {
        Arrays.fill(flags, 0);
    }
}
