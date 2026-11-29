package com.codewalker.bepu.utilities.collections;

import java.util.Arrays;

/**
 * Open addressing hash map from long keys to int values, with dense key/value storage so entries can be iterated by index.
 * Fills the role of BepuUtilities' {@code QuickDictionary<TKey, TValue>} for packed keys.
 * Removal moves the last entry into the removed slot (like QuickDictionary.FastRemove).
 */
public final class LongIntMap {
    public long[] keys;
    public int[] values;
    public int count;
    // Table maps hash slot -> (dense index + 1); 0 means empty.
    private int[] table;
    private int tableMask;

    public LongIntMap() {
        this(16);
    }

    public LongIntMap(int initialCapacity) {
        int capacity = Math.max(4, initialCapacity);
        keys = new long[capacity];
        values = new int[capacity];
        int tableSize = Integer.highestOneBit(capacity * 2 - 1) << 1;
        table = new int[tableSize];
        tableMask = tableSize - 1;
    }

    private static int hash(long key) {
        long h = key * 0x9E3779B97F4A7C15L;
        return (int) (h ^ (h >>> 32));
    }

    /** Returns the dense index of the key, or -1 if absent. */
    public int indexOf(long key) {
        int slot = hash(key) & tableMask;
        while (true) {
            int entry = table[slot];
            if (entry == 0)
                return -1;
            if (keys[entry - 1] == key)
                return entry - 1;
            slot = (slot + 1) & tableMask;
        }
    }

    public boolean containsKey(long key) {
        return indexOf(key) >= 0;
    }

    /** Returns the value for the key, or defaultValue if absent. */
    public int get(long key, int defaultValue) {
        int index = indexOf(key);
        return index >= 0 ? values[index] : defaultValue;
    }

    /** Adds or replaces. Returns the dense index of the entry. */
    public int put(long key, int value) {
        int slot = hash(key) & tableMask;
        while (true) {
            int entry = table[slot];
            if (entry == 0)
                break;
            if (keys[entry - 1] == key) {
                values[entry - 1] = value;
                return entry - 1;
            }
            slot = (slot + 1) & tableMask;
        }
        if (count == keys.length) {
            grow();
            return put(key, value);
        }
        keys[count] = key;
        values[count] = value;
        table[slot] = count + 1;
        return count++;
    }

    private void grow() {
        int newCapacity = keys.length * 2;
        keys = Arrays.copyOf(keys, newCapacity);
        values = Arrays.copyOf(values, newCapacity);
        rebuildTable(Integer.highestOneBit(newCapacity * 2 - 1) << 1);
    }

    private void rebuildTable(int tableSize) {
        table = new int[tableSize];
        tableMask = tableSize - 1;
        for (int i = 0; i < count; ++i) {
            int slot = hash(keys[i]) & tableMask;
            while (table[slot] != 0)
                slot = (slot + 1) & tableMask;
            table[slot] = i + 1;
        }
    }

    private int findSlotOfDenseIndex(long key, int denseIndex) {
        int slot = hash(key) & tableMask;
        while (table[slot] != denseIndex + 1)
            slot = (slot + 1) & tableMask;
        return slot;
    }

    /** Removes the entry at the dense index, moving the last entry into its place. */
    public void fastRemoveAt(int denseIndex) {
        int slot = findSlotOfDenseIndex(keys[denseIndex], denseIndex);
        // Backward shift deletion for linear probing.
        table[slot] = 0;
        int next = (slot + 1) & tableMask;
        while (table[next] != 0) {
            int entry = table[next];
            int ideal = hash(keys[entry - 1]) & tableMask;
            // Determine whether 'ideal' lies cyclically in (slot, next]; if not, move entry into slot.
            boolean inRange = slot <= next ? (ideal > slot && ideal <= next) : (ideal > slot || ideal <= next);
            if (!inRange) {
                table[slot] = entry;
                table[next] = 0;
                slot = next;
            }
            next = (next + 1) & tableMask;
        }
        int last = count - 1;
        if (denseIndex < last) {
            int lastSlot = findSlotOfDenseIndex(keys[last], last);
            keys[denseIndex] = keys[last];
            values[denseIndex] = values[last];
            table[lastSlot] = denseIndex + 1;
        }
        count = last;
    }

    public boolean remove(long key) {
        int index = indexOf(key);
        if (index < 0)
            return false;
        fastRemoveAt(index);
        return true;
    }

    public void clear() {
        Arrays.fill(table, 0);
        count = 0;
    }
}
