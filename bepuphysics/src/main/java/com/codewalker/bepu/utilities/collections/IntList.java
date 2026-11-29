package com.codewalker.bepu.utilities.collections;

import java.util.Arrays;

/** Growable list of primitive ints. Java counterpart of {@code QuickList<int>}. */
public final class IntList {
    public int[] span;
    public int count;

    public IntList() {
        this(16);
    }

    public IntList(int initialCapacity) {
        span = new int[Math.max(1, initialCapacity)];
    }

    public void add(int value) {
        if (count == span.length)
            span = Arrays.copyOf(span, span.length * 2);
        span[count++] = value;
    }

    public int get(int index) {
        return span[index];
    }

    public void set(int index, int value) {
        span[index] = value;
    }

    public void ensureCapacity(int capacity) {
        if (span.length < capacity)
            span = Arrays.copyOf(span, Math.max(capacity, span.length * 2));
    }

    /** Removes the element at the index by moving the last element into its slot. */
    public void fastRemoveAt(int index) {
        --count;
        if (index < count)
            span[index] = span[count];
    }

    /** Removes the first occurrence of value using fastRemoveAt. Returns true if found. */
    public boolean fastRemove(int value) {
        int index = indexOf(value);
        if (index < 0)
            return false;
        fastRemoveAt(index);
        return true;
    }

    public void removeAt(int index) {
        --count;
        if (index < count)
            System.arraycopy(span, index + 1, span, index, count - index);
    }

    public int indexOf(int value) {
        for (int i = 0; i < count; ++i)
            if (span[i] == value)
                return i;
        return -1;
    }

    public boolean contains(int value) {
        return indexOf(value) >= 0;
    }

    public int pop() {
        return span[--count];
    }

    public void clear() {
        count = 0;
    }

    public int[] toArray() {
        return Arrays.copyOf(span, count);
    }
}
