package com.codewalker.bepu.utilities.collections;

import java.util.Arrays;

/**
 * Growable list of object references. Java counterpart of BepuUtilities' {@code QuickList<T>}.
 * Unlike the C# version this stores references, not values; callers are responsible for copying when value semantics matter.
 */
public final class QuickList<T> {
    public Object[] span;
    public int count;

    public QuickList() {
        this(16);
    }

    public QuickList(int initialCapacity) {
        span = new Object[Math.max(1, initialCapacity)];
    }

    @SuppressWarnings("unchecked")
    public T get(int index) {
        return (T) span[index];
    }

    public void set(int index, T value) {
        span[index] = value;
    }

    public void add(T value) {
        if (count == span.length)
            span = Arrays.copyOf(span, span.length * 2);
        span[count++] = value;
    }

    public void ensureCapacity(int capacity) {
        if (span.length < capacity)
            span = Arrays.copyOf(span, Math.max(capacity, span.length * 2));
    }

    public void fastRemoveAt(int index) {
        --count;
        if (index < count)
            span[index] = span[count];
        span[count] = null;
    }

    public void removeAt(int index) {
        --count;
        if (index < count)
            System.arraycopy(span, index + 1, span, index, count - index);
        span[count] = null;
    }

    public int indexOf(T value) {
        for (int i = 0; i < count; ++i)
            if (span[i] == value)
                return i;
        return -1;
    }

    public void clear() {
        Arrays.fill(span, 0, count, null);
        count = 0;
    }
}
