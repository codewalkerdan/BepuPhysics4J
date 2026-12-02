package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.utilities.collections.LongIntMap;

import java.util.Arrays;

/**
 * Persistent per pair data: the contact constraint handle (or -1) and the feature ids of the contacts that produced
 * it, used to redistribute accumulated impulses across frames. Port of the essential parts of BepuPhysics PairCache.
 * Entries are indexed by the dense index of a {@link LongIntMap} keyed by the packed collidable pair.
 */
public final class PairCache {
    final LongIntMap mapping = new LongIntMap(256);
    int[] featureIds = new int[256 * 4];
    int[] featureCounts = new int[256];
    int[] freshness = new int[256];
    /** The pair's record, created once when the pair enters the cache, so callbacks don't get a new one every frame. */
    CollidablePair[] pairs = new CollidablePair[256];

    public int count() {
        return mapping.count;
    }

    public int indexOf(long pairKey) {
        return mapping.indexOf(pairKey);
    }

    public long getPairKey(int index) {
        return mapping.keys[index];
    }

    public int getConstraintHandle(int index) {
        return mapping.values[index];
    }

    void setConstraintHandle(int index, int handle) {
        mapping.values[index] = handle;
    }

    private void ensureCapacity(int capacity) {
        if (capacity > featureCounts.length) {
            int n = Math.max(capacity, featureCounts.length * 2);
            featureIds = Arrays.copyOf(featureIds, n * 4);
            featureCounts = Arrays.copyOf(featureCounts, n);
            freshness = Arrays.copyOf(freshness, n);
            pairs = Arrays.copyOf(pairs, n);
        }
    }

    int add(long pairKey, int constraintHandle) {
        int index = mapping.put(pairKey, constraintHandle);
        ensureCapacity(index + 1);
        featureCounts[index] = 0;
        pairs[index] = CollidablePair.fromPacked(pairKey);
        return index;
    }

    void removeAt(int index) {
        int last = mapping.count - 1;
        mapping.fastRemoveAt(index);
        if (index < last) {
            System.arraycopy(featureIds, last * 4, featureIds, index * 4, 4);
            featureCounts[index] = featureCounts[last];
            freshness[index] = freshness[last];
            pairs[index] = pairs[last];
        }
        pairs[last] = null;
    }

    public void clear() {
        Arrays.fill(pairs, 0, mapping.count, null);
        mapping.clear();
    }
}
