package com.codewalker.bepu.utilities.collections;

/** Manages a pool of integer identifiers. Port of BepuUtilities.Memory.IdPool. */
public final class IdPool {
    private int nextIndex;
    private final IntList availableIds;

    public IdPool() {
        this(16);
    }

    public IdPool(int initialCapacity) {
        availableIds = new IntList(initialCapacity);
    }

    /** Highest id ever claimed (exclusive upper bound on outstanding ids). */
    public int getHighestPossiblyClaimedId() {
        return nextIndex - 1;
    }

    public int getAvailableIdCount() {
        return availableIds.count;
    }

    public int take() {
        if (availableIds.count > 0)
            return availableIds.pop();
        return nextIndex++;
    }

    public void returnId(int id) {
        availableIds.add(id);
    }

    public void clear() {
        nextIndex = 0;
        availableIds.clear();
    }
}
