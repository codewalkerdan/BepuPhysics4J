package com.codewalker.bepu.physics;

/** Location of a body in memory: set index (0 = active, >0 = sleeping islands) and index within the set. */
public final class BodyMemoryLocation {
    public int setIndex;
    public int index;

    public BodyMemoryLocation() {
        setIndex = -1;
        index = -1;
    }
}
