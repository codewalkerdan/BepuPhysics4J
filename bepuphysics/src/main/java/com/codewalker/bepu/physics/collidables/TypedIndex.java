package com.codewalker.bepu.physics.collidables;

/**
 * Shape reference: type id in the upper 8 bits (offset by one so that 0 means "no shape"), index in the lower 24 bits.
 * Port of BepuPhysics.Collidables.TypedIndex (bepu packs type in the top 7 bits and uses the top bit as "exists";
 * the Java version reserves the value 0 for "does not exist" instead).
 */
public record TypedIndex(int packed) {
    public static final TypedIndex NONE = new TypedIndex(0);

    public static TypedIndex of(int type, int index) {
        return new TypedIndex(((type + 1) << 24) | index);
    }

    public int type() {
        return (packed >>> 24) - 1;
    }

    public int index() {
        return packed & 0xFFFFFF;
    }

    public boolean exists() {
        return packed != 0;
    }

    @Override
    public String toString() {
        return exists() ? "<" + type() + ", " + index() + ">" : "<none>";
    }
}
