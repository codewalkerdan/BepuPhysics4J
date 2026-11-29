package com.codewalker.bepu.physics.collidables;

/** Port of BepuPhysics.Collidables.CollidableMobility. */
public enum CollidableMobility {
    DYNAMIC,
    KINEMATIC,
    STATIC;

    private static final CollidableMobility[] VALUES = values();

    public static CollidableMobility fromOrdinal(int ordinal) {
        return VALUES[ordinal];
    }
}
