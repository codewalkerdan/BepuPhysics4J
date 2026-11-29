package com.codewalker.bepu.physics;

/** Unique identifier of a constraint. Port of BepuPhysics.ConstraintHandle. */
public record ConstraintHandle(int value) {
    @Override
    public String toString() {
        return Integer.toString(value);
    }
}
