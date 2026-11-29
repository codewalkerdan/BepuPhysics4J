package com.codewalker.bepu.physics;

/** Unique identifier of a body. Port of BepuPhysics.BodyHandle. */
public record BodyHandle(int value) {
    @Override
    public String toString() {
        return Integer.toString(value);
    }
}
