package com.codewalker.bepu.physics;

/** Unique identifier of a static. Port of BepuPhysics.StaticHandle. */
public record StaticHandle(int value) {
    @Override
    public String toString() {
        return Integer.toString(value);
    }
}
