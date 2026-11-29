package com.codewalker.bepu.utilities;

/** Mutable 2 component vector mirroring {@code System.Numerics.Vector2}. */
public final class Vector2 {
    public float x, y;

    public Vector2() {
    }

    public Vector2(float x, float y) {
        this.x = x;
        this.y = y;
    }

    public Vector2 set(float x, float y) {
        this.x = x;
        this.y = y;
        return this;
    }

    public Vector2 set(Vector2 v) {
        return set(v.x, v.y);
    }

    public Vector2 add(Vector2 a, Vector2 b) {
        return set(a.x + b.x, a.y + b.y);
    }

    public Vector2 sub(Vector2 a, Vector2 b) {
        return set(a.x - b.x, a.y - b.y);
    }

    public Vector2 scale(float s) {
        return set(x * s, y * s);
    }

    public float lengthSquared() {
        return x * x + y * y;
    }

    public float length() {
        return (float) Math.sqrt(x * x + y * y);
    }

    public static float dot(Vector2 a, Vector2 b) {
        return a.x * b.x + a.y * b.y;
    }

    @Override
    public String toString() {
        return "<" + x + ", " + y + ">";
    }
}
