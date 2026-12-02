package com.codewalker.bepu.demos;

import com.codewalker.bepu.utilities.Vector3;

/** Receives debug lines a scene wants drawn (ray casts, sweeps, contacts and so on). */
@FunctionalInterface
public interface LineSink {
    /** Draws a line from a to b; the vectors are only valid during the call. */
    void line(Vector3 a, Vector3 b, int colorRgb);

    /** Draws a small three axis cross centered on the point. */
    default void cross(Vector3 point, float halfSize, int colorRgb) {
        Vector3 a = new Vector3(), b = new Vector3();
        line(a.set(point).add(-halfSize, 0, 0), b.set(point).add(halfSize, 0, 0), colorRgb);
        line(a.set(point).add(0, -halfSize, 0), b.set(point).add(0, halfSize, 0), colorRgb);
        line(a.set(point).add(0, 0, -halfSize), b.set(point).add(0, 0, halfSize), colorRgb);
    }

    /** Draws the twelve edges of an axis aligned box. */
    default void box(Vector3 min, Vector3 max, int colorRgb) {
        Vector3 a = new Vector3(), b = new Vector3();
        for (int i = 0; i < 4; ++i) {
            float y = (i & 1) == 0 ? min.y : max.y, z = (i & 2) == 0 ? min.z : max.z;
            line(a.set(min.x, y, z), b.set(max.x, y, z), colorRgb);
            float x = (i & 1) == 0 ? min.x : max.x;
            line(a.set(x, min.y, z), b.set(x, max.y, z), colorRgb);
            y = (i & 2) == 0 ? min.y : max.y;
            line(a.set(x, y, min.z), b.set(x, y, max.z), colorRgb);
        }
    }
}
