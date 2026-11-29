package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Vector3;

import java.util.function.BiFunction;

/** Triangle sets for mesh tests. Triangles face along cross(ac, ab), bepu's solid side. */
final class TestMeshes {
    private TestMeshes() {
    }

    /** A cells x cells grid centered on the origin in the xz plane, facing +y, with heights from (x, z). */
    static Triangle[] grid(int cells, float cellSize, BiFunction<Float, Float, Float> height) {
        Triangle[] triangles = new Triangle[cells * cells * 2];
        float half = cells * cellSize * 0.5f;
        int t = 0;
        for (int i = 0; i < cells; ++i) {
            for (int j = 0; j < cells; ++j) {
                Vector3 p00 = point(i, j, cellSize, half, height), p10 = point(i + 1, j, cellSize, half, height);
                Vector3 p01 = point(i, j + 1, cellSize, half, height), p11 = point(i + 1, j + 1, cellSize, half, height);
                // cross(c - a, b - a) is +y for (p00, p10, p01) and (p10, p11, p01).
                triangles[t++] = new Triangle(p00, p10, p01);
                triangles[t++] = new Triangle(p10, p11, p01);
            }
        }
        return triangles;
    }

    static Triangle[] flatGrid(int cells, float cellSize) {
        return grid(cells, cellSize, (x, z) -> 0f);
    }

    private static Vector3 point(int i, int j, float cellSize, float half, BiFunction<Float, Float, Float> height) {
        float x = i * cellSize - half, z = j * cellSize - half;
        return new Vector3(x, height.apply(x, z), z);
    }

    /** A closed box surface with the given half extents centered at {@code center}, facing outward. */
    static Triangle[] box(float hx, float hy, float hz, Vector3 center) {
        Triangle[] triangles = new Triangle[12];
        int t = 0;
        // Each face as four corners counterclockwise seen from outside: cross(p1 - p0, p2 - p0) points outward.
        float[][][] faces = {
                {{1, -1, -1}, {1, 1, -1}, {1, 1, 1}, {1, -1, 1}},
                {{-1, -1, -1}, {-1, -1, 1}, {-1, 1, 1}, {-1, 1, -1}},
                {{-1, 1, -1}, {-1, 1, 1}, {1, 1, 1}, {1, 1, -1}},
                {{-1, -1, -1}, {1, -1, -1}, {1, -1, 1}, {-1, -1, 1}},
                {{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1}},
                {{-1, -1, -1}, {-1, 1, -1}, {1, 1, -1}, {1, -1, -1}},
        };
        for (float[][] face : faces) {
            Vector3[] p = new Vector3[4];
            for (int k = 0; k < 4; ++k)
                p[k] = new Vector3(face[k][0] * hx + center.x, face[k][1] * hy + center.y, face[k][2] * hz + center.z);
            // The solid side of (a, b, c) is cross(c - a, b - a), so b and c swap relative to the outward winding.
            triangles[t++] = new Triangle(p[0], p[2], p[1]);
            triangles[t++] = new Triangle(p[0], p[3], p[2]);
        }
        return triangles;
    }
}
