package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.utilities.Vector3;

/** Port of BepuPhysics.Helpers (scalar parts). */
public final class Helpers {
    private Helpers() {
    }

    /** Builds two tangents perpendicular to the unit length normal. Matches bepu's branchless construction exactly. */
    public static void buildOrthonormalBasis(Vector3 normal, Vector3 t1, Vector3 t2) {
        float sign = normal.z < 0 ? -1f : 1f;
        float scale = -1f / (sign + normal.z);
        float t1x = normal.x * normal.y * scale;
        t1.set(t1x, sign + normal.y * normal.y * scale, -normal.y);
        t2.set(1f + sign * normal.x * normal.x * scale, sign * t1x, -sign * normal.x);
    }

    /** Finds any unit vector perpendicular to the input (port of Helpers.FindPerpendicular). */
    public static void findPerpendicular(Vector3 normal, Vector3 perpendicular) {
        float sign = normal.z < 0 ? -1f : 1f;
        float scale = -1f / (sign + normal.z);
        perpendicular.set(normal.x * normal.y * scale, sign + normal.y * normal.y * scale, -normal.y);
    }
}
