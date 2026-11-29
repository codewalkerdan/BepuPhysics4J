package com.codewalker.bepu.demos;

import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Flat shaded triangle soup for a convex hull, shared by the viewers: each face is fan triangulated and every vertex
 * carries its face's normal. Triangles wind counterclockwise seen from outside.
 */
public final class HullMesh {
    /** x, y, z per vertex, three vertices per triangle. */
    public final float[] positions;
    /** Face normal per vertex, same layout as {@link #positions}. */
    public final float[] normals;

    public HullMesh(ConvexHull hull) {
        int triangleCount = 0;
        for (int f = 0; f < hull.faceCount(); ++f)
            triangleCount += hull.faceVertexCount(f) - 2;
        positions = new float[triangleCount * 9];
        normals = new float[triangleCount * 9];
        int offset = 0;
        for (int f = 0; f < hull.faceCount(); ++f) {
            Vector3 normal = hull.boundingPlaneNormals[f];
            Vector3 a = hull.points[hull.faceVertex(f, 0)];
            for (int i = 2; i < hull.faceVertexCount(f); ++i) {
                Vector3 b = hull.points[hull.faceVertex(f, i - 1)];
                Vector3 c = hull.points[hull.faceVertex(f, i)];
                for (Vector3 v : new Vector3[]{a, b, c}) {
                    positions[offset] = v.x;
                    positions[offset + 1] = v.y;
                    positions[offset + 2] = v.z;
                    normals[offset] = normal.x;
                    normals[offset + 1] = normal.y;
                    normals[offset + 2] = normal.z;
                    offset += 3;
                }
            }
        }
    }

    public int vertexCount() {
        return positions.length / 3;
    }
}
