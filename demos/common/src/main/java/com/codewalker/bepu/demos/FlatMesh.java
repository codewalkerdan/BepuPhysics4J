package com.codewalker.bepu.demos;

import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Flat shaded triangle soup shared by the viewers for shapes made of polygons: convex hulls (each face fan
 * triangulated), meshes and triangles. Every vertex carries its face's normal, and triangles wind counterclockwise
 * seen from the side the normal points to (the outside of hulls, the solid side of bepu triangles).
 */
public final class FlatMesh {
    /** x, y, z per vertex, three vertices per triangle. */
    public final float[] positions;
    /** Face normal per vertex, same layout as {@link #positions}. */
    public final float[] normals;
    private int offset;

    private FlatMesh(int triangleCount) {
        positions = new float[triangleCount * 9];
        normals = new float[triangleCount * 9];
    }

    /** Whether {@link #of(IShape)} handles the shape. */
    public static boolean supports(IShape shape) {
        return shape instanceof ConvexHull || shape instanceof Mesh || shape instanceof Triangle;
    }

    /**
     * An object identifying the shape's geometry, for caching built meshes: copies of a hull share their points, and
     * meshes their triangles.
     */
    public static Object cacheKey(IShape shape) {
        if (shape instanceof ConvexHull hull)
            return hull.points;
        if (shape instanceof Mesh mesh)
            return mesh.triangles;
        return shape;
    }

    public static FlatMesh of(IShape shape) {
        if (shape instanceof ConvexHull hull)
            return of(hull);
        if (shape instanceof Mesh mesh)
            return of(mesh);
        if (shape instanceof Triangle triangle)
            return of(triangle);
        throw new IllegalArgumentException("No flat mesh for " + shape.getClass().getSimpleName());
    }

    public static FlatMesh of(ConvexHull hull) {
        int triangleCount = 0;
        for (int f = 0; f < hull.faceCount(); ++f)
            triangleCount += hull.faceVertexCount(f) - 2;
        FlatMesh result = new FlatMesh(triangleCount);
        for (int f = 0; f < hull.faceCount(); ++f) {
            Vector3 normal = hull.boundingPlaneNormals[f];
            Vector3 a = hull.points[hull.faceVertex(f, 0)];
            for (int i = 2; i < hull.faceVertexCount(f); ++i)
                result.add(a, hull.points[hull.faceVertex(f, i - 1)], hull.points[hull.faceVertex(f, i)], normal);
        }
        return result;
    }

    /** The mesh's triangles with its scale applied. */
    public static FlatMesh of(Mesh mesh) {
        FlatMesh result = new FlatMesh(mesh.triangles.length);
        Triangle scaled = new Triangle();
        for (int i = 0; i < mesh.triangles.length; ++i)
            result.addSolidSide(mesh.getLocalChild(i, scaled));
        return result;
    }

    /** A lone triangle is drawn from both sides (its back is see-through for collisions, but should still be visible). */
    public static FlatMesh of(Triangle triangle) {
        FlatMesh result = new FlatMesh(2);
        result.addSolidSide(triangle);
        Vector3 normal = solidNormal(triangle).negate();
        result.add(triangle.a, triangle.b, triangle.c, normal);
        return result;
    }

    private static Vector3 solidNormal(Triangle t) {
        // Bepu's solid side faces along cross(ac, ab).
        return new Vector3().cross(new Vector3().sub(t.c, t.a), new Vector3().sub(t.b, t.a)).normalize();
    }

    private void addSolidSide(Triangle t) {
        // (a, c, b) winds counterclockwise around cross(c - a, b - a).
        add(t.a, t.c, t.b, solidNormal(t));
    }

    private void add(Vector3 a, Vector3 b, Vector3 c, Vector3 normal) {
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

    public int vertexCount() {
        return positions.length / 3;
    }
}
