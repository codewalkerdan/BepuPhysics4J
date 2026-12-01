package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Convex hull of a point set. Port of BepuPhysics.Collidables.ConvexHull. Bepu stores points and bounding planes in
 * SIMD bundles; here they are plain arrays (hull vertex index = array index). Points are relative to the hull's center
 * of mass. Faces are polygons wound counterclockwise when seen from outside.
 */
public final class ConvexHull implements IConvexShape {
    public static final int ID = 5;
    /** Hull vertices, relative to the center of mass. */
    public Vector3[] points;
    /** Outward unit normal of each face. */
    public Vector3[] boundingPlaneNormals;
    /** dot(normal, any point on the face) for each face. */
    public float[] boundingPlaneOffsets;
    /** Vertex indices (into {@link #points}) of all faces, concatenated. */
    public int[] faceVertexIndices;
    /** Start of each face in {@link #faceVertexIndices}. */
    public int[] faceToVertexIndicesStart;

    ConvexHull() {
    }

    /** Creates a hull around the points. The points are recentered on the hull's center of mass. */
    public ConvexHull(Vector3[] points) {
        this(points, new Vector3());
    }

    /**
     * Creates a hull around the points; {@code center} receives the hull's center of mass in the points' space, which
     * is where a body using this shape should be placed to match the input points.
     */
    public ConvexHull(Vector3[] points, Vector3 center) {
        ConvexHull hull = ConvexHullHelper.createShape(points, center);
        if (hull == null)
            throw new IllegalArgumentException("Could not create a convex hull from the point set; is it degenerate? Convex hull shapes must have volume.");
        this.points = hull.points;
        this.boundingPlaneNormals = hull.boundingPlaneNormals;
        this.boundingPlaneOffsets = hull.boundingPlaneOffsets;
        this.faceVertexIndices = hull.faceVertexIndices;
        this.faceToVertexIndicesStart = hull.faceToVertexIndicesStart;
    }

    public int faceCount() {
        return faceToVertexIndicesStart.length;
    }

    public int faceStart(int faceIndex) {
        return faceToVertexIndicesStart[faceIndex];
    }

    public int faceVertexCount(int faceIndex) {
        int end = faceIndex + 1 == faceToVertexIndicesStart.length ? faceVertexIndices.length : faceToVertexIndicesStart[faceIndex + 1];
        return end - faceToVertexIndicesStart[faceIndex];
    }

    /** Point index of the given vertex of a face. */
    public int faceVertex(int faceIndex, int vertexInFace) {
        return faceVertexIndices[faceToVertexIndicesStart[faceIndex] + vertexInFace];
    }

    @Override
    public int typeId() {
        return ID;
    }

    /** Shares the (immutable in practice) arrays, like copying the C# struct shares its buffers. */
    @Override
    public ConvexHull copy() {
        ConvexHull copy = new ConvexHull();
        copy.points = points;
        copy.boundingPlaneNormals = boundingPlaneNormals;
        copy.boundingPlaneOffsets = boundingPlaneOffsets;
        copy.faceVertexIndices = faceVertexIndices;
        copy.faceToVertexIndicesStart = faceToVertexIndicesStart;
        return copy;
    }

    @Override
    public void computeBounds(Quaternion orientation, Vector3 min, Vector3 max) {
        Matrix3x3 r = Matrix3x3.createFromQuaternion(orientation);
        min.set(Float.MAX_VALUE);
        max.set(-Float.MAX_VALUE);
        Vector3 p = new Vector3();
        for (Vector3 point : points) {
            Matrix3x3.transform(point, r, p);
            min.min(p);
            max.max(p);
        }
    }

    @Override
    public float maximumRadius() {
        float maximumRadiusSquared = 0;
        for (Vector3 point : points)
            maximumRadiusSquared = Math.max(maximumRadiusSquared, point.lengthSquared());
        return (float) Math.sqrt(maximumRadiusSquared);
    }

    /** Bepu's ConvexHullWide.GetBounds (used by the bounding box updates) reports the maximum radius here. */
    @Override
    public float maximumAngularExpansion() {
        return maximumRadius();
    }

    /** Port of ConvexHull.ComputeAngularExpansionData: maximum minus minimum vertex distance from the origin. */
    @Override
    public float computeAngularExpansion() {
        float maximumRadiusSquared = 0, minimumRadiusSquared = Float.MAX_VALUE;
        for (Vector3 point : points) {
            float candidate = point.lengthSquared();
            maximumRadiusSquared = Math.max(candidate, maximumRadiusSquared);
            minimumRadiusSquared = Math.min(candidate, minimumRadiusSquared);
        }
        return (float) Math.sqrt(maximumRadiusSquared) - (float) Math.sqrt(minimumRadiusSquared);
    }

    @Override
    public BodyInertia computeInertia(float mass) {
        // Port of MeshInertiaHelper.ComputeClosedInertia over the hull's fan triangulation (ConvexHullTriangleSource,
        // which emits (a, c, b) so the tetrahedron volumes come out positive).
        float volume = 0;
        Symmetric3x3 summed = new Symmetric3x3(), contribution = new Symmetric3x3();
        for (int face = 0; face < faceCount(); ++face) {
            int count = faceVertexCount(face);
            Vector3 a = points[faceVertex(face, 0)];
            for (int sub = 2; sub < count; ++sub) {
                Vector3 c = points[faceVertex(face, sub - 1)];
                Vector3 b = points[faceVertex(face, sub)];
                float tetrahedronVolume = ConvexHullHelper.computeTetrahedronVolume(a, b, c);
                computeTetrahedronContribution(a, b, c, tetrahedronVolume, contribution);
                Symmetric3x3.add(summed, contribution, summed);
                volume += tetrahedronVolume;
            }
        }
        Symmetric3x3 inertiaTensor = Symmetric3x3.scale(summed, mass / volume, new Symmetric3x3());
        BodyInertia inertia = new BodyInertia();
        inertia.inverseMass = 1f / mass;
        Symmetric3x3.invert(inertiaTensor, inertia.inverseInertiaTensor);
        return inertia;
    }

    /** Inertia of the tetrahedron (origin, a, b, c) with the given mass. Port of MeshInertiaHelper.ComputeTetrahedronContribution. */
    static void computeTetrahedronContribution(Vector3 a, Vector3 b, Vector3 c, float mass, Symmetric3x3 t) {
        float diagonalScaling = mass * (6f / 60f);
        t.xx = diagonalScaling * (a.y * a.y + a.z * a.z + b.y * b.y + b.z * b.z + c.y * c.y + c.z * c.z
                + b.y * c.y + b.z * c.z + a.y * (b.y + c.y) + a.z * (b.z + c.z));
        t.yy = diagonalScaling * (a.x * a.x + a.z * a.z + b.x * b.x + b.z * b.z + c.x * c.x + c.z * c.z
                + b.x * c.x + b.z * c.z + a.x * (b.x + c.x) + a.z * (b.z + c.z));
        t.zz = diagonalScaling * (a.x * a.x + a.y * a.y + b.x * b.x + b.y * b.y + c.x * c.x + c.y * c.y
                + b.x * c.x + b.y * c.y + a.x * (b.x + c.x) + a.y * (b.y + c.y));
        float offScaling = mass * (6f / 120f);
        t.yx = offScaling * (-2 * b.x * b.y - 2 * c.x * c.y - b.y * c.x - b.x * c.y - a.y * (b.x + c.x) - a.x * (2 * a.y + b.y + c.y));
        t.zx = offScaling * (-2 * b.x * b.z - 2 * c.x * c.z - b.z * c.x - b.x * c.z - a.z * (b.x + c.x) - a.x * (2 * a.z + b.z + c.z));
        t.zy = offScaling * (-2 * b.y * b.z - 2 * c.y * c.z - b.z * c.y - b.y * c.z - a.z * (b.y + c.y) - a.y * (2 * a.z + b.z + c.z));
    }

    @Override
    public boolean rayTest(RigidPose pose, Vector3 origin, Vector3 direction, RayHit hit) {
        Matrix3x3 orientation = Matrix3x3.createFromQuaternion(pose.orientation);
        Vector3 localOrigin = Matrix3x3.transformTranspose(new Vector3().sub(origin, pose.position), orientation, new Vector3());
        Vector3 localDirection = Matrix3x3.transformTranspose(direction, orientation, new Vector3());
        // The ray is inside every face plane between the latest entry and the earliest exit.
        float latestEntryT = -Float.MAX_VALUE, earliestExitT = Float.MAX_VALUE;
        int latestEntryIndex = 0;
        for (int i = 0; i < boundingPlaneNormals.length; ++i) {
            Vector3 normal = boundingPlaneNormals[i];
            float numerator = boundingPlaneOffsets[i] - Vector3.dot(localOrigin, normal);
            float denominator = Vector3.dot(localDirection, normal);
            if (Math.abs(denominator) < 1e-14f)
                denominator = denominator < 0 ? -1e-14f : 1e-14f;
            float planeT = numerator / denominator;
            if (denominator > 0) {
                earliestExitT = Math.min(planeT, earliestExitT);
            } else if (planeT > latestEntryT) {
                latestEntryT = planeT;
                latestEntryIndex = i;
            }
        }
        if (earliestExitT < 0 || latestEntryT > earliestExitT)
            return false;
        hit.t = latestEntryT < 0 ? 0 : latestEntryT;
        Matrix3x3.transform(boundingPlaneNormals[latestEntryIndex], orientation, hit.normal);
        return true;
    }

    /** Port of ConvexHullWide.EstimateEpsilonScale: the average absolute coordinate of the first point. */
    public float estimateEpsilonScale() {
        Vector3 p = points[0];
        return (Math.abs(p.x) + Math.abs(p.y) + Math.abs(p.z)) * (1f / 3f);
    }

    @Override
    public String toString() {
        return "ConvexHull(points=" + points.length + ", faces=" + faceCount() + ")";
    }
}
