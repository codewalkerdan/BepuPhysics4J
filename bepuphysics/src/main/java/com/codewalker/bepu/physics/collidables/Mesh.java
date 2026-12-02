package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.trees.Tree;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/**
 * Triangle mesh with a bounding volume tree over its triangles and a (possibly nonuniform) scale. Port of
 * BepuPhysics.Collidables.Mesh. Triangles are one sided like {@link Triangle}: each blocks only from the side its
 * {@code cross(ac, ab)} faces. Contacts between adjacent triangles are smoothed by mesh reduction so objects slide over
 * internal edges.
 * <p>
 * The tree is built with the binned builder like bepu's constructor, so its topology (and the order in which overlap
 * queries visit triangles) matches bepu's. Leaf {@code i} is triangle {@code i}.
 */
public final class Mesh implements IBoundsQueryableCompound {
    public static final int ID = 8;

    /** Unscaled triangles. Copies of the mesh share this array and the tree. */
    public final Triangle[] triangles;
    /** Tree over the unscaled triangles' bounds. */
    public final Tree tree;
    private final Vector3 scale = new Vector3();
    private final Vector3 inverseScale = new Vector3();

    /** Creates a mesh from the (unscaled) triangles, building its tree. The triangles array is used directly. */
    public Mesh(Triangle[] triangles, Vector3 scale) {
        this.triangles = triangles;
        tree = new Tree(Math.max(1, triangles.length));
        // Port of FillSubtreesForTriangles + BinnedBuild.
        float[] leafBounds = new float[triangles.length * 6];
        Vector3 min = new Vector3(), max = new Vector3();
        for (int i = 0; i < triangles.length; ++i) {
            Triangle t = triangles[i];
            min.set(t.a).min(t.b).min(t.c);
            max.set(t.a).max(t.b).max(t.c);
            min.toArray(leafBounds, i * 6);
            max.toArray(leafBounds, i * 6 + 3);
        }
        tree.binnedBuild(leafBounds, triangles.length);
        setScale(scale);
    }

    private Mesh(Triangle[] triangles, Tree tree, Vector3 scale) {
        this.triangles = triangles;
        this.tree = tree;
        setScale(scale);
    }

    @Override
    public int typeId() {
        return ID;
    }

    @Override
    public Mesh copy() {
        return new Mesh(triangles, tree, scale);
    }

    public Vector3 getScale() {
        return new Vector3(scale);
    }

    /** Sets the scale applied to the triangles. A zero component is allowed (the mesh becomes flat on that axis). */
    public void setScale(Vector3 value) {
        scale.set(value);
        inverseScale.set(value.x != 0 ? 1f / value.x : Float.MAX_VALUE, value.y != 0 ? 1f / value.y : Float.MAX_VALUE,
                value.z != 0 ? 1f / value.z : Float.MAX_VALUE);
    }

    @Override
    public int childCount() {
        return triangles.length;
    }

    /** Port of Mesh.GetLocalChild: the scaled triangle, in the mesh's local space. */
    public Triangle getLocalChild(int triangleIndex, Triangle target) {
        Triangle source = triangles[triangleIndex];
        target.a.mul(source.a, scale);
        target.b.mul(source.b, scale);
        target.c.mul(source.c, scale);
        return target;
    }

    /**
     * Port of Mesh.GetPosedLocalChild: the scaled triangle recentered on its centroid, which goes to {@code childPosition}
     * (the child's orientation is identity).
     */
    public Triangle getPosedLocalChild(int triangleIndex, Triangle target, Vector3 childPosition) {
        getLocalChild(triangleIndex, target);
        childPosition.set((target.a.x + target.b.x + target.c.x) * (1f / 3f), (target.a.y + target.b.y + target.c.y) * (1f / 3f),
                (target.a.z + target.b.z + target.c.z) * (1f / 3f));
        target.a.sub(childPosition);
        target.b.sub(childPosition);
        target.c.sub(childPosition);
        return target;
    }

    @Override
    public void computeBounds(Quaternion orientation, Shapes shapes, Vector3 min, Vector3 max) {
        computeBounds(orientation, min, max);
    }

    /** Port of Mesh.ComputeBounds. */
    public void computeBounds(Quaternion orientation, Vector3 min, Vector3 max) {
        Matrix3x3 r = Matrix3x3.createFromQuaternion(orientation, new Matrix3x3());
        min.set(Float.MAX_VALUE);
        max.set(-Float.MAX_VALUE);
        Vector3 scaled = new Vector3(), v = new Vector3();
        for (Triangle triangle : triangles) {
            for (Vector3 vertex : new Vector3[]{triangle.a, triangle.b, triangle.c}) {
                Matrix3x3.transform(scaled.mul(vertex, scale), r, v);
                min.min(v);
                max.max(v);
            }
        }
    }

    /**
     * Per thread scratch for the queries below: meshes are shared shapes that narrow phase workers query concurrently,
     * and these run per pair or per ray hit, so they reuse vectors and callback objects instead of allocating them.
     */
    private static final class QueryScratch implements Tree.LeafEnumerator, Tree.SweepLeafTester, Tree.RayLeafTester {
        final Vector3 scaledMin = new Vector3(), scaledMax = new Vector3(), queryMin = new Vector3(), queryMax = new Vector3(), scaledSweep = new Vector3();
        final Matrix3x3 orientation = new Matrix3x3();
        final Vector3 relative = new Vector3(), localOrigin = new Vector3(), localDirection = new Vector3(), normal = new Vector3(), worldNormal = new Vector3();
        final float[] treeMaximumT = new float[1];
        IntList overlaps;
        Mesh mesh;
        ChildRayHitHandler handler;
        FloatRef maximumT;

        @Override
        public void loopBody(int leafIndex) {
            overlaps.add(leafIndex);
        }

        @Override
        public void testLeaf(int leafIndex, float[] maxT) {
            if (handler == null) {
                overlaps.add(leafIndex);
                return;
            }
            if (!handler.allowTest(leafIndex))
                return;
            Triangle triangle = mesh.triangles[leafIndex];
            float t = Triangle.rayTest(triangle.a, triangle.b, triangle.c, localOrigin, localDirection, normal);
            if (!Float.isNaN(t) && t <= maxT[0]) {
                // Normals transform by the inverse transpose of the scale.
                Matrix3x3.transform(relative.set(normal).mul(mesh.inverseScale), orientation, worldNormal).normalize();
                maximumT.value = maxT[0];
                handler.onRayHit(leafIndex, t, worldNormal, maximumT);
                maxT[0] = maximumT.value;
            }
        }
    }

    private static final ThreadLocal<QueryScratch> QUERY_SCRATCH = ThreadLocal.withInitial(QueryScratch::new);

    @Override
    public void findLocalOverlaps(Vector3 min, Vector3 max, Shapes shapes, IntList overlaps) {
        QueryScratch q = QUERY_SCRATCH.get();
        q.scaledMin.mul(min, inverseScale);
        q.scaledMax.mul(max, inverseScale);
        q.queryMin.min(q.scaledMin, q.scaledMax);
        q.queryMax.max(q.scaledMin, q.scaledMax);
        q.overlaps = overlaps;
        try {
            tree.getOverlaps(q.queryMin, q.queryMax, q);
        } finally {
            q.overlaps = null;
        }
    }

    @Override
    public void findLocalOverlaps(Vector3 min, Vector3 max, Vector3 sweep, float maximumT, Shapes shapes, IntList overlaps) {
        QueryScratch q = QUERY_SCRATCH.get();
        q.scaledMin.mul(min, inverseScale);
        q.scaledMax.mul(max, inverseScale);
        q.scaledSweep.mul(sweep, inverseScale);
        // Min/max compensate for negative scales.
        q.queryMin.min(q.scaledMin, q.scaledMax);
        q.queryMax.max(q.scaledMin, q.scaledMax);
        q.overlaps = overlaps;
        try {
            tree.sweep(q.queryMin, q.queryMax, q.scaledSweep, maximumT, q);
        } finally {
            q.overlaps = null;
        }
    }

    @Override
    public void rayTest(RigidPose pose, Vector3 origin, Vector3 direction, FloatRef maximumT, Shapes shapes, ChildRayHitHandler handler) {
        QueryScratch q = QUERY_SCRATCH.get();
        Matrix3x3.createFromQuaternion(pose.orientation, q.orientation);
        Matrix3x3.transformTranspose(q.relative.sub(origin, pose.position), q.orientation, q.localOrigin).mul(inverseScale);
        Matrix3x3.transformTranspose(direction, q.orientation, q.localDirection).mul(inverseScale);
        q.treeMaximumT[0] = maximumT.value;
        q.mesh = this;
        q.handler = handler;
        q.maximumT = maximumT;
        try {
            tree.rayCast(q.localOrigin, q.localDirection, q.treeMaximumT, q);
        } finally {
            q.mesh = null;
            q.handler = null;
            q.maximumT = null;
        }
    }

    /** Port of Mesh.MeshTriangleSource: the scaled triangles in order. */
    public MeshInertiaHelper.TriangleSource triangleSource() {
        int[] next = {0};
        return (a, b, c) -> {
            if (next[0] >= triangles.length)
                return false;
            Triangle t = triangles[next[0]++];
            a.mul(t.a, scale);
            b.mul(t.b, scale);
            c.mul(t.c, scale);
            return true;
        };
    }

    /** Port of Mesh.Recenter: moves the mesh's origin to {@code newCenter} (in scaled local space). */
    public void recenter(Vector3 newCenter) {
        Vector3 scaledOffset = new Vector3().mul(newCenter, inverseScale);
        for (Triangle triangle : triangles) {
            triangle.a.sub(scaledOffset);
            triangle.b.sub(scaledOffset);
            triangle.c.sub(scaledOffset);
        }
        tree.translate(new Vector3(scaledOffset).negate());
    }

    /**
     * Port of the ComputeClosedInertia overload with a center: treats the mesh as a closed solid, moves the mesh so its
     * center of mass is at the origin and returns the inertia about it. {@code center} receives the old center of mass.
     */
    public BodyInertia computeClosedInertia(float mass, Vector3 center) {
        MeshInertiaHelper.MassProperties properties = MeshInertiaHelper.computeClosedInertia(triangleSource(), mass);
        return recenterWithInertia(mass, properties, center);
    }

    /** Port of ComputeClosedInertia without recentering: inertia about the current origin, as a closed solid. */
    public BodyInertia computeClosedInertia(float mass) {
        MeshInertiaHelper.MassProperties properties = MeshInertiaHelper.computeClosedInertia(triangleSource(), mass);
        return toInertia(mass, properties.inertia);
    }

    /** Treats the mesh as a thin shell; recenters it like {@link #computeClosedInertia(float, Vector3)}. */
    public BodyInertia computeOpenInertia(float mass, Vector3 center) {
        MeshInertiaHelper.MassProperties properties = MeshInertiaHelper.computeOpenInertia(triangleSource(), mass);
        return recenterWithInertia(mass, properties, center);
    }

    /** Inertia about the current origin as a thin shell. */
    public BodyInertia computeOpenInertia(float mass) {
        MeshInertiaHelper.MassProperties properties = MeshInertiaHelper.computeOpenInertia(triangleSource(), mass);
        return toInertia(mass, properties.inertia);
    }

    /** Port of ComputeClosedCenterOfMass. */
    public Vector3 computeClosedCenterOfMass() {
        return MeshInertiaHelper.computeClosedInertia(triangleSource(), 1).center;
    }

    private BodyInertia recenterWithInertia(float mass, MeshInertiaHelper.MassProperties properties, Vector3 center) {
        center.set(properties.center);
        Symmetric3x3 offset = MeshInertiaHelper.getInertiaOffset(mass, center, new Symmetric3x3());
        Symmetric3x3 recentered = Symmetric3x3.add(properties.inertia, offset, new Symmetric3x3());
        recenter(center);
        return toInertia(mass, recentered);
    }

    private static BodyInertia toInertia(float mass, Symmetric3x3 inertiaTensor) {
        BodyInertia inertia = new BodyInertia();
        Symmetric3x3.invert(inertiaTensor, inertia.inverseInertiaTensor);
        inertia.inverseMass = 1f / mass;
        return inertia;
    }

    @Override
    public String toString() {
        return "Mesh(" + triangles.length + " triangles, scale " + scale + ")";
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Serialization (port of Mesh.Serialize / GetSerializedByteCount / Mesh(Span<byte>, BufferPool))
    // ---------------------------------------------------------------------------------------------------------------

    /** Number of bytes {@link #serialize(ByteBuffer)} writes. */
    public int getSerializedByteCount() {
        return 16 + triangles.length * 36 + tree.getSerializedByteCount();
    }

    /**
     * Writes the mesh in bepu's format at the buffer's position (advancing it), little endian whatever the buffer's
     * byte order: the scale, the triangle count, the unscaled triangles (a, b, c) and the tree. Loading it back with
     * {@link #deserialize} skips the tree build, and the bytes load in bepu's {@code Mesh(Span<byte>, BufferPool)}.
     */
    public void serialize(ByteBuffer target) {
        int required = getSerializedByteCount();
        if (target.remaining() < required)
            throw new IllegalArgumentException("Target has " + target.remaining() + " bytes left; the mesh needs " + required + ".");
        ByteBuffer out = target.slice().order(ByteOrder.LITTLE_ENDIAN);
        out.putFloat(scale.x).putFloat(scale.y).putFloat(scale.z);
        out.putInt(triangles.length);
        for (Triangle t : triangles)
            for (Vector3 v : new Vector3[]{t.a, t.b, t.c})
                out.putFloat(v.x).putFloat(v.y).putFloat(v.z);
        tree.serialize(out);
        target.position(target.position() + required);
    }

    /** Serializes the mesh into a new array (see {@link #serialize(ByteBuffer)}). */
    public byte[] serialize() {
        byte[] bytes = new byte[getSerializedByteCount()];
        serialize(ByteBuffer.wrap(bytes));
        return bytes;
    }

    /**
     * Loads a mesh written by {@link #serialize(ByteBuffer)} or by bepu's {@code Mesh.Serialize}, reading from the
     * buffer's position (and advancing it). The stored tree is used as is, without rebuilding.
     */
    public static Mesh deserialize(ByteBuffer source) {
        ByteBuffer in = source.slice().order(ByteOrder.LITTLE_ENDIAN);
        if (in.remaining() < 16)
            throw new IllegalArgumentException("Data is not large enough to contain a header.");
        Vector3 scale = new Vector3(in.getFloat(), in.getFloat(), in.getFloat());
        int triangleCount = in.getInt();
        if (triangleCount < 0 || in.remaining() < (long) triangleCount * 36)
            throw new IllegalArgumentException("Data is not large enough to contain the number of triangles specified in the header, " + triangleCount + ".");
        Triangle[] triangles = new Triangle[triangleCount];
        for (int i = 0; i < triangleCount; ++i) {
            Triangle t = new Triangle();
            for (Vector3 v : new Vector3[]{t.a, t.b, t.c})
                v.set(in.getFloat(), in.getFloat(), in.getFloat());
            triangles[i] = t;
        }
        Tree tree = Tree.deserialize(in);
        if (tree.leafCount != triangleCount)
            throw new IllegalArgumentException("The tree has " + tree.leafCount + " leaves but the mesh has " + triangleCount + " triangles.");
        source.position(source.position() + in.position());
        return new Mesh(triangles, tree, scale);
    }

    /** Loads a mesh from an array (see {@link #deserialize(ByteBuffer)}). */
    public static Mesh deserialize(byte[] data) {
        return deserialize(ByteBuffer.wrap(data));
    }
}
