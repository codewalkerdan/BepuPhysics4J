package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.trees.Tree;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

import java.util.Arrays;

/**
 * Compound shape of convex children, tested by brute force; suited to compounds with few children (use
 * {@link BigCompound} for many). Port of BepuPhysics.Collidables.Compound.
 * <p>
 * Children reference shapes stored in the simulation's {@link Shapes}; build compounds with {@link CompoundBuilder} so
 * the children are centered on the compound's center of mass.
 */
public final class Compound implements ICompoundShape {
    public static final int ID = 6;

    /** The children. Like the C# struct's buffer, copies of the compound share this array. */
    public CompoundChild[] children;

    public Compound(CompoundChild[] children) {
        if (children.length == 0)
            throw new IllegalArgumentException("Compounds must have a nonzero number of children.");
        this.children = children;
    }

    @Override
    public int typeId() {
        return ID;
    }

    @Override
    public Compound copy() {
        return new Compound(children);
    }

    @Override
    public int childCount() {
        return children.length;
    }

    @Override
    public CompoundChild getChild(int childIndex) {
        return children[childIndex];
    }

    /** Port of Compound.Add: appends a child. */
    public void add(CompoundChild child) {
        children = Arrays.copyOf(children, children.length + 1);
        children[children.length - 1] = child;
    }

    /** Port of Compound.RemoveAt: removes a child by moving the last child into its slot. */
    public void removeAt(int childIndex) {
        int lastIndex = children.length - 1;
        if (childIndex < lastIndex)
            children[childIndex] = children[lastIndex];
        children = Arrays.copyOf(children, lastIndex);
    }

    @Override
    public void computeBounds(Quaternion orientation, Shapes shapes, Vector3 min, Vector3 max) {
        ICompoundShape.computeBounds(this, orientation, shapes, min, max);
    }

    @Override
    public void findLocalOverlaps(Vector3 min, Vector3 max, Shapes shapes, IntList overlaps) {
        Vector3 childMin = new Vector3(), childMax = new Vector3();
        for (int i = 0; i < children.length; ++i) {
            ICompoundShape.computeLocalChildBounds(children[i], shapes, childMin, childMax);
            if (com.codewalker.bepu.utilities.BoundingBox.intersects(childMin, childMax, min, max))
                overlaps.add(i);
        }
    }

    /** Port of Compound.FindLocalOverlaps (sweep): each child's bounds, expanded by the box's half extents, against the ray. */
    @Override
    public void findLocalOverlaps(Vector3 min, Vector3 max, Vector3 sweep, float maximumT, Shapes shapes, IntList overlaps) {
        float halfMinX = 0.5f * min.x, halfMinY = 0.5f * min.y, halfMinZ = 0.5f * min.z;
        float halfMaxX = 0.5f * max.x, halfMaxY = 0.5f * max.y, halfMaxZ = 0.5f * max.z;
        float ex = halfMaxX - halfMinX, ey = halfMaxY - halfMinY, ez = halfMaxZ - halfMinZ;
        Tree.TreeRay ray = new Tree.TreeRay().set(halfMaxX + halfMinX, halfMaxY + halfMinY, halfMaxZ + halfMinZ, sweep, maximumT);
        Vector3 childMin = new Vector3(), childMax = new Vector3();
        for (int i = 0; i < children.length; ++i) {
            ICompoundShape.computeLocalChildBounds(children[i], shapes, childMin, childMax);
            if (ray.intersects(childMin.x - ex, childMin.y - ey, childMin.z - ez, childMax.x + ex, childMax.y + ey, childMax.z + ez))
                overlaps.add(i);
        }
    }

    @Override
    public void rayTest(RigidPose pose, Vector3 origin, Vector3 direction, FloatRef maximumT, Shapes shapes, ChildRayHitHandler handler) {
        Matrix3x3 orientation = Matrix3x3.createFromQuaternion(pose.orientation, new Matrix3x3());
        Vector3 localOrigin = Matrix3x3.transformTranspose(new Vector3().sub(origin, pose.position), orientation, new Vector3());
        Vector3 localDirection = Matrix3x3.transformTranspose(direction, orientation, new Vector3());
        RayHit scratch = new RayHit();
        for (int i = 0; i < children.length; ++i)
            ICompoundShape.rayTestChild(this, i, localOrigin, localDirection, orientation, maximumT, shapes, handler, scratch);
    }

    @Override
    public String toString() {
        return "Compound(" + children.length + " children)";
    }
}
