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
 * Compound shape whose children are found through a bounding volume tree; suited to compounds with many children.
 * Port of BepuPhysics.Collidables.BigCompound. Leaf {@code i} of {@link #tree} holds the local bounds of child {@code i}.
 * <p>
 * The tree is built with the binned builder like bepu's constructor; children added later go through the tree's
 * incremental insertion, as in bepu.
 */
public final class BigCompound implements ICompoundShape {
    public static final int ID = 7;

    /** The children. Copies of the compound share this array and the tree. */
    public CompoundChild[] children;
    public final Tree tree;

    public BigCompound(CompoundChild[] children, Shapes shapes) {
        if (children.length == 0)
            throw new IllegalArgumentException("Compounds must have a nonzero number of children.");
        this.children = children;
        tree = new Tree(children.length);
        // Port of FillSubtreesForChildren + BinnedBuild.
        float[] leafBounds = new float[children.length * 6];
        Vector3 min = new Vector3(), max = new Vector3();
        for (int i = 0; i < children.length; ++i) {
            ICompoundShape.computeLocalChildBounds(children[i], shapes, min, max);
            min.toArray(leafBounds, i * 6);
            max.toArray(leafBounds, i * 6 + 3);
        }
        tree.binnedBuild(leafBounds, children.length);
    }

    private BigCompound(CompoundChild[] children, Tree tree) {
        this.children = children;
        this.tree = tree;
    }

    @Override
    public int typeId() {
        return ID;
    }

    @Override
    public BigCompound copy() {
        return new BigCompound(children, tree);
    }

    @Override
    public int childCount() {
        return children.length;
    }

    @Override
    public CompoundChild getChild(int childIndex) {
        return children[childIndex];
    }

    /** Port of BigCompound.Add. Note that copies of this shape stored before the call do not see the new child. */
    public void add(CompoundChild child, Shapes shapes) {
        Vector3 min = new Vector3(), max = new Vector3();
        ICompoundShape.computeLocalChildBounds(child, shapes, min, max);
        int childIndex = tree.add(min, max);
        children = Arrays.copyOf(children, Math.max(children.length, childIndex + 1));
        children[childIndex] = child;
    }

    /** Port of BigCompound.RemoveAt: the last child moves into the removed slot, as in the tree. */
    public void removeAt(int childIndex) {
        int movedChildIndex = tree.removeAt(childIndex);
        if (movedChildIndex >= 0)
            children[childIndex] = children[movedChildIndex];
        children = Arrays.copyOf(children, children.length - 1);
    }

    @Override
    public void computeBounds(Quaternion orientation, Shapes shapes, Vector3 min, Vector3 max) {
        ICompoundShape.computeBounds(this, orientation, shapes, min, max);
    }

    @Override
    public void findLocalOverlaps(Vector3 min, Vector3 max, Shapes shapes, IntList overlaps) {
        tree.getOverlaps(min, max, overlaps::add);
    }

    @Override
    public void findLocalOverlaps(Vector3 min, Vector3 max, Vector3 sweep, float maximumT, Shapes shapes, IntList overlaps) {
        tree.sweep(min, max, sweep, maximumT, (leafIndex, maxT) -> overlaps.add(leafIndex));
    }

    @Override
    public void rayTest(RigidPose pose, Vector3 origin, Vector3 direction, FloatRef maximumT, Shapes shapes, ChildRayHitHandler handler) {
        Matrix3x3 orientation = Matrix3x3.createFromQuaternion(pose.orientation, new Matrix3x3());
        Vector3 localOrigin = Matrix3x3.transformTranspose(new Vector3().sub(origin, pose.position), orientation, new Vector3());
        Vector3 localDirection = Matrix3x3.transformTranspose(direction, orientation, new Vector3());
        RayHit scratch = new RayHit();
        float[] treeMaximumT = {maximumT.value};
        tree.rayCast(localOrigin, localDirection, treeMaximumT, (leafIndex, maxT) -> {
            maximumT.value = maxT[0];
            ICompoundShape.rayTestChild(this, leafIndex, localOrigin, localDirection, orientation, maximumT, shapes, handler, scratch);
            maxT[0] = maximumT.value;
        });
    }

    @Override
    public String toString() {
        return "BigCompound(" + children.length + " children)";
    }
}
