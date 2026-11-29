package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** A compound of convex children with individual poses ({@link Compound}, {@link BigCompound}). Port of BepuPhysics.Collidables.ICompoundShape. */
public interface ICompoundShape extends IBoundsQueryableCompound {
    CompoundChild getChild(int childIndex);

    /** Computes the inertia of the compound about its local origin from the given child masses. See {@link CompoundBuilder#computeInertia}. */
    default BodyInertia computeInertia(float[] childMasses, Shapes shapes) {
        return CompoundBuilder.computeInertia(this, childMasses, shapes);
    }

    /** Port of Compound.ComputeChildBounds: bounds of a child (relative to the compound's position) under the compound's orientation. */
    static void computeChildBounds(CompoundChild child, Quaternion orientation, Shapes shapes, Vector3 min, Vector3 max) {
        Quaternion childOrientation = new Quaternion();
        Vector3 childPosition = new Vector3();
        CompoundChild.getRotatedChildPose(child.localPosition, child.localOrientation, orientation, childPosition, childOrientation);
        IConvexShape shape = (IConvexShape) shapes.getShape(child.shapeIndex.type(), child.shapeIndex.index());
        shape.computeBounds(childOrientation, min, max);
        min.add(childPosition);
        max.add(childPosition);
    }

    /** Port of Compound.ComputeBounds. */
    static void computeBounds(ICompoundShape compound, Quaternion orientation, Shapes shapes, Vector3 min, Vector3 max) {
        computeChildBounds(compound.getChild(0), orientation, shapes, min, max);
        Vector3 childMin = new Vector3(), childMax = new Vector3();
        for (int i = 1; i < compound.childCount(); ++i) {
            computeChildBounds(compound.getChild(i), orientation, shapes, childMin, childMax);
            min.min(childMin);
            max.max(childMax);
        }
    }

    /** Local bounds of a child within the compound (the children's own frame, unrotated by the compound's orientation). */
    static void computeLocalChildBounds(CompoundChild child, Shapes shapes, Vector3 min, Vector3 max) {
        IConvexShape shape = (IConvexShape) shapes.getShape(child.shapeIndex.type(), child.shapeIndex.index());
        shape.computeBounds(child.localOrientation, min, max);
        min.add(child.localPosition);
        max.add(child.localPosition);
    }

    /** Port of Compound.RayTest for one child: tests the ray (already in the compound's local space) against the child. */
    static void rayTestChild(ICompoundShape compound, int childIndex, Vector3 localOrigin, Vector3 localDirection, Matrix3x3 orientation,
                             FloatRef maximumT, Shapes shapes, ChildRayHitHandler handler, RayHit scratch) {
        if (!handler.allowTest(childIndex))
            return;
        CompoundChild child = compound.getChild(childIndex);
        IConvexShape shape = (IConvexShape) shapes.getShape(child.shapeIndex.type(), child.shapeIndex.index());
        if (shape.rayTest(new RigidPose(child.localPosition, child.localOrientation), localOrigin, localDirection, scratch) && scratch.t <= maximumT.value) {
            Vector3 rotatedNormal = Matrix3x3.transform(scratch.normal, orientation, new Vector3());
            handler.onRayHit(childIndex, scratch.t, rotatedNormal, maximumT);
        }
    }
}
