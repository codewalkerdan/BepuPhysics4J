package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.PoseIntegration;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

import java.util.ArrayList;
import java.util.List;

/**
 * Accumulates compound children with weights and inertias, then builds the child array and the compound's inertia.
 * Port of BepuPhysics.Collidables.CompoundBuilder.
 */
public final class CompoundBuilder {
    public final Shapes shapes;

    /** A child being accumulated. */
    public static final class Child {
        public final RigidPose localPose = new RigidPose();
        public TypedIndex shapeIndex;
        public float weight;
        public final Symmetric3x3 localInverseInertia = new Symmetric3x3();
    }

    /** Output of a build: the children, and for dynamic builds the inertia, and for recentering builds the old center. */
    public static final class Result {
        public CompoundChild[] children;
        public final BodyInertia inertia = new BodyInertia();
        /** Weighted center of the accumulated children; the built children are relative to it (recentering builds only). */
        public final Vector3 center = new Vector3();
    }

    public final List<Child> children = new ArrayList<>();

    public CompoundBuilder(Shapes shapes) {
        this.shapes = shapes;
    }

    /** Adds a child with an explicit local inverse inertia and weight (its mass for dynamic builds). */
    public void add(TypedIndex shape, RigidPose localPose, Symmetric3x3 localInverseInertia, float weight) {
        Child child = new Child();
        child.localPose.set(localPose);
        child.shapeIndex = shape;
        child.weight = weight;
        child.localInverseInertia.set(localInverseInertia);
        children.add(child);
    }

    public void add(TypedIndex shape, RigidPose localPose, BodyInertia childInertia) {
        add(shape, localPose, childInertia.inverseInertiaTensor, 1f / childInertia.inverseMass);
    }

    /** Adds the shape to the simulation's shapes and adds it as a child with the given mass. */
    public void add(IConvexShape shape, RigidPose localPose, float weight) {
        add(shapes.add(shape), localPose, shape.computeInertia(weight).inverseInertiaTensor, weight);
    }

    /** Adds a child without inertia; only for kinematic builds (the weight still sets the center). */
    public void addForKinematic(TypedIndex shape, RigidPose localPose, float weight) {
        Child child = new Child();
        child.localPose.set(localPose);
        child.shapeIndex = shape;
        child.weight = weight;
        children.add(child);
    }

    public void addForKinematic(IConvexShape shape, RigidPose localPose, float weight) {
        addForKinematic(shapes.add(shape), localPose, weight);
    }

    /** Port of GetOffsetInertiaContribution: the parallel axis term of a point mass at the offset. */
    public static Symmetric3x3 getOffsetInertiaContribution(Vector3 offset, float mass, Symmetric3x3 contribution) {
        float innerProduct = Vector3.dot(offset, offset);
        contribution.xx = mass * (innerProduct - offset.x * offset.x);
        contribution.yx = -mass * (offset.y * offset.x);
        contribution.yy = mass * (innerProduct - offset.y * offset.y);
        contribution.zx = -mass * (offset.z * offset.x);
        contribution.zy = -mass * (offset.z * offset.y);
        contribution.zz = mass * (innerProduct - offset.z * offset.z);
        return contribution;
    }

    /** Port of ComputeInertiaForChild: the (non-inverted) inertia contribution of a child about the compound's origin. */
    public static Symmetric3x3 computeInertiaForChild(Vector3 position, Quaternion orientation, Symmetric3x3 inverseLocalInertia, float mass) {
        Symmetric3x3 offsetContribution = getOffsetInertiaContribution(position, mass, new Symmetric3x3());
        Symmetric3x3 rotatedInverseInertia = PoseIntegration.rotateInverseInertia(inverseLocalInertia, orientation, new Symmetric3x3());
        Symmetric3x3 inertia = Symmetric3x3.invert(rotatedInverseInertia, new Symmetric3x3());
        return Symmetric3x3.add(offsetContribution, inertia, inertia);
    }

    /** Port of BuildDynamicCompound with a center: children relative to the weighted center, plus the inertia about it. */
    public Result buildDynamicCompound() {
        Result result = new Result();
        float totalWeight = 0;
        for (Child child : children) {
            result.center.addScaled(child.localPose.position, child.weight);
            totalWeight += child.weight;
        }
        result.inertia.inverseMass = 1f / totalWeight;
        result.center.scale(result.inertia.inverseMass);
        result.children = new CompoundChild[children.size()];
        Symmetric3x3 summedInertia = new Symmetric3x3();
        for (int i = 0; i < children.size(); ++i) {
            Child source = children.get(i);
            Vector3 position = new Vector3().sub(source.localPose.position, result.center);
            result.children[i] = new CompoundChild(position, source.localPose.orientation, source.shapeIndex);
            Symmetric3x3.add(computeInertiaForChild(position, source.localPose.orientation, source.localInverseInertia, source.weight), summedInertia, summedInertia);
        }
        Symmetric3x3.invert(summedInertia, result.inertia.inverseInertiaTensor);
        return result;
    }

    /** Port of BuildDynamicCompound without a center: children keep their poses; the inertia is about the local origin. */
    public Result buildDynamicCompoundWithoutRecentering() {
        Result result = new Result();
        float totalWeight = 0;
        for (Child child : children)
            totalWeight += child.weight;
        result.inertia.inverseMass = 1f / totalWeight;
        result.children = new CompoundChild[children.size()];
        Symmetric3x3 summedInertia = new Symmetric3x3();
        for (int i = 0; i < children.size(); ++i) {
            Child source = children.get(i);
            result.children[i] = new CompoundChild(source.localPose, source.shapeIndex);
            Symmetric3x3.add(computeInertiaForChild(source.localPose.position, source.localPose.orientation, source.localInverseInertia, source.weight), summedInertia, summedInertia);
        }
        Symmetric3x3.invert(summedInertia, result.inertia.inverseInertiaTensor);
        return result;
    }

    /** Port of BuildKinematicCompound with a center. The result's inertia is left zero. */
    public Result buildKinematicCompound() {
        Result result = new Result();
        float totalWeight = 0;
        for (Child child : children) {
            result.center.addScaled(child.localPose.position, child.weight);
            totalWeight += child.weight;
        }
        result.center.scale(1f / totalWeight);
        result.children = new CompoundChild[children.size()];
        for (int i = 0; i < children.size(); ++i) {
            Child source = children.get(i);
            result.children[i] = new CompoundChild(new Vector3().sub(source.localPose.position, result.center), source.localPose.orientation, source.shapeIndex);
        }
        return result;
    }

    /** Port of BuildKinematicCompound without a center. */
    public Result buildKinematicCompoundWithoutRecentering() {
        Result result = new Result();
        result.children = new CompoundChild[children.size()];
        for (int i = 0; i < children.size(); ++i)
            result.children[i] = new CompoundChild(children.get(i).localPose, children.get(i).shapeIndex);
        return result;
    }

    public void reset() {
        children.clear();
    }

    /**
     * Port of CompoundBuilder.ComputeInertia(children, childMasses, shapes): inertia of an existing compound about its
     * local origin with the given child masses.
     */
    public static BodyInertia computeInertia(ICompoundShape compound, float[] childMasses, Shapes shapes) {
        Symmetric3x3 summedInertia = new Symmetric3x3();
        float massSum = 0;
        for (int i = 0; i < compound.childCount(); ++i) {
            CompoundChild child = compound.getChild(i);
            IConvexShape shape = (IConvexShape) shapes.getShape(child.shapeIndex.type(), child.shapeIndex.index());
            Symmetric3x3 localInverseInertia = shape.computeInertia(childMasses[i]).inverseInertiaTensor;
            Symmetric3x3.add(summedInertia, computeInertiaForChild(child.localPosition, child.localOrientation, localInverseInertia, childMasses[i]), summedInertia);
            massSum += childMasses[i];
        }
        BodyInertia inertia = new BodyInertia();
        Symmetric3x3.invert(summedInertia, inertia.inverseInertiaTensor);
        inertia.inverseMass = 1f / massSum;
        return inertia;
    }
}
