package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Computes extreme points of a convex shape along a direction. Port of ISupportFinder and the per-shape support finders
 * (SphereSupportFinder, CapsuleSupportFinder, BoxSupportFinder, CylinderSupportFinder). Shapes with a margin (spheres,
 * capsules) report their core (point/segment); the margin is added by the caller.
 */
public interface SupportFinder<T extends IConvexShape> {
    /** Whether the shape has a spherical margin that is not included in the support points. */
    boolean hasMargin();

    float margin(T shape);

    /** Extreme point of the shape in its local space along the local direction (direction need not be normalized). */
    void computeLocalSupport(T shape, Vector3 direction, Vector3 support);

    /** Extreme point along a direction given in the space in which the shape has the given orientation. */
    default void computeSupport(T shape, Matrix3x3 orientation, Vector3 direction, Vector3 support, Vector3 scratch) {
        Matrix3x3.transformTranspose(direction, orientation, scratch);
        computeLocalSupport(shape, scratch, support);
        Matrix3x3.transform(support, orientation, support);
    }

    SupportFinder<Sphere> SPHERE = new SupportFinder<>() {
        @Override
        public boolean hasMargin() {
            return true;
        }

        @Override
        public float margin(Sphere shape) {
            return shape.radius;
        }

        @Override
        public void computeLocalSupport(Sphere shape, Vector3 direction, Vector3 support) {
            support.set(0, 0, 0);
        }
    };

    SupportFinder<Capsule> CAPSULE = new SupportFinder<>() {
        @Override
        public boolean hasMargin() {
            return true;
        }

        @Override
        public float margin(Capsule shape) {
            return shape.radius;
        }

        @Override
        public void computeLocalSupport(Capsule shape, Vector3 direction, Vector3 support) {
            support.set(0, direction.y < 0 ? -shape.halfLength : shape.halfLength, 0);
        }
    };

    SupportFinder<Box> BOX = new SupportFinder<>() {
        @Override
        public boolean hasMargin() {
            return false;
        }

        @Override
        public float margin(Box shape) {
            return 0;
        }

        @Override
        public void computeLocalSupport(Box shape, Vector3 direction, Vector3 support) {
            support.set(direction.x < 0 ? -shape.halfWidth : shape.halfWidth,
                    direction.y < 0 ? -shape.halfHeight : shape.halfHeight,
                    direction.z < 0 ? -shape.halfLength : shape.halfLength);
        }
    };

    SupportFinder<Cylinder> CYLINDER = new SupportFinder<>() {
        @Override
        public boolean hasMargin() {
            return false;
        }

        @Override
        public float margin(Cylinder shape) {
            return 0;
        }

        @Override
        public void computeLocalSupport(Cylinder shape, Vector3 direction, Vector3 support) {
            float y = direction.y > 0 ? shape.halfLength : -shape.halfLength;
            float horizontalLength = (float) Math.sqrt(direction.x * direction.x + direction.z * direction.z);
            if (horizontalLength > 1e-8f) {
                float scale = shape.radius / horizontalLength;
                support.set(direction.x * scale, y, direction.z * scale);
            } else {
                support.set(0, y, 0);
            }
        }
    };
}
