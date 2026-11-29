package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Computes extreme points of a convex shape along a direction. Port of ISupportFinder and the per-shape support finders
 * (SphereSupportFinder, CapsuleSupportFinder, BoxSupportFinder, CylinderSupportFinder, ConvexHullSupportFinder,
 * TriangleSupportFinder, PretransformedTriangleSupportFinder). Shapes with a margin (spheres,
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

    /** Linear scan for the most extreme hull point (first one wins ties, like bepu's bundle scan). */
    SupportFinder<ConvexHull> CONVEX_HULL = new SupportFinder<>() {
        @Override
        public boolean hasMargin() {
            return false;
        }

        @Override
        public float margin(ConvexHull shape) {
            return 0;
        }

        @Override
        public void computeLocalSupport(ConvexHull shape, Vector3 direction, Vector3 support) {
            Vector3[] points = shape.points;
            int bestIndex = 0;
            float bestDot = Vector3.dot(direction, points[0]);
            for (int i = 1; i < points.length; ++i) {
                float dot = Vector3.dot(direction, points[i]);
                if (dot > bestDot) {
                    bestDot = dot;
                    bestIndex = i;
                }
            }
            support.set(points[bestIndex]);
        }
    };

    SupportFinder<Triangle> TRIANGLE = new SupportFinder<>() {
        @Override
        public boolean hasMargin() {
            return false;
        }

        @Override
        public float margin(Triangle shape) {
            return 0;
        }

        @Override
        public void computeLocalSupport(Triangle shape, Vector3 direction, Vector3 support) {
            float a = Vector3.dot(shape.a, direction), b = Vector3.dot(shape.b, direction), c = Vector3.dot(shape.c, direction);
            float max = Math.max(a, Math.max(b, c));
            // Same tie breaking as bepu's selects: c over a over b.
            support.set(max == c ? shape.c : max == a ? shape.a : shape.b);
        }
    };

    /**
     * Port of PretransformedTriangleSupportFinder: the triangle's vertices are already in the space the support is
     * requested in, so the orientation is ignored.
     */
    SupportFinder<Triangle> PRETRANSFORMED_TRIANGLE = new SupportFinder<>() {
        @Override
        public boolean hasMargin() {
            return false;
        }

        @Override
        public float margin(Triangle shape) {
            return 0;
        }

        @Override
        public void computeLocalSupport(Triangle shape, Vector3 direction, Vector3 support) {
            TRIANGLE.computeLocalSupport(shape, direction, support);
        }

        @Override
        public void computeSupport(Triangle shape, Matrix3x3 orientation, Vector3 direction, Vector3 support, Vector3 scratch) {
            computeLocalSupport(shape, direction, support);
        }
    };
}
