package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Box shape. Port of BepuPhysics.Collidables.Box. */
public final class Box implements IConvexShape {
    public static final int ID = 2;
    public float halfWidth;
    public float halfHeight;
    public float halfLength;

    public Box(float width, float height, float length) {
        halfWidth = width * 0.5f;
        halfHeight = height * 0.5f;
        halfLength = length * 0.5f;
    }

    public float getWidth() {
        return halfWidth * 2;
    }

    public float getHeight() {
        return halfHeight * 2;
    }

    public float getLength() {
        return halfLength * 2;
    }

    @Override
    public int typeId() {
        return ID;
    }

    @Override
    public Box copy() {
        return new Box(halfWidth * 2, halfHeight * 2, halfLength * 2);
    }

    @Override
    public void computeBounds(Quaternion orientation, Vector3 min, Vector3 max) {
        Matrix3x3 basis = Matrix3x3.createFromQuaternion(orientation);
        max.set(
                Math.abs(halfWidth * basis.x.x) + Math.abs(halfHeight * basis.y.x) + Math.abs(halfLength * basis.z.x),
                Math.abs(halfWidth * basis.x.y) + Math.abs(halfHeight * basis.y.y) + Math.abs(halfLength * basis.z.y),
                Math.abs(halfWidth * basis.x.z) + Math.abs(halfHeight * basis.y.z) + Math.abs(halfLength * basis.z.z));
        min.negate(max);
    }

    @Override
    public float maximumRadius() {
        return (float) Math.sqrt(halfWidth * halfWidth + halfHeight * halfHeight + halfLength * halfLength);
    }

    @Override
    public float maximumAngularExpansion() {
        // Matches bepu exactly, including its use of HalfLength twice (the min does not consider HalfWidth).
        return maximumRadius() - Math.min(halfLength, Math.min(halfHeight, halfLength));
    }

    @Override
    public BodyInertia computeInertia(float mass) {
        BodyInertia inertia = new BodyInertia();
        inertia.inverseMass = 1f / mass;
        float x2 = halfWidth * halfWidth;
        float y2 = halfHeight * halfHeight;
        float z2 = halfLength * halfLength;
        inertia.inverseInertiaTensor.set(
                inertia.inverseMass * 3 / (y2 + z2), 0,
                inertia.inverseMass * 3 / (x2 + z2), 0, 0,
                inertia.inverseMass * 3 / (x2 + y2));
        return inertia;
    }

    @Override
    public boolean rayTest(RigidPose pose, Vector3 origin, Vector3 direction, RayHit hit) {
        Vector3 offset = new Vector3().sub(origin, pose.position);
        Matrix3x3 orientation = Matrix3x3.createFromQuaternion(pose.orientation);
        Vector3 localOffset = Matrix3x3.transformTranspose(offset, orientation, new Vector3());
        Vector3 localDirection = Matrix3x3.transformTranspose(direction, orientation, new Vector3());
        float scaleX = (localDirection.x < 0 ? 1 : -1) / Math.max(1e-15f, Math.abs(localDirection.x));
        float scaleY = (localDirection.y < 0 ? 1 : -1) / Math.max(1e-15f, Math.abs(localDirection.y));
        float scaleZ = (localDirection.z < 0 ? 1 : -1) / Math.max(1e-15f, Math.abs(localDirection.z));
        float negX = (localOffset.x - halfWidth) * scaleX, posX = (localOffset.x + halfWidth) * scaleX;
        float negY = (localOffset.y - halfHeight) * scaleY, posY = (localOffset.y + halfHeight) * scaleY;
        float negZ = (localOffset.z - halfLength) * scaleZ, posZ = (localOffset.z + halfLength) * scaleZ;
        float entryX = Math.min(negX, posX), entryY = Math.min(negY, posY), entryZ = Math.min(negZ, posZ);
        float exitX = Math.max(negX, posX), exitY = Math.max(negY, posY), exitZ = Math.max(negZ, posZ);
        float earliestExit = Math.min(exitX, exitY);
        if (exitZ < earliestExit)
            earliestExit = exitZ;
        if (earliestExit < 0)
            return false;
        float latestEntry;
        Vector3 normal = hit.normal;
        if (entryX > entryY) {
            if (entryX > entryZ) {
                latestEntry = entryX;
                normal.set(orientation.x);
            } else {
                latestEntry = entryZ;
                normal.set(orientation.z);
            }
        } else {
            if (entryY > entryZ) {
                latestEntry = entryY;
                normal.set(orientation.y);
            } else {
                latestEntry = entryZ;
                normal.set(orientation.z);
            }
        }
        if (earliestExit < latestEntry)
            return false;
        hit.t = latestEntry < 0 ? 0 : latestEntry;
        if (Vector3.dot(normal, offset) < 0)
            normal.negate();
        return true;
    }

    @Override
    public String toString() {
        return "Box(" + halfWidth * 2 + ", " + halfHeight * 2 + ", " + halfLength * 2 + ")";
    }
}
