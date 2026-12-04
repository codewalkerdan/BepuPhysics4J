package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoMeshHelper;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.ConstraintHandle;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.Helpers;
import com.codewalker.bepu.physics.constraints.contact.SolverContactData;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

import java.util.HashMap;
import java.util.Map;

/**
 * A pyramid of boxes falls on a large box; the contacts of the large box's contact constraints are read back from the
 * solver with {@code NarrowPhase.tryExtractSolverContactData} and drawn as cylinders along the contact normals, longer
 * for more penetration impulse and wider for more friction (blue: speculative contacts). Port of bepu's
 * SolverContactEnumerationDemo.
 */
public final class SolverContactEnumerationScene extends DemoScene {
    private BodyHandle sensorBodyHandle;
    private final SolverContactData data = new SolverContactData();
    private int manifoldCount, contactCount;
    /** Contact cylinders, reused across frames by (quantized) size so the viewers can keep their meshes. */
    private final Map<Long, Cylinder> cylinders = new HashMap<>();

    @Override
    public String name() {
        return "Solver contact enumeration";
    }

    @Override
    public String controlsText() {
        return String.format("contacts of the large box read back from the solver: %d manifolds, %d contacts (size shows impulse, blue: speculative)",
                manifoldCount, contactCount);
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 5, 25);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 5, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(8, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        Box boxShape = new Box(1, 1, 1);
        TypedIndex boxIndex = simulation.shapes.add(boxShape);
        int rowCount = 20;
        for (int rowIndex = 0; rowIndex < rowCount; ++rowIndex) {
            int columnCount = rowCount - rowIndex;
            for (int columnIndex = 0; columnIndex < columnCount; ++columnIndex) {
                Vector3 position = new Vector3((-columnCount * 0.5f + columnIndex) * 1f, (rowIndex + 0.5f) * 1f + 10, 0);
                simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(position), boxShape.computeInertia(1), new CollidableDescription(boxIndex),
                        new BodyActivityDescription(0.01f)));
            }
        }
        sensorBodyHandle = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 0, 1)), 10, simulation.shapes, new Box(4, 2, 6)));
        int planeWidth = 128, planeHeight = 128;
        simulation.statics.add(new StaticDescription(new Vector3(0, -2, 0), Quaternion.createFromAxisAngle(Vector3.unitY(), (float) Math.PI / 2),
                simulation.shapes.add(DemoMeshHelper.createDeformedPlane(planeWidth, planeHeight,
                        (x, y) -> new Vector3(x - planeWidth / 2, (float) (StrictMath.cos(x / 2f) * StrictMath.sin(y / 2f)), y - planeHeight / 2), new Vector3(2, 1, 2)))));
    }

    private Cylinder cylinder(float radius, float length) {
        int quantizedRadius = Math.round(radius * 40), quantizedLength = Math.round(length * 40);
        return cylinders.computeIfAbsent(((long) quantizedRadius << 32) | quantizedLength,
                key -> new Cylinder(Math.max(1, quantizedRadius) / 40f, Math.max(1, quantizedLength) / 40f));
    }

    @Override
    public void drawShapes(Simulation simulation, ShapeSink shapes) {
        IntList constraints = simulation.bodies.getBodyReference(sensorBodyHandle).getConstraints();
        int manifolds = 0, contacts = 0;
        Matrix3x3 basis = new Matrix3x3();
        RigidPose pose = new RigidPose();
        // Interleaved [constraint handle, index of the body in the constraint] pairs.
        for (int i = 0; i < constraints.count; i += 2) {
            if (!simulation.narrowPhase.tryExtractSolverContactData(new ConstraintHandle(constraints.get(i)), data))
                continue;
            ++manifolds;
            contacts += data.contactCount;
            Vector3 positionA = simulation.bodies.getBodyReference(data.bodyA).getPose().position;
            // Bepu approximates per contact friction for convex manifolds by splitting the total friction by penetration impulse.
            float totalPenetrationImpulse = 0;
            for (int c = 0; c < data.contactCount; ++c)
                totalPenetrationImpulse += data.penetrationImpulses[c];
            float convexFriction = (float) Math.sqrt(data.tangentImpulses[0] * data.tangentImpulses[0] + data.tangentImpulses[1] * data.tangentImpulses[1]
                    + data.twistImpulse * data.twistImpulse);
            float impulseScale = totalPenetrationImpulse > 0 ? convexFriction / totalPenetrationImpulse : 0;
            for (int c = 0; c < data.contactCount; ++c) {
                float frictionImpulse = data.convex ? data.penetrationImpulses[c] * impulseScale
                        : (float) Math.sqrt(data.tangentImpulses[2 * c] * data.tangentImpulses[2 * c] + data.tangentImpulses[2 * c + 1] * data.tangentImpulses[2 * c + 1]);
                Vector3 normal = data.normals[c];
                Helpers.buildOrthonormalBasis(normal, basis.x, basis.z);
                basis.y.set(normal);
                float baseLength = 0.2f, baseRadius = 0.1f;
                boolean speculative = data.depths[c] < 0;
                Cylinder shape = speculative ? cylinder(baseRadius, baseLength)
                        : cylinder(baseRadius + Math.min(5, frictionImpulse * 0.1f), baseLength + Math.min(5, data.penetrationImpulses[c] * 0.3f));
                pose.position.set(data.offsetsA[c]).add(positionA).addScaled(normal, shape.halfLength);
                Quaternion.createFromRotationMatrix(basis, pose.orientation);
                shapes.shape(shape, pose, speculative ? 0x0000FF : 0x00FF00);
            }
        }
        manifoldCount = manifolds;
        contactCount = contacts;
    }
}
