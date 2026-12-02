package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyReference;
import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.constraints.AreaConstraint;
import com.codewalker.bepu.physics.constraints.CenterDistanceLimit;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Cloth-ish lattices of spheres: four strips hanging from their top corners (left to right: stiff distance limits only,
 * stiff with area constraints, soft only, soft with area constraints), and a large sheet falling over two capsules.
 * Port of bepu's ClothDemo (a 64 x 64 sheet instead of 96 x 96).
 */
public final class ClothScene extends DemoScene {
    @FunctionalInterface
    interface KinematicDecider {
        boolean isKinematic(int rowIndex, int columnIndex, int width, int height);
    }

    private final CollidableProperty<ClothCallbacks.ClothCollisionFilter> filters = new CollidableProperty<>();

    @Override
    public String name() {
        return "Cloth";
    }

    @Override
    public String controlsText() {
        return "strips, left to right: stiff, stiff + area constraints, soft, soft + area constraints";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 25, 100);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(-10, 20, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new ClothCallbacks(filters), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(8, 1));
    }

    /** A height x width grid of spheres (rows run along the orientation's -Y), each with a cloth filter. */
    static BodyHandle[][] createBodyGrid(Simulation simulation, Vector3 position, Quaternion orientation, int width, int height, float spacing, float bodyRadius,
                                         float massPerBody, int instanceId, CollidableProperty<ClothCallbacks.ClothCollisionFilter> filters, KinematicDecider isKinematic) {
        BodyDescription description = BodyDescription.createDynamic(new RigidPose(new Vector3(), orientation), new BodyInertia(),
                new CollidableDescription(simulation.shapes.add(new Sphere(bodyRadius))), new BodyActivityDescription(0.01f));
        float inverseMass = 1f / massPerBody;
        BodyHandle[][] handles = new BodyHandle[height][width];
        Vector3 localPosition = new Vector3();
        for (int rowIndex = 0; rowIndex < height; ++rowIndex) {
            for (int columnIndex = 0; columnIndex < width; ++columnIndex) {
                description.localInertia.inverseMass = isKinematic.isKinematic(rowIndex, columnIndex, width, height) ? 0 : inverseMass;
                localPosition.set(columnIndex * spacing, rowIndex * -spacing, 0);
                Quaternion.transform(localPosition, orientation, description.pose.position).add(position);
                BodyHandle handle = simulation.bodies.add(description);
                handles[rowIndex][columnIndex] = handle;
                filters.set(handle, new ClothCallbacks.ClothCollisionFilter(rowIndex, columnIndex, instanceId));
            }
        }
        return handles;
    }

    static void createAreaConstraints(Simulation simulation, BodyHandle[][] bodyHandles, SpringSettings springSettings) {
        for (int rowIndex = 0; rowIndex < bodyHandles.length - 1; ++rowIndex) {
            for (int columnIndex = 0; columnIndex < bodyHandles[0].length - 1; ++columnIndex) {
                BodyHandle a = bodyHandles[rowIndex][columnIndex], b = bodyHandles[rowIndex + 1][columnIndex];
                BodyHandle c = bodyHandles[rowIndex][columnIndex + 1], d = bodyHandles[rowIndex + 1][columnIndex + 1];
                Vector3 pa = position(simulation, a), pb = position(simulation, b), pc = position(simulation, c), pd = position(simulation, d);
                // At most one row is kinematic, so these quads always have a dynamic body.
                simulation.solver.add(a, b, c, new AreaConstraint(pa, pb, pc, springSettings));
                simulation.solver.add(b, c, d, new AreaConstraint(pb, pc, pd, springSettings));
            }
        }
    }

    private static Vector3 position(Simulation simulation, BodyHandle handle) {
        return simulation.bodies.getBodyReference(handle).getPose().position;
    }

    private static void createConstraintBetweenBodies(Simulation simulation, BodyHandle aHandle, BodyHandle bHandle, SpringSettings springSettings) {
        BodyReference a = simulation.bodies.getBodyReference(aHandle), b = simulation.bodies.getBodyReference(bHandle);
        // No constraints between two kinematic bodies.
        if (a.getLocalInertia().inverseMass > 0 || b.getLocalInertia().inverseMass > 0) {
            // A limit lets the distance shrink, which keeps the cloth from being unnaturally rigid.
            float distance = Vector3.distance(a.getPose().position, b.getPose().position);
            simulation.solver.add(aHandle, bHandle, new CenterDistanceLimit(distance * 0.15f, distance, springSettings));
        }
    }

    static void createDistanceConstraints(Simulation simulation, BodyHandle[][] bodyHandles, SpringSettings springSettings) {
        int height = bodyHandles.length, width = bodyHandles[0].length;
        for (int rowIndex = 0; rowIndex < height; ++rowIndex)
            for (int columnIndex = 0; columnIndex < width - 1; ++columnIndex)
                createConstraintBetweenBodies(simulation, bodyHandles[rowIndex][columnIndex], bodyHandles[rowIndex][columnIndex + 1], springSettings);
        for (int rowIndex = 0; rowIndex < height - 1; ++rowIndex)
            for (int columnIndex = 0; columnIndex < width; ++columnIndex)
                createConstraintBetweenBodies(simulation, bodyHandles[rowIndex][columnIndex], bodyHandles[rowIndex + 1][columnIndex], springSettings);
        for (int rowIndex = 0; rowIndex < height - 1; ++rowIndex) {
            for (int columnIndex = 0; columnIndex < width - 1; ++columnIndex) {
                createConstraintBetweenBodies(simulation, bodyHandles[rowIndex][columnIndex], bodyHandles[rowIndex + 1][columnIndex + 1], springSettings);
                createConstraintBetweenBodies(simulation, bodyHandles[rowIndex][columnIndex + 1], bodyHandles[rowIndex + 1][columnIndex], springSettings);
            }
        }
    }

    @Override
    public void initialize(Simulation simulation) {
        KinematicDecider kinematicTopCorners = (rowIndex, columnIndex, width, height) -> rowIndex == 0 && (columnIndex == width - 1 || columnIndex == 0);
        KinematicDecider fullyDynamic = (rowIndex, columnIndex, width, height) -> false;
        int clothInstanceId = 0;
        Quaternion initialRotation = Quaternion.createFromAxisAngle(Vector3.unitX(), (float) Math.PI * -0.5f);
        BodyHandle[][] handles = createBodyGrid(simulation, new Vector3(-90, 40, 0), initialRotation, 10, 30, 1, 0.65f, 1, clothInstanceId++, filters, kinematicTopCorners);
        createDistanceConstraints(simulation, handles, new SpringSettings(20, 1));
        handles = createBodyGrid(simulation, new Vector3(-70, 40, 0), initialRotation, 10, 30, 1, 0.65f, 1, clothInstanceId++, filters, kinematicTopCorners);
        createDistanceConstraints(simulation, handles, new SpringSettings(20, 1));
        createAreaConstraints(simulation, handles, new SpringSettings(30, 1));
        handles = createBodyGrid(simulation, new Vector3(-50, 40, 0), initialRotation, 10, 30, 1, 0.65f, 1, clothInstanceId++, filters, kinematicTopCorners);
        createDistanceConstraints(simulation, handles, new SpringSettings(5, 1));
        handles = createBodyGrid(simulation, new Vector3(-30, 40, 0), initialRotation, 10, 30, 1, 0.65f, 1, clothInstanceId++, filters, kinematicTopCorners);
        createDistanceConstraints(simulation, handles, new SpringSettings(5, 1));
        createAreaConstraints(simulation, handles, new SpringSettings(30, 1));

        simulation.statics.add(new StaticDescription(new Vector3(60, 20, 0), Quaternion.createFromAxisAngle(Vector3.unitZ(), (float) Math.PI * 0.5f),
                simulation.shapes.add(new Capsule(8, 120))));
        simulation.statics.add(new StaticDescription(new Vector3(30, 5, 0), Quaternion.createFromAxisAngle(Vector3.unitX(), (float) Math.PI * 0.5f),
                simulation.shapes.add(new Capsule(8, 60))));

        // The sheet keeps bepu's 64 unit extent with a 64 x 64 grid instead of 96 x 96.
        handles = createBodyGrid(simulation, new Vector3(10, 40, -32), initialRotation, 64, 64, 1, 0.65f, 1, clothInstanceId++, filters, fullyDynamic);
        createDistanceConstraints(simulation, handles, new SpringSettings(10, 1));
        createAreaConstraints(simulation, handles, new SpringSettings(30, 1));

        simulation.statics.add(new StaticDescription(new Vector3(-40, 0, 0), simulation.shapes.add(new Box(200, 1, 200))));
    }
}
