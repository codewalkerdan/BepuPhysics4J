package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.demos.SubgroupCollisionFilter;
import com.codewalker.bepu.demos.SubgroupFilteredCallbacks;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyReference;
import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.constraints.BallSocket;
import com.codewalker.bepu.physics.constraints.CenterDistanceLimit;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.List;

/**
 * Background dancers struggle to keep up with the main dancer while wearing dresses made of balls connected by distance
 * limits, a starting point for cosmetic cloth on characters. Each background dancer is its own simulation, and their
 * dresses get coarser with distance from the main dancer. Port of bepu's DancerDemo (an 8 x 8 grid of dancers instead
 * of 16 x 16).
 */
public final class DancerScene extends DemoScene {
    private final CollidableProperty<SubgroupCollisionFilter> collisionFilters = new CollidableProperty<>();
    private DemoDancers dancers;

    @Override
    public String name() {
        return "Dancers (cloth dresses)";
    }

    @Override
    public String controlsText() {
        return "each background dancer is its own simulation, stepped in parallel; dresses get coarser with distance";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 2, 10);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 0.5f, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new SubgroupFilteredCallbacks(collisionFilters), new DemoCallbacks.PoseIntegrator(new Vector3()), new SolveDescription(8, 1));
    }

    /** A circular grid of cloth nodes with arm holes; missing nodes are null. */
    private static BodyHandle[][] createDressBodyGrid(Vector3 position, int widthInNodes, float spacing, float bodyRadius, float massPerBody, int instanceId,
                                                      Simulation simulation, CollidableProperty<ClothCallbacks.ClothCollisionFilter> filters) {
        BodyInertia inertia = new BodyInertia();
        inertia.inverseMass = 1f / massPerBody;
        BodyDescription description = BodyDescription.createDynamic(new RigidPose(), inertia, new CollidableDescription(simulation.shapes.add(new Sphere(bodyRadius))),
                new BodyActivityDescription(0.01f));
        BodyHandle[][] handles = new BodyHandle[widthInNodes][widthInNodes];
        float armHoleCenterX = DemoDancers.ARM_OFFSET_X + 0.065f;
        float armHoleRadiusSquared = 0.095f * 0.095f;
        float halfWidth = widthInNodes * spacing / 2;
        float halfWidthSquared = halfWidth * halfWidth;
        for (int rowIndex = 0; rowIndex < widthInNodes; ++rowIndex) {
            for (int columnIndex = 0; columnIndex < widthInNodes; ++columnIndex) {
                float x = columnIndex * spacing - halfWidth, z = rowIndex * spacing - halfWidth;
                float distanceSquared0 = (x - armHoleCenterX) * (x - armHoleCenterX) + z * z;
                float distanceSquared1 = (x + armHoleCenterX) * (x + armHoleCenterX) + z * z;
                // Nothing too close to an arm or too far from the center.
                if (distanceSquared0 < armHoleRadiusSquared || distanceSquared1 < armHoleRadiusSquared || x * x + z * z > halfWidthSquared)
                    continue;
                description.pose.position.set(position).add(x, 0, z);
                BodyHandle handle = simulation.bodies.add(description);
                handles[rowIndex][columnIndex] = handle;
                filters.set(handle, new ClothCallbacks.ClothCollisionFilter(rowIndex, columnIndex, instanceId));
            }
        }
        return handles;
    }

    private static void createConstraintBetweenBodies(Simulation simulation, BodyHandle a, BodyHandle b, SpringSettings springSettings) {
        if (a == null || b == null)
            return;
        float distance = Vector3.distance(simulation.bodies.getBodyReference(a).getPose().position, simulation.bodies.getBodyReference(b).getPose().position);
        simulation.solver.add(a, b, new CenterDistanceLimit(distance * 0.15f, distance, springSettings));
    }

    private static void createDistanceConstraints(BodyHandle[][] handles, SpringSettings springSettings, Simulation simulation) {
        int rows = handles.length, columns = handles[0].length;
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < columns - 1; ++c)
                createConstraintBetweenBodies(simulation, handles[r][c], handles[r][c + 1], springSettings);
        for (int r = 0; r < rows - 1; ++r)
            for (int c = 0; c < columns; ++c)
                createConstraintBetweenBodies(simulation, handles[r][c], handles[r + 1][c], springSettings);
        for (int r = 0; r < rows - 1; ++r) {
            for (int c = 0; c < columns - 1; ++c) {
                createConstraintBetweenBodies(simulation, handles[r][c], handles[r + 1][c + 1], springSettings);
                createConstraintBetweenBodies(simulation, handles[r][c + 1], handles[r + 1][c], springSettings);
            }
        }
    }

    /** Drapes a dress over a dancer's chest, coarser for higher levels of detail. */
    private static void tailorDress(Simulation simulation, CollidableProperty<ClothCallbacks.ClothCollisionFilter> filters, BodyHandle[] bodyHandles, int dancerIndex,
                                    int dancerGridWidth, float levelOfDetail) {
        levelOfDetail = Math.max(0, Math.min(1.5f, levelOfDetail));
        float targetDressDiameter = 2.6f;
        int fullDetailWidthInBodies = 29;
        float spacingAtFullDetail = targetDressDiameter / fullDetailWidthInBodies;
        float bodyRadius = spacingAtFullDetail / 1.75f;
        float scale = (float) StrictMath.pow(2, levelOfDetail);
        int widthInBodies = (int) Math.ceil(fullDetailWidthInBodies / scale);
        float spacing = spacingAtFullDetail * scale;
        BodyReference chest = simulation.bodies.getBodyReference(bodyHandles[DemoDancers.CHEST]);
        Capsule chestShape = (Capsule) simulation.shapes.getShape(chest.getCollidable().shape);
        RigidPose chestPose = chest.getPose();
        float topOfChestHeight = chestPose.position.y + chestShape.radius + bodyRadius;
        BodyHandle[][] bodies = createDressBodyGrid(new Vector3(0, topOfChestHeight, 0).add(DemoDancers.getOffsetForDancer(dancerIndex, dancerGridWidth)), widthInBodies,
                spacing, bodyRadius, 0.01f, dancerIndex, simulation, filters);
        // Pin the nodes over the chest to it so the dress doesn't slide around (low detail dresses need the help).
        float midpoint = widthInBodies * 0.5f - 0.5f;
        float zRange = chestShape.radius * 0.65f / spacing;
        float xRange = (chestShape.radius * 0.5f + chestShape.halfLength) / spacing;
        int minX = (int) Math.ceil(midpoint - xRange), maxX = (int) (midpoint + xRange);
        int minZ = (int) Math.ceil(midpoint - zRange), maxZ = (int) (midpoint + zRange);
        for (int z = minZ; z <= maxZ; ++z) {
            for (int x = minX; x <= maxX; ++x) {
                BodyHandle node = bodies[z][x];
                if (node == null)
                    continue;
                Vector3 nodePosition = simulation.bodies.getBodyReference(node).getPose().position;
                Vector3 localOffset = Quaternion.transformByConjugate(new Vector3().sub(nodePosition, chestPose.position), chestPose.orientation, new Vector3());
                simulation.solver.add(chest.handle, node, new BallSocket(localOffset, new Vector3(), new SpringSettings(30, 1)));
            }
        }
        createDistanceConstraints(bodies, new SpringSettings(60, 1), simulation);
    }

    @Override
    public void initialize(Simulation simulation) {
        dancers = new DemoDancers(8, 8, simulation, collisionFilters, new SolveDescription(1, 4), ClothCallbacks::new, DancerScene::tailorDress,
                new ClothCallbacks.ClothCollisionFilter(0, 0, -1));
    }

    @Override
    public void update(Simulation simulation, float dt) {
        dancers.updateTargets(simulation, dt, threadDispatcher);
    }

    @Override
    public List<Simulation> extraSimulations() {
        return dancers.simulationList();
    }
}
