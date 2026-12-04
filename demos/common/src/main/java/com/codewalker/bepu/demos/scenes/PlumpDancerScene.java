package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.demos.SubgroupCollisionFilter;
import com.codewalker.bepu.demos.SubgroupFilteredCallbacks;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyReference;
import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.physics.constraints.Weld;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.List;

/**
 * Background dancers in jiggly suits: a grid of balls around each dancer's body welded to its neighbors, with the balls
 * next to the body welded to the nearest body part. Interior balls have no collision shape. Port of bepu's
 * PlumpDancerDemo.
 */
public final class PlumpDancerScene extends DemoScene {
    private static final int ABSENT = -1, INSIDE_BODY = -2;
    private final CollidableProperty<SubgroupCollisionFilter> collisionFilters = new CollidableProperty<>();
    private DemoDancers dancers;

    @Override
    public String name() {
        return "Plump dancers";
    }

    @Override
    public String controlsText() {
        return "suits of welded balls on each background dancer, every dancer its own simulation";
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

    /** A capsule as a segment: start, unit direction, length and radius. */
    private record TestCapsule(Vector3 start, Vector3 direction, float length, float radius) {
        static TestCapsule of(Simulation simulation, BodyHandle handle) {
            BodyReference body = simulation.bodies.getBodyReference(handle);
            Capsule shape = (Capsule) simulation.shapes.getShape(body.getCollidable().shape);
            RigidPose pose = body.getPose();
            Vector3 direction = Quaternion.transformUnitY(pose.orientation, new Vector3());
            return new TestCapsule(pose.position.copy().addScaled(direction, -shape.halfLength), direction, shape.halfLength * 2, shape.radius);
        }

        float distance(Vector3 position) {
            float along = Math.max(0, Math.min(length, new Vector3().sub(position, start).dot(direction)));
            return Vector3.distance(position, start.copy().addScaled(direction, along)) - radius;
        }
    }

    private static void createBodyGrid(BodyHandle[] bodyHandles, int countX, int countY, int countZ, Vector3 gridMinimum, Vector3 gridMaximum, float bodyRadius,
                                       float massPerBody, int instanceId, Simulation simulation, CollidableProperty<NewtScene.DeformableCollisionFilter> filters) {
        Sphere shape = new Sphere(bodyRadius);
        TypedIndex shapeIndex = simulation.shapes.add(shape);
        BodyDescription description = BodyDescription.createDynamic(new RigidPose(), shape.computeInertia(massPerBody), new CollidableDescription(shapeIndex),
                new BodyActivityDescription(0.01f));
        int[][][] handles = new int[countX][countY][countZ];
        BodyHandle[][][] nearestHandles = new BodyHandle[countX][countY][countZ];
        Vector3 gridSpacing = new Vector3().sub(gridMaximum, gridMinimum).mul(new Vector3(1f / (countX - 1), 1f / (countY - 1), 1f / (countZ - 1)));
        // Every dancer body except the head (the first 11 handles) is a capsule.
        TestCapsule[] testCapsules = new TestCapsule[11];
        for (int i = 0; i < testCapsules.length; ++i)
            testCapsules[i] = TestCapsule.of(simulation, bodyHandles[i]);
        Vector3 center = new Vector3().add(gridMinimum, gridMaximum).scale(0.5f);
        Vector3 position = new Vector3();
        for (int x = 0; x < countX; ++x) {
            for (int y = 0; y < countY; ++y) {
                for (int z = 0; z < countZ; ++z) {
                    position.set(gridMinimum).add(gridSpacing.x * x, gridSpacing.y * y, gridSpacing.z * z);
                    float minimumDistance = Float.MAX_VALUE;
                    int minimumIndex = 0;
                    for (int i = 0; i < testCapsules.length; ++i) {
                        float distance = testCapsules[i].distance(position);
                        if (distance < minimumDistance) {
                            minimumDistance = distance;
                            minimumIndex = i;
                        }
                    }
                    nearestHandles[x][y][z] = bodyHandles[minimumIndex];
                    float maximumDistanceForCreatingNodes = Math.max(0.1f, 0.8f - 1.5f * Vector3.distance(position, center));
                    if (minimumDistance < bodyRadius) {
                        handles[x][y][z] = INSIDE_BODY;
                    } else if (minimumDistance > maximumDistanceForCreatingNodes) {
                        handles[x][y][z] = ABSENT;
                    } else {
                        description.pose.position.set(position);
                        BodyHandle handle = simulation.bodies.add(description);
                        handles[x][y][z] = handle.value();
                        filters.set(handle, NewtScene.DeformableCollisionFilter.of(x, y, z, instanceId));
                    }
                }
            }
        }
        SpringSettings spring = new SpringSettings(6, 0.4f);
        Quaternion identity = Quaternion.identity();
        for (int x = 0; x < countX; ++x) {
            for (int y = 0; y < countY; ++y) {
                for (int z = 0; z < countZ; ++z) {
                    int value = handles[x][y][z];
                    if (value < 0)
                        continue;
                    BodyHandle handle = new BodyHandle(value);
                    BodyReference source = simulation.bodies.getBodyReference(handle);
                    boolean needsAnchor = (x != 0 && handles[x - 1][y][z] == INSIDE_BODY) || (x != countX - 1 && handles[x + 1][y][z] == INSIDE_BODY)
                            || (y != 0 && handles[x][y - 1][z] == INSIDE_BODY) || (y != countY - 1 && handles[x][y + 1][z] == INSIDE_BODY)
                            || (z != 0 && handles[x][y][z - 1] == INSIDE_BODY) || (z != countZ - 1 && handles[x][y][z + 1] == INSIDE_BODY);
                    if (needsAnchor) {
                        BodyHandle nearestHandle = nearestHandles[x][y][z];
                        RigidPose nearestPose = simulation.bodies.getBodyReference(nearestHandle).getPose();
                        Quaternion conjugate = Quaternion.conjugate(nearestPose.orientation, new Quaternion());
                        simulation.solver.add(nearestHandle, handle, new Weld(Quaternion.transform(new Vector3().sub(source.getPose().position, nearestPose.position), conjugate),
                                conjugate, spring));
                    }
                    boolean needsCollidable = (x == 0 || handles[x - 1][y][z] == ABSENT) || (x == countX - 1 || handles[x + 1][y][z] == ABSENT)
                            || (y == 0 || handles[x][y - 1][z] == ABSENT) || (y == countY - 1 || handles[x][y + 1][z] == ABSENT)
                            || (z == 0 || handles[x][y][z - 1] == ABSENT) || (z == countZ - 1 || handles[x][y][z + 1] == ABSENT);
                    if (!needsCollidable)
                        simulation.bodies.setShape(handle, TypedIndex.NONE);
                    if (x < countX - 1)
                        tryAdd(simulation, source, handles[x + 1][y][z], spring, identity);
                    if (y < countY - 1)
                        tryAdd(simulation, source, handles[x][y + 1][z], spring, identity);
                    if (z < countZ - 1)
                        tryAdd(simulation, source, handles[x][y][z + 1], spring, identity);
                }
            }
        }
    }

    private static void tryAdd(Simulation simulation, BodyReference source, int target, SpringSettings spring, Quaternion identity) {
        if (target < 0)
            return;
        BodyHandle targetHandle = new BodyHandle(target);
        Vector3 offset = new Vector3().sub(simulation.bodies.getBodyReference(targetHandle).getPose().position, source.getPose().position);
        simulation.solver.add(source.handle, targetHandle, new Weld(offset, identity, spring));
    }

    private static void createFatSuit(Simulation simulation, CollidableProperty<NewtScene.DeformableCollisionFilter> filters, BodyHandle[] bodyHandles, int dancerIndex,
                                      int dancerGridWidth, float levelOfDetail) {
        levelOfDetail = Math.max(0, Math.min(0.8f, levelOfDetail));
        Vector3 suitSize = new Vector3(1, 1, 1);
        int fullDetailAxisBodyCount = 23;
        float scale = (float) StrictMath.pow(2, levelOfDetail);
        int count = (int) Math.ceil(fullDetailAxisBodyCount / scale);
        float bodyRadius = Math.min(suitSize.x / count, Math.min(suitSize.y / count, suitSize.z / count));
        BodyReference chest = simulation.bodies.getBodyReference(bodyHandles[DemoDancers.CHEST]);
        Capsule chestShape = (Capsule) simulation.shapes.getShape(chest.getCollidable().shape);
        float topOfChestHeight = chest.getPose().position.y + chestShape.radius;
        Vector3 topOfChestPosition = new Vector3(0, topOfChestHeight, 0).add(DemoDancers.getOffsetForDancer(dancerIndex, dancerGridWidth));
        Vector3 suitMinimum = topOfChestPosition.copy().add(-suitSize.x * 0.5f, -suitSize.y, -suitSize.z * 0.5f);
        Vector3 suitMaximum = suitMinimum.copy().add(suitSize);
        createBodyGrid(bodyHandles, count, count, count, suitMinimum, suitMaximum, bodyRadius, 0.01f, dancerIndex, simulation, filters);
    }

    @Override
    public void initialize(Simulation simulation) {
        dancers = new DemoDancers(8, 8, simulation, collisionFilters, new SolveDescription(1, 1),
                (filters, material, minimumDistance) -> new NewtScene.DeformableCallbacks(filters, material), PlumpDancerScene::createFatSuit,
                NewtScene.DeformableCollisionFilter.of(0, 0, 0, -1));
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
