package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.BigCompound;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Compound;
import com.codewalker.bepu.physics.collidables.CompoundBuilder;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.Random;

/**
 * A static heightfield mesh of rolling hills around a bowl, with convex shapes, compounds (dumbbells, tables, jacks)
 * and dynamic closed mesh crates dropped onto it. Port of the idea of bepu's MeshDemo / CompoundTestDemo terrains.
 */
public final class MeshTerrainScene extends DemoScene {
    private static final int CELLS = 48;
    private static final float CELL_SIZE = 1.25f;
    private final Random random = new Random(77);
    private int spawned;

    @Override
    public String name() {
        return "Mesh terrain";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 22, 34);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 0, 0);
    }

    private static float height(float x, float z) {
        float r = (float) Math.sqrt(x * x + z * z);
        // A bowl in the middle, rising to hills toward the edges.
        float bowl = 0.012f * r * r;
        float hills = 1.4f * (float) (StrictMath.sin(x * 0.35f) * StrictMath.cos(z * 0.3f)) + 0.6f * (float) StrictMath.sin((x + z) * 0.6f);
        return bowl + hills * Math.min(1, r / 12);
    }

    @Override
    public void initialize(Simulation simulation) {
        Triangle[] triangles = new Triangle[CELLS * CELLS * 2];
        float half = CELLS * CELL_SIZE * 0.5f;
        int t = 0;
        for (int i = 0; i < CELLS; ++i) {
            for (int j = 0; j < CELLS; ++j) {
                Vector3 p00 = point(i, j, half), p10 = point(i + 1, j, half), p01 = point(i, j + 1, half), p11 = point(i + 1, j + 1, half);
                // Bepu triangles are solid along cross(ac, ab): these face up.
                triangles[t++] = new Triangle(p00, p10, p01);
                triangles[t++] = new Triangle(p10, p11, p01);
            }
        }
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Mesh(triangles, new Vector3(1, 1, 1)))));
    }

    private static Vector3 point(int i, int j, float half) {
        float x = i * CELL_SIZE - half, z = j * CELL_SIZE - half;
        return new Vector3(x, height(x, z), z);
    }

    @Override
    public void update(Simulation simulation, float dt) {
        if (spawned >= 400 || simulation.bodies.getActiveCount() > 450)
            return;
        ++spawned;
        float range = CELLS * CELL_SIZE * 0.35f;
        Vector3 position = new Vector3(random.nextFloat() * 2 * range - range, 0, random.nextFloat() * 2 * range - range);
        position.y = height(position.x, position.z) + 8 + random.nextFloat() * 4;
        Vector3 axis = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).add(0, 0.01f, 0).normalize();
        RigidPose pose = new RigidPose(position, Quaternion.createFromAxisAngle(axis, random.nextFloat() * 6.28f));
        switch (spawned % 8) {
            case 0 -> addCompound(simulation, pose, dumbbell(simulation), false);
            case 3 -> addCompound(simulation, pose, table(simulation), true);
            case 5 -> addCompound(simulation, pose, jack(simulation), false);
            case 7 -> addCrate(simulation, pose);
            default -> {
                IConvexShape shape = switch (spawned % 4) {
                    case 0 -> new Sphere(0.3f + random.nextFloat() * 0.4f);
                    case 1 -> new Capsule(0.2f + random.nextFloat() * 0.2f, 0.5f + random.nextFloat());
                    case 2 -> new Cylinder(0.25f + random.nextFloat() * 0.35f, 0.3f + random.nextFloat());
                    default -> new Box(0.5f + random.nextFloat(), 0.5f + random.nextFloat(), 0.5f + random.nextFloat());
                };
                simulation.bodies.add(BodyDescription.createConvexDynamic(pose, 1, simulation.shapes, shape));
            }
        }
    }

    private static void addCompound(Simulation simulation, RigidPose pose, CompoundBuilder.Result result, boolean big) {
        IShape shape = big ? new BigCompound(result.children, simulation.shapes) : new Compound(result.children);
        addBody(simulation, pose, shape, result.inertia);
    }

    private static void addBody(Simulation simulation, RigidPose pose, IShape shape, BodyInertia inertia) {
        simulation.bodies.add(BodyDescription.createDynamic(pose, inertia, new CollidableDescription(simulation.shapes.add(shape)), new BodyActivityDescription(0.01f)));
    }

    /** Two spheres joined by a bar. */
    private CompoundBuilder.Result dumbbell(Simulation simulation) {
        CompoundBuilder builder = new CompoundBuilder(simulation.shapes);
        float radius = 0.35f + random.nextFloat() * 0.2f, length = 1 + random.nextFloat();
        builder.add(new Sphere(radius), new RigidPose(new Vector3(-length * 0.5f, 0, 0)), 1);
        builder.add(new Sphere(radius), new RigidPose(new Vector3(length * 0.5f, 0, 0)), 1);
        builder.add(new Box(length, radius * 0.5f, radius * 0.5f), new RigidPose(new Vector3()), 0.3f);
        return builder.buildDynamicCompound();
    }

    /** A table top on four legs. */
    private static CompoundBuilder.Result table(Simulation simulation) {
        CompoundBuilder builder = new CompoundBuilder(simulation.shapes);
        builder.add(new Box(2, 0.15f, 1.2f), new RigidPose(new Vector3(0, 0.5f, 0)), 2);
        Box leg = new Box(0.15f, 1, 0.15f);
        for (int x = -1; x <= 1; x += 2)
            for (int z = -1; z <= 1; z += 2)
                builder.add(leg, new RigidPose(new Vector3(x * 0.85f, 0, z * 0.5f)), 0.3f);
        return builder.buildDynamicCompound();
    }

    /** Three crossed capsules. */
    private static CompoundBuilder.Result jack(Simulation simulation) {
        CompoundBuilder builder = new CompoundBuilder(simulation.shapes);
        Capsule arm = new Capsule(0.15f, 1.4f);
        builder.add(arm, new RigidPose(new Vector3()), 1);
        builder.add(arm, new RigidPose(new Vector3(), Quaternion.createFromAxisAngle(new Vector3(1, 0, 0), (float) Math.PI / 2)), 1);
        builder.add(arm, new RigidPose(new Vector3(), Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI / 2)), 1);
        return builder.buildDynamicCompound();
    }

    /** A crate made of a closed triangle mesh (a dynamic mesh body). */
    private void addCrate(Simulation simulation, RigidPose pose) {
        float hx = 0.4f + random.nextFloat() * 0.4f, hy = 0.3f + random.nextFloat() * 0.3f, hz = 0.4f + random.nextFloat() * 0.4f;
        Mesh mesh = new Mesh(boxTriangles(hx, hy, hz), new Vector3(1, 1, 1));
        addBody(simulation, pose, mesh, mesh.computeClosedInertia(2));
    }

    /** A closed box surface facing outward. */
    private static Triangle[] boxTriangles(float hx, float hy, float hz) {
        float[][][] faces = {
                {{1, -1, -1}, {1, 1, -1}, {1, 1, 1}, {1, -1, 1}},
                {{-1, -1, -1}, {-1, -1, 1}, {-1, 1, 1}, {-1, 1, -1}},
                {{-1, 1, -1}, {-1, 1, 1}, {1, 1, 1}, {1, 1, -1}},
                {{-1, -1, -1}, {1, -1, -1}, {1, -1, 1}, {-1, -1, 1}},
                {{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1}},
                {{-1, -1, -1}, {-1, 1, -1}, {1, 1, -1}, {1, -1, -1}},
        };
        Triangle[] triangles = new Triangle[12];
        int t = 0;
        for (float[][] face : faces) {
            // Corners counterclockwise seen from outside; the solid side of (a, b, c) is cross(c - a, b - a).
            Vector3[] p = new Vector3[4];
            for (int k = 0; k < 4; ++k)
                p[k] = new Vector3(face[k][0] * hx, face[k][1] * hy, face[k][2] * hz);
            triangles[t++] = new Triangle(p[0], p[2], p[1]);
            triangles[t++] = new Triangle(p[0], p[3], p[2]);
        }
        return triangles;
    }
}
