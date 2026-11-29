package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.Random;

/** Spheres, capsules, boxes, cylinders and convex hull rocks raining into a walled pit, with a spinning kinematic paddle. */
public final class MixedPileScene extends DemoScene {
    private int spawned;
    private final Random random = new Random(1234);
    private com.codewalker.bepu.physics.BodyHandle paddle;

    @Override
    public String name() {
        return "Mixed pile";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 18, 28);
    }

    @Override
    public void initialize(Simulation simulation) {
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(40, 1, 40))));
        var wallX = simulation.shapes.add(new Box(1, 4, 20));
        var wallZ = simulation.shapes.add(new Box(20, 4, 1));
        simulation.statics.add(new StaticDescription(new Vector3(-10.5f, 2, 0), wallX));
        simulation.statics.add(new StaticDescription(new Vector3(10.5f, 2, 0), wallX));
        simulation.statics.add(new StaticDescription(new Vector3(0, 2, -10.5f), wallZ));
        simulation.statics.add(new StaticDescription(new Vector3(0, 2, 10.5f), wallZ));
        paddle = simulation.bodies.add(BodyDescription.createConvexKinematic(new RigidPose(new Vector3(0, 0.5f, 0)),
                new BodyVelocity(new Vector3(), new Vector3(0, 1.0f, 0)), simulation.shapes, new Box(16, 1, 1)));
    }

    @Override
    public void update(Simulation simulation, float dt) {
        if (spawned < 600 && simulation.bodies.getActiveCount() < 700) {
            ++spawned;
            Vector3 position = new Vector3(random.nextFloat() * 14 - 7, 12 + random.nextFloat() * 4, random.nextFloat() * 14 - 7);
            Vector3 axis = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).add(0, 0.01f, 0).normalize();
            Quaternion orientation = Quaternion.createFromAxisAngle(axis, random.nextFloat() * 6.28f);
            IConvexShape shape = switch (spawned % 5) {
                case 0 -> new Sphere(0.3f + random.nextFloat() * 0.3f);
                case 1 -> new Capsule(0.2f + random.nextFloat() * 0.2f, 0.5f + random.nextFloat());
                case 2 -> new Cylinder(0.25f + random.nextFloat() * 0.35f, 0.3f + random.nextFloat());
                case 3 -> rock(0.4f + random.nextFloat() * 0.4f);
                default -> new Box(0.5f + random.nextFloat(), 0.5f + random.nextFloat(), 0.5f + random.nextFloat());
            };
            simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(position, orientation), 1, simulation.shapes, shape));
        }
    }

    /** A random rock: the hull of points on a squashed sphere. */
    private ConvexHull rock(float size) {
        Vector3[] points = new Vector3[16 + random.nextInt(16)];
        float sy = size * (0.5f + random.nextFloat() * 0.5f), sz = size * (0.6f + random.nextFloat() * 0.4f);
        for (int i = 0; i < points.length; ++i) {
            Vector3 direction = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).add(0, 0, 1e-4f).normalize();
            points[i] = direction.mul(new Vector3(size, sy, sz));
        }
        return new ConvexHull(points);
    }
}
