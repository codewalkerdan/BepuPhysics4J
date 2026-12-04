package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoMeshHelper;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.BigCompound;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Compound;
import com.codewalker.bepu.physics.collidables.CompoundBuilder;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.Random;

/**
 * Compounds (no acceleration structure, for few children) and big compounds (with their own tree): a recentered
 * capsule/box pair, stacked sphere grids, stacked tables, a table on a sphere and a clamp gripping a table, plus big
 * compounds of 128 boxes and a wavy mesh. Port of bepu's CompoundDemo.
 */
public final class CompoundScene extends DemoScene {
    @Override
    public String name() {
        return "Compounds";
    }

    @Override
    public String controlsText() {
        return "Compound for few children, BigCompound (with a tree) for many";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(-13, 6, -13);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 4, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(new SpringSettings(30, 1), 2, 1), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)),
                new SolveDescription(8, 1));
    }

    private static BodyDescription dynamic(Vector3 position, BodyInertia inertia, TypedIndex shape) {
        return BodyDescription.createDynamic(new RigidPose(position), inertia, new CollidableDescription(shape), new BodyActivityDescription(0.01f));
    }

    @Override
    public void initialize(Simulation simulation) {
        CompoundBuilder builder = new CompoundBuilder(simulation.shapes);
        {
            // Children are used exactly where they're put; there is no implicit recentering. This builder overload
            // recenters the children far from the origin and reports the center, where the body goes.
            builder.add(new Capsule(0.5f, 0.5f), new RigidPose(new Vector3(-0.5f, 4, 4)), 1);
            builder.add(new Box(0.5f, 1, 1.5f), new RigidPose(new Vector3(0.5f, 4, 4)), 1);
            CompoundBuilder.Result result = builder.buildDynamicCompound();
            builder.reset();
            simulation.bodies.add(dynamic(result.center, result.inertia, simulation.shapes.add(new Compound(result.children))));
        }
        {
            // A stack of sphere grids stresses manifold reduction in a convex-ish situation.
            Sphere gridShape = new Sphere(0.5f);
            float gridSpacing = 1.5f;
            int gridWidth = 3;
            TypedIndex gridShapeIndex = simulation.shapes.add(gridShape);
            BodyInertia gridInertia = gridShape.computeInertia(1);
            float localPoseOffset = -0.5f * gridSpacing * (gridWidth - 1);
            for (int i = 0; i < gridWidth; ++i)
                for (int j = 0; j < gridWidth; ++j)
                    builder.add(gridShapeIndex, new RigidPose(new Vector3(localPoseOffset + gridSpacing * i, 0, localPoseOffset + gridSpacing * j)),
                            gridInertia.inverseInertiaTensor, 1);
            CompoundBuilder.Result grid = builder.buildDynamicCompound();
            builder.reset();
            TypedIndex gridCompound = simulation.shapes.add(new Compound(grid.children));
            for (int i = 0; i < 4; ++i)
                simulation.bodies.add(dynamic(new Vector3(0, 2 + i * 3, 0), grid.inertia, gridCompound));
        }
        {
            // A table, used for a few different tests.
            Box legShape = new Box(0.2f, 1, 0.2f);
            BodyInertia legInertia = legShape.computeInertia(1);
            TypedIndex legShapeIndex = simulation.shapes.add(legShape);
            for (Vector3 legPosition : new Vector3[]{new Vector3(-1.5f, 0, -1.5f), new Vector3(-1.5f, 0, 1.5f), new Vector3(1.5f, 0, -1.5f), new Vector3(1.5f, 0, 1.5f)})
                builder.add(legShapeIndex, new RigidPose(legPosition), legInertia.inverseInertiaTensor, 1);
            builder.add(new Box(3.2f, 0.2f, 3.2f), new RigidPose(new Vector3(0, 0.6f, 0)), 3);
            CompoundBuilder.Result table = builder.buildDynamicCompound();
            builder.reset();
            TypedIndex tableShape = simulation.shapes.add(new Compound(table.children));

            for (int i = 0; i < 10; ++i)
                simulation.bodies.add(dynamic(new Vector3(10, 3 + i * 1.4f, 10), table.inertia, tableShape));
            for (int k = 0; k < 5; ++k)
                simulation.bodies.add(dynamic(new Vector3(64 + k * 3, 6 + k * 1.4f, 32), table.inertia, tableShape));

            // A table on top of a sphere stresses nonconvex reduction with divergent normals.
            simulation.bodies.add(dynamic(new Vector3(10, 6, 0), table.inertia, tableShape));
            simulation.statics.add(new StaticDescription(new Vector3(10, 2, 0), simulation.shapes.add(new Sphere(3))));

            // Another table on the ground, with a clamp on its top that generates opposing normals.
            Vector3 tablePosition = new Vector3(10, 3, -10);
            simulation.bodies.add(dynamic(tablePosition, table.inertia, tableShape));
            Box clampPieceShape = new Box(2, 0.1f, 0.3f);
            BodyInertia clampPieceInertia = clampPieceShape.computeInertia(1);
            TypedIndex clampPieceShapeIndex = simulation.shapes.add(clampPieceShape);
            for (float z : new float[]{-1.1f, 0, 1.1f})
                for (float y : new float[]{-0.2f, 0.2f})
                    builder.add(clampPieceShapeIndex, new RigidPose(new Vector3(0, y, z)), clampPieceInertia.inverseInertiaTensor, 1);
            CompoundBuilder.Result clamp = builder.buildDynamicCompound();
            builder.reset();
            simulation.bodies.add(dynamic(tablePosition.copy().add(2, 0.3f, 0), clamp.inertia, simulation.shapes.add(new Compound(clamp.children))));
        }
        {
            // A tree accelerated big compound of randomly oriented boxes.
            Random random = new Random(5);
            Box treeCompoundBoxShape = new Box(0.5f, 1.5f, 1);
            TypedIndex treeCompoundBoxShapeIndex = simulation.shapes.add(treeCompoundBoxShape);
            BodyInertia childInertia = treeCompoundBoxShape.computeInertia(1);
            for (int i = 0; i < 128; ++i) {
                RigidPose localPose = new RigidPose(new Vector3(12 * (0.5f * random.nextFloat() - 1), 6 * (0.5f * random.nextFloat() - 1), 12 * (0.5f * random.nextFloat() - 1)));
                float orientationLengthSquared;
                do {
                    localPose.orientation.set(random.nextFloat(), random.nextFloat(), random.nextFloat(), random.nextFloat());
                    orientationLengthSquared = localPose.orientation.lengthSquared();
                } while (orientationLengthSquared < 1e-9f);
                localPose.orientation.normalize();
                builder.add(treeCompoundBoxShapeIndex, localPose, childInertia.inverseInertiaTensor, 1);
            }
            CompoundBuilder.Result big = builder.buildDynamicCompound();
            builder.reset();
            TypedIndex compoundIndex = simulation.shapes.add(new BigCompound(big.children, simulation.shapes));
            for (int i = 0; i < 8; ++i)
                simulation.bodies.add(dynamic(new Vector3(0, 4 + 5 * i, 32), big.inertia, compoundIndex));
        }

        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Box(256, 1, 256))));
        int planeWidth = 48, planeHeight = 48;
        var planeMesh = DemoMeshHelper.createDeformedPlane(planeWidth, planeHeight, (x, y) -> {
            float offsetX = x - planeWidth / 2, offsetY = y - planeHeight / 2;
            return new Vector3(offsetX, (float) (StrictMath.cos(x / 4f) * StrictMath.sin(y / 4f)) - 0.01f * (offsetX * offsetX + offsetY * offsetY), offsetY);
        }, new Vector3(2, 1, 2));
        simulation.statics.add(new StaticDescription(new Vector3(64, 4, 32), Quaternion.createFromAxisAngle(Vector3.unitY(), (float) Math.PI / 2),
                simulation.shapes.add(planeMesh)));
    }
}
