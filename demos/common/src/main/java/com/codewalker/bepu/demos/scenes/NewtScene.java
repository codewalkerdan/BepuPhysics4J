package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoMeshHelper;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.physics.collisiondetection.INarrowPhaseCallbacks;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.physics.constraints.VolumeConstraint;
import com.codewalker.bepu.physics.constraints.Weld;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.LinkedHashSet;

/**
 * Squishy newts: the newt mesh is voxelized and every cell corner becomes a body, connected by springy welds along the
 * cell edges and volume constraints over five tetrahedra per cell. There is nothing special for deformables in the
 * library; ordinary bodies and soft constraints do it. Interior bodies have no collision shape. A heavy ball drops on
 * one newt. Port of bepu's NewtDemo.
 */
public final class NewtScene extends DemoScene {
    /** Packs a body's grid coordinates; vertices of one deformable within 3 cells on every axis don't collide. */
    record DeformableCollisionFilter(int localIndices, int instanceId) {
        static DeformableCollisionFilter of(int x, int y, int z, int instanceId) {
            return new DeformableCollisionFilter(x | (y << 10) | (z << 20), instanceId);
        }

        static boolean test(DeformableCollisionFilter a, DeformableCollisionFilter b) {
            if (a.instanceId != b.instanceId)
                return true;
            int minimumDistance = 3, mask = (1 << 10) - 1;
            for (int shift = 0; shift <= 20; shift += 10) {
                int difference = ((a.localIndices >> shift) & mask) - ((b.localIndices >> shift) & mask);
                if (difference < -minimumDistance || difference > minimumDistance)
                    return true;
            }
            return false;
        }
    }

    /** Port of the DeformableCallbacks of bepu's NewtDemo. */
    static final class DeformableCallbacks implements INarrowPhaseCallbacks {
        final CollidableProperty<DeformableCollisionFilter> filters;
        final PairMaterialProperties material;

        DeformableCallbacks(CollidableProperty<DeformableCollisionFilter> filters, PairMaterialProperties material) {
            this.filters = filters;
            this.material = material;
        }

        @Override
        public void initialize(com.codewalker.bepu.physics.Simulation simulation) {
            filters.initialize(simulation);
        }

        @Override
        public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
            if (a.mobility() == CollidableMobility.DYNAMIC && b.mobility() == CollidableMobility.DYNAMIC) {
                DeformableCollisionFilter filterA = filters.get(a.bodyHandle()), filterB = filters.get(b.bodyHandle());
                if (filterA != null && filterB != null)
                    return DeformableCollisionFilter.test(filterA, filterB);
            }
            return a.mobility() == CollidableMobility.DYNAMIC || b.mobility() == CollidableMobility.DYNAMIC;
        }

        @Override
        public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
            pairMaterial.set(material);
            return true;
        }
    }

    private final CollidableProperty<DeformableCollisionFilter> filters = new CollidableProperty<>();

    @Override
    public String name() {
        return "Newts (deformables)";
    }

    @Override
    public String controlsText() {
        return "bodies welded along voxel edges plus volume constraints; interior bodies have no shape";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(-5, 5.5f, 5);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(4, 2, -4);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DeformableCallbacks(filters, new PairMaterialProperties(1, 2, new SpringSettings(30, 1))),
                new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0), 0, 0), new SolveDescription(8, 1));
    }

    private static long edgeKey(int a, int b) {
        return ((long) Math.min(a, b) << 32) | Math.max(a, b);
    }

    private static int addHexahedralEdges(DumbTetrahedralizer.Result mesh, LinkedHashSet<Long> edges, int[] vertexEdgeCounts) {
        for (DumbTetrahedralizer.CellVertexIndices cell : mesh.cellVertexIndices()) {
            int[][] cellEdges = {{cell.v000(), cell.v001()}, {cell.v000(), cell.v010()}, {cell.v000(), cell.v100()}, {cell.v001(), cell.v011()},
                    {cell.v001(), cell.v101()}, {cell.v010(), cell.v011()}, {cell.v010(), cell.v110()}, {cell.v011(), cell.v111()},
                    {cell.v100(), cell.v101()}, {cell.v100(), cell.v110()}, {cell.v101(), cell.v111()}, {cell.v110(), cell.v111()}};
            for (int[] edge : cellEdges) {
                if (edges.add(edgeKey(edge[0], edge[1]))) {
                    ++vertexEdgeCounts[edge[0]];
                    ++vertexEdgeCounts[edge[1]];
                }
            }
        }
        // A vertex inside the grid has six edges.
        return 6;
    }

    /**
     * Creates a body per vertex (without a shape for interior vertices), welds along the unique cell edges and volume
     * constraints over the tetrahedra. Returns the body handles by vertex. Port of NewtDemo.CreateDeformable.
     */
    static BodyHandle[] createDeformable(Simulation simulation, Vector3 position, Quaternion orientation, float density, float cellSize, SpringSettings weldSpringiness,
                                         SpringSettings volumeSpringiness, int instanceId, CollidableProperty<DeformableCollisionFilter> filters,
                                         DumbTetrahedralizer.Result mesh, boolean volumeConstraints) {
        Vector3[] vertices = mesh.vertices();
        int[] vertexEdgeCounts = new int[vertices.length];
        LinkedHashSet<Long> edges = new LinkedHashSet<>();
        int edgeCountForInternalVertex = addHexahedralEdges(mesh, edges, vertexEdgeCounts);

        BodyHandle[] vertexHandles = new BodyHandle[vertices.length];
        Sphere vertexShape = new Sphere(cellSize * 0.7f);
        BodyInertia vertexInertia = vertexShape.computeInertia(density * cellSize * cellSize * cellSize);
        TypedIndex vertexShapeIndex = simulation.shapes.add(vertexShape);
        for (int i = 0; i < vertices.length; ++i) {
            Vector3 vertexPosition = Quaternion.transform(vertices[i], orientation, new Vector3()).add(position);
            // Bodies don't need collidables; the interior vertices go without.
            TypedIndex shape = vertexEdgeCounts[i] == edgeCountForInternalVertex ? TypedIndex.NONE : vertexShapeIndex;
            vertexHandles[i] = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(vertexPosition, orientation), vertexInertia,
                    new CollidableDescription(shape), new BodyActivityDescription(0.01f)));
            int[] spatial = mesh.vertexSpatialIndices()[i];
            filters.set(vertexHandles[i], DeformableCollisionFilter.of(spatial[0], spatial[1], spatial[2], instanceId));
        }
        Quaternion identity = Quaternion.identity();
        Vector3 offset = new Vector3();
        for (long edge : edges) {
            int a = (int) (edge >>> 32), b = (int) edge;
            offset.sub(vertices[b], vertices[a]);
            simulation.solver.add(vertexHandles[a], vertexHandles[b], new Weld(offset, identity, weldSpringiness));
        }
        // Volume constraints add a subtle effect on top of stiff welds; the plump dancers go without them.
        if (volumeConstraints) {
            for (DumbTetrahedralizer.TetrahedronVertices t : mesh.tetrahedraVertexIndices())
                simulation.solver.add(vertexHandles[t.a()], vertexHandles[t.b()], vertexHandles[t.c()], vertexHandles[t.d()],
                        new VolumeConstraint(vertices[t.a()], vertices[t.b()], vertices[t.c()], vertices[t.d()], volumeSpringiness));
        }
        return vertexHandles;
    }

    @Override
    public void initialize(Simulation simulation) {
        float cellSize = 0.1f;
        DumbTetrahedralizer.Result mesh = DumbTetrahedralizer.tetrahedralize(DemoMeshHelper.loadObjTriangles("/content/newt.obj"), cellSize);
        SpringSettings weldSpringiness = new SpringSettings(30, 1), volumeSpringiness = new SpringSettings(30, 1);
        for (int i = 0; i < 8; ++i)
            createDeformable(simulation, new Vector3(i * 3, 5 + i * 1.5f, 0), Quaternion.createFromAxisAngle(Vector3.unitX(), (float) Math.PI * (i * 0.55f)), 1,
                    cellSize, weldSpringiness, volumeSpringiness, i, filters, mesh, true);

        // Drop something heavy on one of the newts. The newt probably won't mind.
        simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 100, -0.5f)), 10, simulation.shapes, new Sphere(5)));
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(1500, 1, 1500))));
        simulation.statics.add(new StaticDescription(new Vector3(0, -1.5f, 0), simulation.shapes.add(new Sphere(3))));
    }
}
