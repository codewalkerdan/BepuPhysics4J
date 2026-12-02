package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Vector3;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Turns a closed triangle mesh into a voxel grid of cells (rasterized surface plus flood filled interior), the cells'
 * corner vertices, and five tetrahedra per cell. Port of DumbTetrahedralizer, TriangleRasterizer and
 * BoxTriangleCollider from bepu's NewtDemo.
 */
final class DumbTetrahedralizer {
    private DumbTetrahedralizer() {
    }

    /** Corner vertex indices of a cell; vXYZ is the corner at offset (X, Y, Z). */
    record CellVertexIndices(int v000, int v001, int v010, int v011, int v100, int v101, int v110, int v111) {
    }

    record TetrahedronVertices(int a, int b, int c, int d) {
    }

    /** The output: vertex positions, each vertex's grid coordinates, the cells and their tetrahedra. */
    record Result(Vector3[] vertices, int[][] vertexSpatialIndices, CellVertexIndices[] cellVertexIndices, TetrahedronVertices[] tetrahedraVertexIndices) {
    }

    private static long key(int x, int y, int z) {
        return ((long) (x + (1 << 20)) << 42) | ((long) (y + (1 << 20)) << 21) | (z + (1 << 20));
    }

    /** Insertion ordered set of cells (bepu's QuickSet: indices are stable and new cells go at the end). */
    static final class CellSet {
        final List<int[]> cells = new ArrayList<>();
        private final Map<Long, Integer> indices = new HashMap<>();

        int count() {
            return cells.size();
        }

        int[] get(int index) {
            return cells.get(index);
        }

        int indexOf(int x, int y, int z) {
            Integer index = indices.get(key(x, y, z));
            return index == null ? -1 : index;
        }

        boolean contains(int x, int y, int z) {
            return indices.containsKey(key(x, y, z));
        }

        /** Adds the cell if it isn't present; returns its index. */
        int add(int x, int y, int z) {
            Integer existing = indices.putIfAbsent(key(x, y, z), cells.size());
            if (existing != null)
                return existing;
            cells.add(new int[]{x, y, z});
            return cells.size() - 1;
        }

        void clear() {
            cells.clear();
            indices.clear();
        }
    }

    private static final float INTERSECTION_EPSILON = 1e-4f;

    private static float extremeDot(Vector3 axis, Vector3 halfExtents) {
        return (axis.x > 0 ? halfExtents.x : -halfExtents.x) * axis.x + (axis.y > 0 ? halfExtents.y : -halfExtents.y) * axis.y
                + (axis.z > 0 ? halfExtents.z : -halfExtents.z) * axis.z;
    }

    private static boolean overlapsAlongAxis(Vector3 axis, Vector3 halfExtents, Vector3 a, Vector3 b, Vector3 c) {
        float da = a.dot(axis), db = b.dot(axis), dc = c.dot(axis);
        float min, max;
        if (da < db && da < dc) {
            min = da;
            max = Math.max(db, dc);
        } else if (db < dc) {
            min = db;
            max = Math.max(da, dc);
        } else {
            min = dc;
            max = Math.max(da, db);
        }
        float boxMax = extremeDot(axis, halfExtents);
        float boxMin = -boxMax;
        return !(max + INTERSECTION_EPSILON < boxMin || min - INTERSECTION_EPSILON > boxMax);
    }

    /** True if a triangle in a box's local space intersects the box. Port of BoxTriangleCollider.Intersecting. */
    static boolean intersecting(Vector3 halfExtents, Vector3 a, Vector3 b, Vector3 c) {
        float ex = halfExtents.x + INTERSECTION_EPSILON, ey = halfExtents.y + INTERSECTION_EPSILON, ez = halfExtents.z + INTERSECTION_EPSILON;
        if ((a.x > ex && b.x > ex && c.x > ex) || (a.y > ey && b.y > ey && c.y > ey) || (a.z > ez && b.z > ez && c.z > ez)
                || (a.x < -ex && b.x < -ex && c.x < -ex) || (a.y < -ey && b.y < -ey && c.y < -ey) || (a.z < -ez && b.z < -ez && c.z < -ez))
            return false;
        Vector3 ab = new Vector3().sub(b, a), ac = new Vector3().sub(c, a);
        Vector3 normal = new Vector3().cross(ab, ac);
        float d = normal.dot(a);
        if (d < 0) {
            normal.negate();
            d = -d;
        }
        if (extremeDot(normal, halfExtents) + INTERSECTION_EPSILON < d)
            return false;
        Vector3 bc = new Vector3().sub(c, b);
        Vector3 direction = new Vector3();
        for (Vector3 edge : new Vector3[]{ab, ac, bc}) {
            // The box axes have a single nonzero component, so (axis x edge) simplifies.
            if (!overlapsAlongAxis(direction.set(0, -edge.z, edge.y), halfExtents, a, b, c))
                return false;
            if (!overlapsAlongAxis(direction.set(edge.z, 0, -edge.x), halfExtents, a, b, c))
                return false;
            if (!overlapsAlongAxis(direction.set(-edge.y, edge.x, 0), halfExtents, a, b, c))
                return false;
        }
        return true;
    }

    private static void rasterizeTriangle(Triangle triangle, float cellSize, Vector3 gridOrigin, CellSet cells) {
        Vector3 gridA = new Vector3().sub(triangle.a, gridOrigin), gridB = new Vector3().sub(triangle.b, gridOrigin), gridC = new Vector3().sub(triangle.c, gridOrigin);
        Vector3 max = new Vector3().max(gridA, gridB).max(gridC).add(1e-5f, 1e-5f, 1e-5f);
        Vector3 min = new Vector3().min(gridA, gridB).min(gridC).add(-1e-5f, -1e-5f, -1e-5f);
        float inverseCellSize = 1f / cellSize;
        int startX = (int) Math.floor(min.x * inverseCellSize), endX = (int) Math.floor(max.x * inverseCellSize);
        int startY = (int) Math.floor(min.y * inverseCellSize), endY = (int) Math.floor(max.y * inverseCellSize);
        int startZ = (int) Math.floor(min.z * inverseCellSize), endZ = (int) Math.floor(max.z * inverseCellSize);
        Vector3 halfExtents = new Vector3(cellSize * 0.5f, cellSize * 0.5f, cellSize * 0.5f);
        Vector3 shiftedA = new Vector3(), shiftedB = new Vector3(), shiftedC = new Vector3(), cellOrigin = new Vector3();
        for (int i = startX; i <= endX; ++i) {
            for (int j = startY; j <= endY; ++j) {
                for (int k = startZ; k <= endZ; ++k) {
                    cellOrigin.set(cellSize * i, cellSize * j, cellSize * k).add(halfExtents);
                    shiftedA.sub(gridA, cellOrigin);
                    shiftedB.sub(gridB, cellOrigin);
                    shiftedC.sub(gridC, cellOrigin);
                    if (intersecting(halfExtents, shiftedA, shiftedB, shiftedC))
                        cells.add(i, j, k);
                }
            }
        }
    }

    private static boolean tryFloodFill(int x, int y, int z, int[] bounds, CellSet occupiedCells, CellSet newlyFilledCells, List<int[]> cellsToVisit) {
        if (x > bounds[0] || y > bounds[1] || z > bounds[2] || x < -1 || y < -1 || z < -1)
            return false; // Escaped the grid: the start wasn't inside a closed region.
        if (newlyFilledCells.contains(x, y, z) || occupiedCells.contains(x, y, z))
            return true;
        newlyFilledCells.add(x, y, z);
        cellsToVisit.add(new int[]{x, y, z - 1});
        cellsToVisit.add(new int[]{x, y, z + 1});
        cellsToVisit.add(new int[]{x, y - 1, z});
        cellsToVisit.add(new int[]{x, y + 1, z});
        cellsToVisit.add(new int[]{x - 1, y, z});
        cellsToVisit.add(new int[]{x + 1, y, z});
        return true;
    }

    private static void initiateFloodFill(int x, int y, int z, int[] bounds, CellSet occupiedCells, CellSet newlyFilledCells, List<int[]> cellsToVisit) {
        if (occupiedCells.contains(x, y, z))
            return;
        cellsToVisit.add(new int[]{x, y, z});
        while (!cellsToVisit.isEmpty()) {
            int[] cell = cellsToVisit.remove(cellsToVisit.size() - 1);
            if (!tryFloodFill(cell[0], cell[1], cell[2], bounds, occupiedCells, newlyFilledCells, cellsToVisit)) {
                cellsToVisit.clear();
                newlyFilledCells.clear();
                return;
            }
        }
        for (int[] cell : newlyFilledCells.cells)
            occupiedCells.add(cell[0], cell[1], cell[2]);
        newlyFilledCells.clear();
    }

    static Result tetrahedralize(Triangle[] triangles, float cellSize) {
        Vector3 min = new Vector3(Float.MAX_VALUE, Float.MAX_VALUE, Float.MAX_VALUE), max = new Vector3(-Float.MAX_VALUE, -Float.MAX_VALUE, -Float.MAX_VALUE);
        for (Triangle triangle : triangles) {
            min.min(triangle.a).min(triangle.b).min(triangle.c);
            max.max(triangle.a).max(triangle.b).max(triangle.c);
        }
        min.add(-cellSize, -cellSize, -cellSize);

        CellSet cells = new CellSet();
        for (Triangle triangle : triangles)
            rasterizeTriangle(triangle, cellSize, min, cells);
        if (cells.count() == 0)
            throw new IllegalArgumentException("Mesh seems to have no volume; triangle rasterization occupied no cells.");

        float inverseCellSize = 1f / cellSize;
        int[] bounds = {(int) Math.ceil(inverseCellSize * (max.x - min.x)), (int) Math.ceil(inverseCellSize * (max.y - min.y)),
                (int) Math.ceil(inverseCellSize * (max.z - min.z))};
        // Flood fill around every surface cell; cells added by the fills go at the end and aren't revisited.
        CellSet floodFilledCells = new CellSet();
        List<int[]> cellsToVisit = new ArrayList<>();
        for (int i = cells.count() - 1; i >= 0; --i) {
            int[] cell = cells.get(i);
            int x = cell[0], y = cell[1], z = cell[2];
            initiateFloodFill(x + 1, y, z, bounds, cells, floodFilledCells, cellsToVisit);
            initiateFloodFill(x - 1, y, z, bounds, cells, floodFilledCells, cellsToVisit);
            initiateFloodFill(x, y + 1, z, bounds, cells, floodFilledCells, cellsToVisit);
            initiateFloodFill(x, y - 1, z, bounds, cells, floodFilledCells, cellsToVisit);
            initiateFloodFill(x, y, z + 1, bounds, cells, floodFilledCells, cellsToVisit);
            initiateFloodFill(x, y, z - 1, bounds, cells, floodFilledCells, cellsToVisit);
        }

        CellSet vertexSpatialIndices = new CellSet();
        CellVertexIndices[] cellVertexIndices = new CellVertexIndices[cells.count()];
        for (int i = 0; i < cells.count(); ++i) {
            int[] cell = cells.get(i);
            int x = cell[0], y = cell[1], z = cell[2];
            int v000 = vertexSpatialIndices.add(x, y, z);
            int v001 = vertexSpatialIndices.add(x, y, z + 1);
            int v010 = vertexSpatialIndices.add(x, y + 1, z);
            int v011 = vertexSpatialIndices.add(x, y + 1, z + 1);
            int v100 = vertexSpatialIndices.add(x + 1, y, z);
            int v101 = vertexSpatialIndices.add(x + 1, y, z + 1);
            int v110 = vertexSpatialIndices.add(x + 1, y + 1, z);
            int v111 = vertexSpatialIndices.add(x + 1, y + 1, z + 1);
            cellVertexIndices[i] = new CellVertexIndices(v000, v001, v010, v011, v100, v101, v110, v111);
        }

        TetrahedronVertices[] tetrahedra = new TetrahedronVertices[cellVertexIndices.length * 5];
        int tetrahedronIndex = 0;
        for (CellVertexIndices c : cellVertexIndices) {
            tetrahedra[tetrahedronIndex++] = new TetrahedronVertices(c.v010, c.v111, c.v001, c.v100); // Central tetrahedron.
            tetrahedra[tetrahedronIndex++] = new TetrahedronVertices(c.v000, c.v001, c.v010, c.v100); // Origin tetrahedron.
            tetrahedra[tetrahedronIndex++] = new TetrahedronVertices(c.v010, c.v100, c.v111, c.v110);
            tetrahedra[tetrahedronIndex++] = new TetrahedronVertices(c.v010, c.v001, c.v111, c.v011);
            tetrahedra[tetrahedronIndex++] = new TetrahedronVertices(c.v101, c.v001, c.v100, c.v111);
        }

        Vector3[] vertices = new Vector3[vertexSpatialIndices.count()];
        int[][] spatial = new int[vertices.length][];
        for (int i = 0; i < vertices.length; ++i) {
            int[] index = vertexSpatialIndices.get(i);
            spatial[i] = index;
            vertices[i] = new Vector3(index[0] * cellSize + min.x, index[1] * cellSize + min.y, index[2] * cellSize + min.z);
        }
        return new Result(vertices, spatial, cellVertexIndices, tetrahedra);
    }
}
