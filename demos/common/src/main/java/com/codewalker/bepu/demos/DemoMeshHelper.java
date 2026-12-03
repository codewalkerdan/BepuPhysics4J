package com.codewalker.bepu.demos;

import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Vector3;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

/** Port of bepu's Demos.DemoMeshHelper: builds the meshes the demo scenes use. */
public final class DemoMeshHelper {
    private DemoMeshHelper() {
    }

    /** Computes the vertex at grid coordinates (x, y) of a deformed plane. */
    @FunctionalInterface
    public interface Deformer {
        Vector3 vertex(int x, int y);
    }

    /** A width x height grid of vertices from the deformer, two triangles per cell (same winding as bepu). */
    public static Triangle[] createDeformedPlaneTriangles(int width, int height, Deformer deformer) {
        Vector3[] vertices = new Vector3[width * height];
        for (int i = 0; i < width; ++i)
            for (int j = 0; j < height; ++j)
                vertices[width * j + i] = deformer.vertex(i, j);
        int quadWidth = width - 1, quadHeight = height - 1;
        Triangle[] triangles = new Triangle[quadWidth * quadHeight * 2];
        for (int i = 0; i < quadWidth; ++i) {
            for (int j = 0; j < quadHeight; ++j) {
                int triangleIndex = (j * quadWidth + i) * 2;
                Vector3 v00 = vertices[width * j + i], v01 = vertices[width * j + i + 1];
                Vector3 v10 = vertices[width * (j + 1) + i], v11 = vertices[width * (j + 1) + i + 1];
                triangles[triangleIndex] = new Triangle(v00, v01, v10);
                triangles[triangleIndex + 1] = new Triangle(v01, v11, v10);
            }
        }
        return triangles;
    }

    public static Mesh createDeformedPlane(int width, int height, Deformer deformer, Vector3 scaling) {
        return new Mesh(createDeformedPlaneTriangles(width, height, deformer), scaling);
    }

    /** A flat disc of triangles around the origin in the XZ plane. */
    public static Mesh createFan(int triangleCount, float radius, Vector3 scaling) {
        float anglePerTriangle = 2 * (float) Math.PI / triangleCount;
        Triangle[] triangles = new Triangle[triangleCount];
        for (int i = 0; i < triangleCount; ++i) {
            float firstAngle = i * anglePerTriangle;
            float secondAngle = ((i + 1) % triangleCount) * anglePerTriangle;
            triangles[i] = new Triangle(new Vector3(radius * (float) StrictMath.cos(firstAngle), 0, radius * (float) StrictMath.sin(firstAngle)),
                    new Vector3(radius * (float) StrictMath.cos(secondAngle), 0, radius * (float) StrictMath.sin(secondAngle)), new Vector3());
        }
        return new Mesh(triangles, scaling);
    }

    /**
     * Reads the triangles of a Wavefront OBJ resource on the classpath, fanning faces into triangles like bepu's
     * DemoContentBuilder.MeshBuilder.
     */
    public static Triangle[] loadObjTriangles(String resource) {
        InputStream stream = DemoMeshHelper.class.getResourceAsStream(resource);
        if (stream == null)
            throw new IllegalArgumentException("Missing resource " + resource);
        List<Vector3> vertices = new ArrayList<>();
        List<Triangle> triangles = new ArrayList<>();
        try (BufferedReader reader = new BufferedReader(new InputStreamReader(stream, StandardCharsets.UTF_8))) {
            String line;
            while ((line = reader.readLine()) != null) {
                String[] parts = line.trim().split("\\s+");
                if (parts.length == 0)
                    continue;
                if (parts[0].equals("v")) {
                    vertices.add(new Vector3(Float.parseFloat(parts[1]), Float.parseFloat(parts[2]), Float.parseFloat(parts[3])));
                } else if (parts[0].equals("f")) {
                    int[] indices = new int[parts.length - 1];
                    for (int i = 1; i < parts.length; ++i) {
                        int index = Integer.parseInt(parts[i].split("/")[0]);
                        indices[i - 1] = index < 0 ? vertices.size() + index : index - 1;
                    }
                    for (int i = 2; i < indices.length; ++i)
                        triangles.add(new Triangle(vertices.get(indices[0]), vertices.get(indices[i - 1]), vertices.get(indices[i])));
                }
            }
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
        return triangles.toArray(new Triangle[0]);
    }

    public static Mesh loadModel(String resource, Vector3 scaling) {
        return new Mesh(loadObjTriangles(resource), scaling);
    }
}
