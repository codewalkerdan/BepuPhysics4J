package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.constraints.Helpers;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IndexSet;
import com.codewalker.bepu.utilities.collections.IntList;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;

/**
 * Scalar port of BepuPhysics.Collidables.ConvexHullHelper: computes the convex hull of a point set (gift wrapping over
 * edges, with coplanar points merged into polygonal faces) and builds {@link ConvexHull} shapes from it.
 */
public final class ConvexHullHelper {
    private ConvexHullHelper() {
    }

    /** Raw hull output, indexing into the original point set. Port of HullData. */
    public static final class HullData {
        /** Maps hull vertex index to the index of the original point. */
        public int[] originalVertexMapping;
        /** Hull vertex indices of every face, concatenated; faces wind counterclockwise seen from outside. */
        public int[] faceVertexIndices;
        /** Start of each face in {@link #faceVertexIndices}. */
        public int[] faceStartIndices;

        public int faceCount() {
            return faceStartIndices == null ? 0 : faceStartIndices.length;
        }

        /** Returns the original point indices of a face's vertices. */
        public int[] getFace(int faceIndex) {
            int start = faceStartIndices[faceIndex];
            int end = faceIndex + 1 == faceStartIndices.length ? faceVertexIndices.length : faceStartIndices[faceIndex + 1];
            int[] face = new int[end - start];
            for (int i = 0; i < face.length; ++i)
                face[i] = originalVertexMapping[faceVertexIndices[start + i]];
            return face;
        }
    }

    private static final class EarlyFace {
        final IntList vertexIndices;
        final Vector3 normal;

        EarlyFace(Vector3 normal, IntList source) {
            this.normal = new Vector3(normal);
            vertexIndices = new IntList(Math.max(4, source.count));
            for (int i = 0; i < source.count; ++i)
                vertexIndices.add(source.get(i));
        }
    }

    private record EdgeToTest(int a, int b, Vector3 faceNormal) {
    }

    /** Edges are undirected for face counting (bepu's EdgeEndpoints equality treats (a, b) and (b, a) as equal). */
    private static long edgeKey(int a, int b) {
        int min = Math.min(a, b), max = Math.max(a, b);
        return ((long) min << 32) | (max & 0xFFFFFFFFL);
    }

    /** Scratch shared by the hull steps. */
    private static final class Context {
        final Vector3[] points;
        final float[] projectedOnX, projectedOnY;
        final int[] allowVertices;
        final float[] facePointsX, facePointsY;
        final IndexSet reducedIndicesSet;

        Context(Vector3[] points) {
            this.points = points;
            projectedOnX = new float[points.length];
            projectedOnY = new float[points.length];
            allowVertices = new int[points.length];
            facePointsX = new float[points.length];
            facePointsY = new float[points.length];
            reducedIndicesSet = new IndexSet(points.length);
        }
    }

    /**
     * Finds the face extending from the source edge that is extreme along the rotation from basisX towards basisY, and
     * collects the (allowed) points that lie on it. Returns the face normal.
     */
    private static Vector3 findExtremeFace(Context context, Vector3 basisX, Vector3 basisY, Vector3 basisOrigin, int edgeA, int edgeB,
                                           float planeEpsilon, IntList vertexIndices) {
        Vector3[] points = context.points;
        for (int i = 0; i < points.length; ++i) {
            Vector3 p = points[i];
            float tx = p.x - basisOrigin.x, ty = p.y - basisOrigin.y, tz = p.z - basisOrigin.z;
            // Protect against numerical error finding points beyond the bounding plane.
            context.projectedOnX[i] = Math.max(0, basisX.x * tx + basisX.y * ty + basisX.z * tz);
            context.projectedOnY[i] = basisY.x * tx + basisY.y * ty + basisY.z * tz;
        }
        // Most extreme point around the edge, searched in bepu's SIMD order (per lane, then across lanes; see
        // BUNDLE_WIDTH) so that ties resolve identically.
        float bestX = 1, bestY = -Float.MAX_VALUE;
        for (int lane = 0; lane < BUNDLE_WIDTH && lane < points.length; ++lane) {
            float laneX = 1, laneY = -Float.MAX_VALUE;
            for (int i = lane; i < points.length; i += BUNDLE_WIDTH) {
                float x = context.projectedOnX[i], y = context.projectedOnY[i];
                boolean ignore = context.allowVertices[i] == 0 || (x <= planeEpsilon && y <= planeEpsilon) || i == edgeA || i == edgeB;
                // The first bundle initializes the lane (ignored slots as (1, -max)); later ones must beat it.
                if (i == lane ? !ignore : !ignore && y * laneX > laneY * x) {
                    laneX = x;
                    laneY = y;
                }
            }
            if (lane == 0 || laneY * bestX > bestY * laneX) {
                bestX = laneX;
                bestY = laneY;
            }
        }
        float nx = -bestY, ny = bestX;
        float length = (float) Math.sqrt(nx * nx + ny * ny);
        if (Float.isFinite(length)) {
            nx /= length;
            ny /= length;
        } else {
            nx = 1;
            ny = 0;
        }
        Vector3 faceNormal = new Vector3(basisX).scale(nx).addScaled(basisY, ny);
        for (int i = 0; i < points.length; ++i) {
            float dot = context.projectedOnX[i] * nx + context.projectedOnY[i] * ny;
            if (dot > -planeEpsilon && context.allowVertices[i] != 0)
                vertexIndices.add(i);
        }
        return faceNormal;
    }

    private static int findNextIndexForFaceHull(float startX, float startY, float previousEdgeDirectionX, float previousEdgeDirectionY,
                                                float planeEpsilon, float[] facePointsX, float[] facePointsY, int facePointCount) {
        // Rotate the search plane around the previous edge; basisX points outward, basisY back along the previous edge.
        float basisXX = previousEdgeDirectionY, basisXY = -previousEdgeDirectionX;
        float basisYX = -previousEdgeDirectionX, basisYY = -previousEdgeDirectionY;
        float bestX = 1, bestY = Float.MAX_VALUE;
        int bestIndex = -1;
        for (int i = 0; i < facePointCount; ++i) {
            float tx = facePointsX[i] - startX, ty = facePointsY[i] - startY;
            float x = Math.max(0, tx * basisXX + ty * basisXY);
            float y = tx * basisYX + ty * basisYY;
            boolean ignore = x <= planeEpsilon && y >= -planeEpsilon;
            if (y * bestX < bestY * x && !ignore) {
                bestY = y;
                bestX = x;
                bestIndex = i;
            }
        }
        if (bestIndex == -1)
            return -1;
        float dx = bestX, dy = bestY;
        float length = (float) Math.sqrt(dx * dx + dy * dy);
        if (Float.isFinite(length)) {
            dx /= length;
            dy /= length;
        } else {
            dx = 1;
            dy = 0;
        }
        float edgeX = basisXX * dx + basisYX * dy, edgeY = basisXY * dx + basisYY * dy;
        float normalX = -edgeY, normalY = edgeX;
        // Of all points on the edge's line, take the most distant so collinear points are skipped.
        float distance = 0;
        int mostDistantIndex = -1;
        for (int i = 0; i < facePointCount; ++i) {
            float tx = facePointsX[i] - startX, ty = facePointsY[i] - startY;
            if (tx * normalX + ty * normalY > -planeEpsilon) {
                float alongEdge = tx * edgeX + ty * edgeY;
                if (alongEdge > distance) {
                    distance = alongEdge;
                    mostDistantIndex = i;
                }
            }
        }
        return mostDistantIndex == -1 ? bestIndex : mostDistantIndex;
    }

    /** Reduces a face's points to its 2D hull (counterclockwise around faceNormal); points not on the hull are disallowed. */
    private static void reduceFace(Context context, IntList faceVertexIndices, Vector3 faceNormal, float planeEpsilon, IntList reducedIndices) {
        Vector3[] points = context.points;
        int[] allowVertex = context.allowVertices;
        for (int i = faceVertexIndices.count - 1; i >= 0; --i) {
            if (allowVertex[faceVertexIndices.get(i)] == 0)
                faceVertexIndices.removeAt(i);
        }
        if (faceVertexIndices.count <= 3) {
            for (int i = 0; i < faceVertexIndices.count; ++i)
                reducedIndices.add(faceVertexIndices.get(i));
            if (faceVertexIndices.count == 3) {
                Vector3 a = points[reducedIndices.get(0)], b = points[reducedIndices.get(1)], c = points[reducedIndices.get(2)];
                Vector3 ab = new Vector3().sub(b, a), ac = new Vector3().sub(c, a);
                Vector3 uncalibratedNormal = new Vector3().cross(ab, ac);
                if (uncalibratedNormal.lengthSquared() < 1e-14f) {
                    // Degenerate triangle.
                    if (ab.lengthSquared() > 1e-14f) {
                        allowVertex[reducedIndices.get(2)] = 0;
                        reducedIndices.fastRemoveAt(2);
                    } else if (ac.lengthSquared() > 1e-14f) {
                        allowVertex[reducedIndices.get(1)] = 0;
                        reducedIndices.fastRemoveAt(1);
                    } else {
                        allowVertex[reducedIndices.get(1)] = 0;
                        allowVertex[reducedIndices.get(2)] = 0;
                        reducedIndices.count = 1;
                    }
                } else if (Vector3.dot(faceNormal, uncalibratedNormal) < 0) {
                    int temp = reducedIndices.get(0);
                    reducedIndices.set(0, reducedIndices.get(1));
                    reducedIndices.set(1, temp);
                }
            }
            return;
        }
        Vector3 basisX = new Vector3(), basisY = new Vector3();
        Helpers.buildOrthonormalBasis(faceNormal, basisX, basisY);
        float[] fx = context.facePointsX, fy = context.facePointsY;
        int facePointCount = faceVertexIndices.count;
        float centroidX = 0, centroidY = 0;
        for (int i = 0; i < facePointCount; ++i) {
            Vector3 source = points[faceVertexIndices.get(i)];
            fx[i] = Vector3.dot(basisX, source);
            fy[i] = Vector3.dot(basisY, source);
            centroidX += fx[i];
            centroidY += fy[i];
        }
        centroidX /= facePointCount;
        centroidY /= facePointCount;
        float greatestDistanceSquared = -1;
        int initialIndex = 0;
        for (int i = 0; i < facePointCount; ++i) {
            float ox = fx[i] - centroidX, oy = fy[i] - centroidY;
            float distanceSquared = ox * ox + oy * oy;
            if (greatestDistanceSquared < distanceSquared) {
                greatestDistanceSquared = distanceSquared;
                initialIndex = i;
            }
        }
        if (greatestDistanceSquared < 1e-14f) {
            // The face points are all in the same spot; treat it as degenerate.
            for (int i = 0; i < facePointCount; ++i)
                allowVertex[faceVertexIndices.get(i)] = 0;
            return;
        }
        float greatestDistance = (float) Math.sqrt(greatestDistanceSquared);
        float initialOffsetX = (fx[initialIndex] - centroidX) / greatestDistance, initialOffsetY = (fy[initialIndex] - centroidY) / greatestDistance;
        float previousEdgeDirectionX = initialOffsetY, previousEdgeDirectionY = -initialOffsetX;
        IndexSet reducedIndicesSet = context.reducedIndicesSet;
        reducedIndicesSet.clear();
        reducedIndicesSet.add(faceVertexIndices.get(initialIndex));
        reducedIndices.add(faceVertexIndices.get(initialIndex));
        int previousEndIndex = initialIndex;
        for (int i = 0; i < facePointCount; ++i) {
            int nextIndex = findNextIndexForFaceHull(fx[previousEndIndex], fy[previousEndIndex], previousEdgeDirectionX, previousEdgeDirectionY,
                    planeEpsilon, fx, fy, facePointCount);
            if (nextIndex == -1 || reducedIndicesSet.contains(faceVertexIndices.get(nextIndex))) {
                // Found a cycle. If it doesn't close at the start (numerical trouble), drop the leading tail.
                if (nextIndex >= 0) {
                    int cycleStartIndex = reducedIndices.indexOf(faceVertexIndices.get(nextIndex));
                    if (cycleStartIndex > 0) {
                        for (int j = 0; j < cycleStartIndex; ++j)
                            reducedIndicesSet.remove(reducedIndices.get(j));
                        System.arraycopy(reducedIndices.span, cycleStartIndex, reducedIndices.span, 0, reducedIndices.count - cycleStartIndex);
                        reducedIndices.count -= cycleStartIndex;
                    }
                }
                break;
            }
            reducedIndices.add(faceVertexIndices.get(nextIndex));
            reducedIndicesSet.add(faceVertexIndices.get(nextIndex));
            float dx = fx[nextIndex] - fx[previousEndIndex], dy = fy[nextIndex] - fy[previousEndIndex];
            float dl = (float) Math.sqrt(dx * dx + dy * dy);
            previousEdgeDirectionX = dx / dl;
            previousEdgeDirectionY = dy / dl;
            previousEndIndex = nextIndex;
        }
        // Points on the face that aren't on its 2D hull can't be hull vertices.
        for (int i = 0; i < faceVertexIndices.count; ++i) {
            int index = faceVertexIndices.get(i);
            if (!reducedIndicesSet.contains(index))
                allowVertex[index] = 0;
        }
    }

    private static void addFaceEdgesToTestList(IntList reducedFaceIndices, List<EdgeToTest> edgesToTest, HashMap<Long, Integer> edgeFaceCounts, Vector3 faceNormal) {
        int previousIndex = reducedFaceIndices.get(reducedFaceIndices.count - 1);
        for (int i = 0; i < reducedFaceIndices.count; ++i) {
            int a = previousIndex, b = reducedFaceIndices.get(i);
            previousIndex = b;
            long key = edgeKey(a, b);
            Integer count = edgeFaceCounts.get(key);
            if (count == null) {
                edgesToTest.add(new EdgeToTest(a, b, new Vector3(faceNormal)));
                edgeFaceCounts.put(key, 1);
            } else {
                edgeFaceCounts.put(key, count + 1);
            }
        }
    }

    /** Computes the convex hull of a point set. Port of ConvexHullHelper.ComputeHull. */
    /**
     * SIMD lane count of bepu's Vector&lt;float&gt; on x64 (AVX2). Only used to reproduce bepu's tie breaking between
     * equally good points, so hulls built from symmetric point sets come out in the same vertex order as bepu's.
     */
    static final int BUNDLE_WIDTH = 8;

    /**
     * Componentwise division, as System.Numerics does it. The builder divides where bepu divides (instead of
     * multiplying by a reciprocal) because its choices between nearly tied points depend on the last bit.
     */
    private static Vector3 divide(Vector3 v, float divisor) {
        return v.set(v.x / divisor, v.y / divisor, v.z / divisor);
    }

    public static HullData computeHull(Vector3[] points) {
        HullData hullData = new HullData();
        if (points.length == 0) {
            hullData.originalVertexMapping = new int[0];
            return hullData;
        }
        if (points.length <= 3) {
            // Too few points for a volume; at most a single triangle face.
            hullData.originalVertexMapping = new int[points.length];
            for (int i = 0; i < points.length; ++i)
                hullData.originalVertexMapping[i] = i;
            if (points.length == 3) {
                hullData.faceStartIndices = new int[]{0};
                hullData.faceVertexIndices = new int[]{0, 1, 2};
            }
            return hullData;
        }
        Vector3 centroid = new Vector3();
        for (Vector3 p : points)
            centroid.add(p);
        // Divide (as bepu does) rather than multiply by the reciprocal: the initial point is picked by distance from
        // the centroid, and symmetric inputs (e.g. box corners) tie up to rounding.
        centroid.set(centroid.x / points.length, centroid.y / points.length, centroid.z / points.length);
        // The most distant point from the centroid is on the hull. Ties are broken in bepu's SIMD order: the earliest
        // point within each of the BUNDLE_WIDTH lanes, then the earliest lane. (Bepu pads the last bundle with the
        // centroid, which can never win.) This keeps the hull's vertex order, and so its feature ids, identical.
        float bestDistanceSquared = -1;
        int initialIndex = 0;
        for (int lane = 0; lane < BUNDLE_WIDTH && lane < points.length; ++lane) {
            float laneBest = -1;
            int laneIndex = lane;
            for (int i = lane; i < points.length; i += BUNDLE_WIDTH) {
                float d = Vector3.distanceSquared(points[i], centroid);
                if (d > laneBest) {
                    laneBest = d;
                    laneIndex = i;
                }
            }
            if (laneBest > bestDistanceSquared) {
                bestDistanceSquared = laneBest;
                initialIndex = laneIndex;
            }
        }
        Vector3 initialVertex = points[initialIndex];
        Vector3 initialToCentroid = new Vector3().sub(centroid, initialVertex);
        float initialDistance = initialToCentroid.length();
        if (initialDistance < 1e-7f) {
            // All points are in the same spot.
            hullData.originalVertexMapping = new int[]{0};
            return hullData;
        }
        Context context = new Context(points);
        Vector3 initialBasisX = divide(new Vector3(initialToCentroid), initialDistance);
        Vector3 initialBasisY = new Vector3();
        Helpers.findPerpendicular(initialBasisX, initialBasisY);
        float planeEpsilon = (float) Math.sqrt(bestDistanceSquared) * 1e-4f;
        float normalCoplanarityEpsilon = 1f - 1e-6f;
        IntList rawFaceVertexIndices = new IntList(points.length);
        java.util.Arrays.fill(context.allowVertices, -1);
        Vector3 initialFaceNormal = findExtremeFace(context, initialBasisX, initialBasisY, initialVertex, initialIndex, initialIndex, planeEpsilon, rawFaceVertexIndices);
        IntList reducedFaceIndices = new IntList(points.length);
        reduceFace(context, rawFaceVertexIndices, initialFaceNormal, planeEpsilon, reducedFaceIndices);

        List<EarlyFace> faces = new ArrayList<>();
        List<EdgeToTest> edgesToTest = new ArrayList<>();
        HashMap<Long, Integer> edgeFaceCounts = new HashMap<>();
        if (reducedFaceIndices.count >= 3) {
            // The initial face is a real face.
            for (int i = 0; i < reducedFaceIndices.count; ++i) {
                int a = reducedFaceIndices.get(i == 0 ? reducedFaceIndices.count - 1 : i - 1);
                edgesToTest.add(new EdgeToTest(a, reducedFaceIndices.get(i), new Vector3(initialFaceNormal)));
            }
            faces.add(new EarlyFace(initialFaceNormal, reducedFaceIndices));
        } else if (reducedFaceIndices.count == 2) {
            // Only an edge; wind it so that the face search proceeds in the right direction.
            int a = reducedFaceIndices.get(0), b = reducedFaceIndices.get(1);
            Vector3 edgeOffset = new Vector3().sub(points[b], points[a]);
            Vector3 basisY = new Vector3().cross(edgeOffset, initialFaceNormal);
            Vector3 basisX = new Vector3().cross(edgeOffset, basisY);
            if (Vector3.dot(basisX, initialFaceNormal) > 0) {
                int temp = a;
                a = b;
                b = temp;
            }
            edgesToTest.add(new EdgeToTest(a, b, new Vector3(initialFaceNormal)));
        }

        IntList mergeScratch = new IntList(points.length);
        Vector3 basisX = new Vector3(), basisY = new Vector3(), edgeOffset = new Vector3();
        while (!edgesToTest.isEmpty()) {
            EdgeToTest edgeToTest = edgesToTest.remove(edgesToTest.size() - 1);
            Integer edgeFaceCount = edgeFaceCounts.get(edgeKey(edgeToTest.a, edgeToTest.b));
            if (edgeFaceCount != null && edgeFaceCount >= 2)
                continue; // Already has both faces.
            Vector3 edgeA = points[edgeToTest.a];
            edgeOffset.sub(points[edgeToTest.b], edgeA);
            basisY.cross(edgeOffset, edgeToTest.faceNormal);
            basisX.cross(edgeOffset, basisY);
            divide(basisX, basisX.length());
            divide(basisY, basisY.length());
            rawFaceVertexIndices.clear();
            Vector3 faceNormal = findExtremeFace(context, basisX, basisY, edgeA, edgeToTest.a, edgeToTest.b, planeEpsilon, rawFaceVertexIndices);
            reducedFaceIndices.clear();
            reduceFace(context, rawFaceVertexIndices, faceNormal, planeEpsilon, reducedFaceIndices);
            if (reducedFaceIndices.count < 3)
                continue; // Degenerate face; its points were disallowed.

            boolean mergedFace = false;
            for (EarlyFace face : faces) {
                if (Vector3.dot(face.normal, faceNormal) > normalCoplanarityEpsilon) {
                    // Coplanar with an existing face: merge the two and reduce again.
                    mergeScratch.clear();
                    for (int j = 0; j < reducedFaceIndices.count; ++j)
                        mergeScratch.add(reducedFaceIndices.get(j));
                    for (int j = 0; j < face.vertexIndices.count; ++j) {
                        int vertexIndex = face.vertexIndices.get(j);
                        if (context.allowVertices[vertexIndex] != 0 && !reducedFaceIndices.contains(vertexIndex))
                            mergeScratch.add(vertexIndex);
                    }
                    face.vertexIndices.clear();
                    reduceFace(context, mergeScratch, faceNormal, planeEpsilon, face.vertexIndices);
                    mergedFace = true;
                    break;
                }
            }
            if (!mergedFace) {
                faces.add(new EarlyFace(faceNormal, reducedFaceIndices));
                addFaceEdgesToTestList(reducedFaceIndices, edgesToTest, edgeFaceCounts, faceNormal);
            }
            // Faces that contain newly disallowed vertices are invalid; remove them and requeue their surviving edges.
            int deletedFaceCount = 0;
            for (int i = 0; i < faces.size(); ++i) {
                EarlyFace face = faces.get(i);
                boolean deletedFace = false;
                for (int j = 0; j < face.vertexIndices.count; ++j) {
                    if (context.allowVertices[face.vertexIndices.get(j)] == 0) {
                        ++deletedFaceCount;
                        deletedFace = true;
                        break;
                    }
                }
                if (deletedFace) {
                    for (int j = 0; j < face.vertexIndices.count; ++j) {
                        int previousIndex = face.vertexIndices.get(j == 0 ? face.vertexIndices.count - 1 : j - 1);
                        int nextIndex = face.vertexIndices.get(j);
                        if (edgeFaceCounts.containsKey(edgeKey(nextIndex, previousIndex))
                                && context.allowVertices[nextIndex] != 0 && context.allowVertices[previousIndex] != 0)
                            edgesToTest.add(new EdgeToTest(nextIndex, previousIndex, new Vector3(face.normal)));
                    }
                } else if (deletedFaceCount > 0) {
                    faces.set(i - deletedFaceCount, face);
                }
            }
            for (int i = 0; i < deletedFaceCount; ++i)
                faces.remove(faces.size() - 1);
        }

        // Compact: hull vertices are numbered in order of first appearance in the faces.
        int totalIndexCount = 0;
        for (EarlyFace face : faces)
            totalIndexCount += face.vertexIndices.count;
        hullData.faceStartIndices = new int[faces.size()];
        hullData.faceVertexIndices = new int[totalIndexCount];
        int[] originalToHull = new int[points.length];
        java.util.Arrays.fill(originalToHull, -1);
        IntList hullToOriginal = new IntList(points.length);
        int nextStartIndex = 0;
        for (int i = 0; i < faces.size(); ++i) {
            IntList source = faces.get(i).vertexIndices;
            hullData.faceStartIndices[i] = nextStartIndex;
            for (int j = 0; j < source.count; ++j) {
                int originalVertexIndex = source.get(j);
                if (originalToHull[originalVertexIndex] < 0) {
                    originalToHull[originalVertexIndex] = hullToOriginal.count;
                    hullToOriginal.add(originalVertexIndex);
                }
                hullData.faceVertexIndices[nextStartIndex + j] = originalToHull[originalVertexIndex];
            }
            nextStartIndex += source.count;
        }
        hullData.originalVertexMapping = hullToOriginal.toArray();
        return hullData;
    }

    /** Signed volume of the tetrahedron (origin, a, b, c). Port of MeshInertiaHelper.ComputeTetrahedronVolume. */
    static float computeTetrahedronVolume(Vector3 a, Vector3 b, Vector3 c) {
        // dot(cross(b, a), c) / 6
        float crossX = b.y * a.z - b.z * a.y, crossY = b.z * a.x - b.x * a.z, crossZ = b.x * a.y - b.y * a.x;
        return (1f / 6f) * (crossX * c.x + crossY * c.y + crossZ * c.z);
    }

    /**
     * Builds a hull shape from the points and their hull data. Returns null if the hull has no volume. The shape's points
     * are recentered on the hull's center of mass, which is written to {@code center}.
     */
    public static ConvexHull createShape(Vector3[] points, HullData hullData, Vector3 center) {
        center.setZero();
        if (hullData.faceCount() == 0)
            return null;
        float volume = 0;
        Vector3 centroidSum = new Vector3();
        for (int faceIndex = 0; faceIndex < hullData.faceCount(); ++faceIndex) {
            int[] face = hullData.getFace(faceIndex);
            for (int subtriangleIndex = 2; subtriangleIndex < face.length; ++subtriangleIndex) {
                Vector3 a = points[face[0]], b = points[face[subtriangleIndex - 1]], c = points[face[subtriangleIndex]];
                float volumeContribution = computeTetrahedronVolume(a, b, c);
                volume += volumeContribution;
                centroidSum.x += (a.x + b.x + c.x) * volumeContribution;
                centroidSum.y += (a.y + b.y + c.y) * volumeContribution;
                centroidSum.z += (a.z + b.z + c.z) * volumeContribution;
            }
        }
        divide(centroidSum, volume * 4);
        if (!centroidSum.isFinite() || hullData.faceCount() == 2)
            return null; // Flat (two faces back to back) or empty.
        center.set(centroidSum);

        ConvexHull hull = new ConvexHull();
        hull.points = new Vector3[hullData.originalVertexMapping.length];
        for (int i = 0; i < hull.points.length; ++i)
            hull.points[i] = new Vector3().sub(points[hullData.originalVertexMapping[i]], center);
        hull.faceToVertexIndicesStart = hullData.faceStartIndices.clone();
        hull.faceVertexIndices = hullData.faceVertexIndices.clone();
        int faceCount = hull.faceToVertexIndicesStart.length;
        hull.boundingPlaneNormals = new Vector3[faceCount];
        hull.boundingPlaneOffsets = new float[faceCount];
        Vector3 previousOffset = new Vector3(), offset = new Vector3(), crossScratch = new Vector3();
        for (int i = 0; i < faceCount; ++i) {
            int start = hull.faceStart(i), count = hull.faceVertexCount(i);
            // Sum of the fan's triangle normals: robust to nearly collinear vertices.
            Vector3 faceNormal = new Vector3();
            Vector3 facePivot = hull.points[hull.faceVertexIndices[start]];
            previousOffset.sub(hull.points[hull.faceVertexIndices[start + 1]], facePivot);
            for (int j = 2; j < count; ++j) {
                offset.sub(hull.points[hull.faceVertexIndices[start + j]], facePivot);
                faceNormal.add(crossScratch.cross(previousOffset, offset));
                previousOffset.set(offset);
            }
            divide(faceNormal, faceNormal.length());
            hull.boundingPlaneNormals[i] = faceNormal;
            hull.boundingPlaneOffsets[i] = Vector3.dot(facePivot, faceNormal);
        }
        return hull;
    }

    /** Computes the hull of the points and builds a shape from it, or returns null if the points have no volume. */
    public static ConvexHull createShape(Vector3[] points, Vector3 center) {
        return createShape(points, computeHull(points), center);
    }
}
