package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.trees.Tree;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;
import org.junit.jupiter.api.Test;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HexFormat;
import java.util.List;
import java.util.Random;
import java.util.zip.GZIPInputStream;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Mesh and tree serialization against bepu (tools/bepu-reference, serialization.txt.gz): meshes built from the same
 * triangles and trees built by adding the same leaves serialize to bepu's bytes, and bepu's bytes load into meshes and
 * trees that serialize back to them. Bytes bepu leaves undefined are ignored: the empty child slots of the root of a
 * tree with fewer than two leaves (stale pool memory) and the leaves of a binned build of two or fewer leaves; bepu writes zero refine flags, as does the port.
 */
class SerializationReferenceTest {
    private record Entry(String kind, String name, String[] fields, byte[] bytes) {
    }

    private static List<Entry> readEntries() throws IOException {
        try (InputStream in = SerializationReferenceTest.class.getResourceAsStream("/bepu-reference/serialization.txt.gz")) {
            assertNotNull(in, "missing bepu-reference/serialization.txt.gz; run tools/bepu-reference");
            BufferedReader reader = new BufferedReader(new InputStreamReader(new GZIPInputStream(in), StandardCharsets.UTF_8));
            List<Entry> entries = new ArrayList<>();
            for (String line; (line = reader.readLine()) != null; ) {
                String[] f = line.split(" ; ", -1);
                entries.add(new Entry(f[0], f[1], f, HexFormat.of().parseHex(f[f.length - 1])));
            }
            return entries;
        }
    }

    private static float[] floats(String text) {
        if (text.isBlank())
            return new float[0];
        String[] tokens = text.trim().split(" ");
        float[] values = new float[tokens.length];
        for (int i = 0; i < tokens.length; ++i)
            values[i] = Float.parseFloat(tokens[i]);
        return values;
    }

    /**
     * Zeroes the bytes bepu leaves undefined in a serialized tree starting at {@code offset}; with {@code builtLeaves},
     * also the leaves of a binned build of two or fewer leaves, which bepu doesn't write (the port does, and its
     * loader rebuilds them).
     */
    private static byte[] maskTree(byte[] bytes, int offset, boolean builtLeaves) {
        byte[] masked = bytes.clone();
        ByteBuffer buffer = ByteBuffer.wrap(masked).order(ByteOrder.LITTLE_ENDIAN);
        int leafCount = buffer.getInt(offset);
        int nodeCount = (bytes.length - offset - 4 - 4 * leafCount) / 76;
        int nodes = offset + 4 + 4 * leafCount, metanodes = nodes + 64 * nodeCount;
        if (builtLeaves && leafCount <= 2)
            Arrays.fill(masked, offset + 4, nodes, (byte) 0);
        for (int c = leafCount; c < 2; ++c)
            Arrays.fill(masked, nodes + 32 * c, nodes + 32 * (c + 1), (byte) 0);
        for (int n = 0; n < nodeCount; ++n)
            assertEquals(0, buffer.getInt(metanodes + 12 * n + 8), "refine flag");
        return masked;
    }

    private static Mesh buildMesh(String[] f) {
        Vector3 scale = new Vector3();
        float[] s = floats(f[2]);
        scale.set(s[0], s[1], s[2]);
        float[] v = floats(f[3]);
        Triangle[] triangles = new Triangle[v.length / 9];
        for (int i = 0; i < triangles.length; ++i)
            triangles[i] = new Triangle(new Vector3(v[i * 9], v[i * 9 + 1], v[i * 9 + 2]), new Vector3(v[i * 9 + 3], v[i * 9 + 4], v[i * 9 + 5]),
                    new Vector3(v[i * 9 + 6], v[i * 9 + 7], v[i * 9 + 8]));
        return new Mesh(triangles, scale);
    }

    @Test
    void meshesSerializeLikeBepuAndLoadBepusBytes() throws IOException {
        int checked = 0;
        for (Entry e : readEntries()) {
            if (!e.kind.equals("mesh"))
                continue;
            Mesh built = buildMesh(e.fields);
            int treeOffset = 16 + 36 * built.triangles.length;
            byte[] expected = maskTree(e.bytes, treeOffset, true);
            assertEquals(e.bytes.length, built.getSerializedByteCount(), e.name);
            assertArrayEquals(expected, maskTree(built.serialize(), treeOffset, true), e.name + ": built mesh bytes");

            Mesh loaded = Mesh.deserialize(e.bytes);
            loaded.tree.validate();
            assertArrayEquals(Arrays.copyOf(built.tree.leaves, built.tree.leafCount), Arrays.copyOf(loaded.tree.leaves, loaded.tree.leafCount), e.name + ": leaves");
            assertEquals(built.getScale().x, loaded.getScale().x, e.name);
            assertEquals(built.getScale().z, loaded.getScale().z, e.name);
            assertArrayEquals(expected, maskTree(loaded.serialize(), treeOffset, true), e.name + ": loaded mesh bytes");
            // The loaded mesh answers queries like the built one, in the same order.
            Vector3 min = new Vector3(-4, -2, -4), max = new Vector3(3, 2, 5);
            IntList a = new IntList(), b = new IntList();
            built.tree.getOverlaps(min, max, a::add);
            loaded.tree.getOverlaps(min, max, b::add);
            assertEquals(a.count, b.count, e.name);
            for (int i = 0; i < a.count; ++i)
                assertEquals(a.get(i), b.get(i), e.name);
            ++checked;
        }
        assertEquals(6, checked);
    }

    @Test
    void treesSerializeLikeBepuAndLoadBepusBytes() throws IOException {
        int checked = 0;
        for (Entry e : readEntries()) {
            if (!e.kind.equals("tree"))
                continue;
            float[] boxes = floats(e.fields[2]);
            Tree built = new Tree(16);
            for (int i = 0; i < boxes.length / 6; ++i)
                built.add(new Vector3(boxes[i * 6], boxes[i * 6 + 1], boxes[i * 6 + 2]), new Vector3(boxes[i * 6 + 3], boxes[i * 6 + 4], boxes[i * 6 + 5]));
            byte[] expected = maskTree(e.bytes, 0, false);
            assertArrayEquals(expected, maskTree(built.serialize(), 0, false), e.name + ": built tree bytes");
            Tree loaded = Tree.deserialize(e.bytes);
            if (loaded.leafCount > 0)
                loaded.validate();
            assertEquals(built.leafCount, loaded.leafCount);
            assertEquals(built.nodeCount, loaded.nodeCount);
            assertArrayEquals(expected, maskTree(loaded.serialize(), 0, false), e.name + ": loaded tree bytes");
            ++checked;
        }
        assertEquals(4, checked);
    }

    @Test
    void roundTripsThroughBuffersAtAnOffsetAndRejectsShortData() {
        Random random = new Random(3);
        Triangle[] triangles = new Triangle[500];
        for (int i = 0; i < triangles.length; ++i) {
            Vector3 c = new Vector3(random.nextFloat() * 40, random.nextFloat() * 4, random.nextFloat() * 40);
            triangles[i] = new Triangle(new Vector3(c).add(new Vector3(1, 0, 0)), new Vector3(c), new Vector3(c).add(new Vector3(0, 0.3f, 1)));
        }
        Mesh mesh = new Mesh(triangles, new Vector3(1.5f, 2, 0.5f));
        byte[] reference = mesh.serialize();
        // A big endian buffer with other data around the mesh: the format stays little endian and positions advance.
        ByteBuffer buffer = ByteBuffer.allocate(reference.length + 12).order(ByteOrder.BIG_ENDIAN);
        buffer.putInt(7);
        mesh.serialize(buffer);
        buffer.putLong(-1);
        assertEquals(buffer.capacity(), buffer.position());
        assertEquals(ByteOrder.BIG_ENDIAN, buffer.order());
        assertArrayEquals(reference, Arrays.copyOfRange(buffer.array(), 4, 4 + reference.length));
        buffer.flip();
        assertEquals(7, buffer.getInt());
        Mesh loaded = Mesh.deserialize(buffer);
        assertEquals(-1, buffer.getLong());
        assertArrayEquals(reference, loaded.serialize());
        assertEquals(1.5f, loaded.getScale().x);

        assertThrows(IllegalArgumentException.class, () -> Mesh.deserialize(Arrays.copyOf(reference, reference.length - 1)));
        assertThrows(IllegalArgumentException.class, () -> Mesh.deserialize(new byte[10]));
        assertThrows(IllegalArgumentException.class, () -> Tree.deserialize(new byte[3]));
        assertThrows(IllegalArgumentException.class, () -> mesh.serialize(ByteBuffer.allocate(reference.length - 1)));
    }
}
