using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.IO;
using System.IO.Compression;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Text;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Trees;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;

/// <summary>
/// Runs random convex pairs through bepu's CollisionBatcher (the same path the narrow phase uses, including pair
/// flipping) and writes inputs and manifolds as text; also writes hull construction results.
/// Line format (fields separated by " ; "):
///   shapeA ; shapeB ; margin ; offsetB ; orientationA ; orientationB ; count ; normal ; contact* 
/// Shapes: "S r", "C r halfLength", "B halfWidth halfHeight halfLength", "Y r halfLength", "T ax ay az bx by bz cx cy cz",
/// "H n x0 y0 z0 ..." (hull of the points). Contacts: "ox oy oz depth featureId". Floats use round trip formatting.
/// </summary>
static class Program
{
    static readonly CultureInfo Invariant = CultureInfo.InvariantCulture;

    static string F(float f) => f.ToString("R", Invariant);
    static string V(Vector3 v) => $"{F(v.X)} {F(v.Y)} {F(v.Z)}";
    static string Q(Quaternion q) => $"{F(q.X)} {F(q.Y)} {F(q.Z)} {F(q.W)}";

    struct Callbacks : ICollisionCallbacks
    {
        public Dictionary<int, string> Results;
        /// <summary>Compound pair format: "C|N count ; ox oy oz nx ny nz depth featureId ..." (C convex, N nonconvex).</summary>
        public bool Extended;

        /// <summary>Order in which child pairs were tested (compound pairs only), as "childA childB" per pair.</summary>
        public Dictionary<int, StringBuilder> ChildOrder;

        public bool AllowCollisionTesting(int pairId, int childA, int childB)
        {
            if (ChildOrder != null)
            {
                if (!ChildOrder.TryGetValue(pairId, out var order))
                    ChildOrder[pairId] = order = new StringBuilder();
                order.Append(order.Length == 0 ? "" : " ").Append(childA).Append(' ').Append(childB);
            }
            return true;
        }

        /// <summary>Raw child manifolds (compound pairs only): "childA childB count nx ny nz (ox oy oz depth featureId)*" joined by " | ".</summary>
        public Dictionary<int, StringBuilder> ChildManifolds;

        public void OnChildPairCompleted(int pairId, int childA, int childB, ref ConvexContactManifold manifold)
        {
            if (ChildManifolds == null)
                return;
            if (!ChildManifolds.TryGetValue(pairId, out var b))
                ChildManifolds[pairId] = b = new StringBuilder();
            b.Append(b.Length == 0 ? "" : " | ").Append(childA).Append(' ').Append(childB).Append(' ').Append(manifold.Count).Append(' ').Append(V(manifold.Normal));
            for (int i = 0; i < manifold.Count; ++i)
            {
                ref var c = ref Unsafe.Add(ref manifold.Contact0, i);
                b.Append(' ').Append(V(c.Offset)).Append(' ').Append(F(c.Depth)).Append(' ').Append(c.FeatureId);
            }
        }

        public void OnPairCompleted<TManifold>(int pairId, ref TManifold manifold) where TManifold : unmanaged, IContactManifold<TManifold>
        {
            if (Extended)
            {
                var b = new StringBuilder(manifold.Convex ? "C " : "N ").Append(manifold.Count);
                for (int i = 0; i < manifold.Count; ++i)
                {
                    manifold.GetContact(i, out var offset, out var normal, out var depth, out var featureId);
                    b.Append(" ; ").Append(V(offset)).Append(' ').Append(V(normal)).Append(' ').Append(F(depth)).Append(' ').Append(featureId);
                }
                Results[pairId] = b.ToString();
                return;
            }
            if (typeof(TManifold) != typeof(ConvexContactManifold))
                throw new InvalidOperationException("Only convex pairs are generated.");
            ref var m = ref Unsafe.As<TManifold, ConvexContactManifold>(ref manifold);
            var builder = new StringBuilder();
            builder.Append(m.Count).Append(" ; ").Append(V(m.Normal));
            for (int i = 0; i < m.Count; ++i)
            {
                ref var c = ref Unsafe.Add(ref m.Contact0, i);
                builder.Append(" ; ").Append(V(c.Offset)).Append(' ').Append(F(c.Depth)).Append(' ').Append(c.FeatureId);
            }
            Results[pairId] = builder.ToString();
        }
    }

    abstract class ShapeSpec
    {
        public abstract string Text { get; }
        public abstract float Size { get; }
        /// <summary>For triangles, the local normal of the solid side (cross(ac, ab), the side rays hit); otherwise null.</summary>
        public Vector3? FrontNormal;
        /// <summary>For triangles, the local centroid.</summary>
        public Vector3 Centroid;
        public abstract void Add(ref CollisionBatcher<Callbacks> batcher, ShapeSpec other, Vector3 offsetB, Quaternion qa, Quaternion qb, float margin, int pairId);
        public abstract void AddAsB<TA>(ref CollisionBatcher<Callbacks> batcher, TA a, Vector3 offsetB, Quaternion qa, Quaternion qb, float margin, int pairId) where TA : unmanaged, IShape;
        public abstract TypedIndex AddTo(Shapes shapes);
    }

    sealed class Spec<T> : ShapeSpec where T : unmanaged, IShape
    {
        readonly T shape;
        readonly string text;
        readonly float size;
        public Spec(T shape, string text, float size) { this.shape = shape; this.text = text; this.size = size; }
        public override string Text => text;
        public override float Size => size;
        public override void Add(ref CollisionBatcher<Callbacks> batcher, ShapeSpec other, Vector3 offsetB, Quaternion qa, Quaternion qb, float margin, int pairId)
            => other.AddAsB(ref batcher, shape, offsetB, qa, qb, margin, pairId);
        public override void AddAsB<TA>(ref CollisionBatcher<Callbacks> batcher, TA a, Vector3 offsetB, Quaternion qa, Quaternion qb, float margin, int pairId)
            => batcher.Add(a, shape, offsetB, qa, qb, margin, pairId);
        public override TypedIndex AddTo(Shapes shapes) => shapes.Add(shape);
    }

    static float Range(Random r, float min, float max) => min + (float)r.NextDouble() * (max - min);

    static Vector3 RandomDirection(Random r)
    {
        while (true)
        {
            var v = new Vector3(Range(r, -1, 1), Range(r, -1, 1), Range(r, -1, 1));
            var l = v.LengthSquared();
            if (l > 1e-3f && l <= 1)
                return v / MathF.Sqrt(l);
        }
    }

    /// <summary>Shortest arc rotation taking unit vector from to unit vector to.</summary>
    static Quaternion RotationBetween(Vector3 from, Vector3 to)
    {
        var dot = Vector3.Dot(from, to);
        if (dot < -0.9999f)
        {
            var perpendicular = MathF.Abs(from.X) < 0.9f ? Vector3.Cross(from, Vector3.UnitX) : Vector3.Cross(from, Vector3.UnitY);
            return Quaternion.CreateFromAxisAngle(Vector3.Normalize(perpendicular), MathF.PI);
        }
        var axis = Vector3.Cross(from, to);
        return Quaternion.Normalize(new Quaternion(axis, 1 + dot));
    }

    static Quaternion RandomOrientation(Random r) => Quaternion.Normalize(Quaternion.CreateFromAxisAngle(RandomDirection(r), Range(r, 0, MathF.PI * 2)));

    static Vector3[] RandomHullPoints(Random r)
    {
        int count = 4 + r.Next(0, 28);
        var scale = new Vector3(Range(r, 0.3f, 1), Range(r, 0.3f, 1), Range(r, 0.3f, 1));
        var points = new Vector3[count];
        bool boxy = r.Next(3) == 0;
        for (int i = 0; i < count; ++i)
            points[i] = boxy && i < 8
                ? new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1) * scale
                : RandomDirection(r) * scale * Range(r, 0.7f, 1);
        return points;
    }

    static string PointsText(Vector3[] points)
    {
        var b = new StringBuilder("H ").Append(points.Length);
        foreach (var p in points)
            b.Append(' ').Append(V(p));
        return b.ToString();
    }

    static ShapeSpec RandomShape(char kind, Random r, BufferPool pool)
    {
        switch (kind)
        {
            case 'S': { var s = new Sphere(Range(r, 0.2f, 0.8f)); return new Spec<Sphere>(s, $"S {F(s.Radius)}", s.Radius); }
            case 'C': { var s = new Capsule(Range(r, 0.15f, 0.5f), Range(r, 0.2f, 1.6f)); return new Spec<Capsule>(s, $"C {F(s.Radius)} {F(s.HalfLength)}", s.Radius + s.HalfLength); }
            case 'B': { var s = new Box(Range(r, 0.3f, 1.6f), Range(r, 0.3f, 1.6f), Range(r, 0.3f, 1.6f)); return new Spec<Box>(s, $"B {F(s.HalfWidth)} {F(s.HalfHeight)} {F(s.HalfLength)}", new Vector3(s.HalfWidth, s.HalfHeight, s.HalfLength).Length()); }
            case 'Y': { var s = new Cylinder(Range(r, 0.2f, 0.8f), Range(r, 0.2f, 1.6f)); return new Spec<Cylinder>(s, $"Y {F(s.Radius)} {F(s.HalfLength)}", MathF.Sqrt(s.Radius * s.Radius + s.HalfLength * s.HalfLength)); }
            case 'T':
            {
                var a = RandomDirection(r) * Range(r, 0.3f, 1.2f);
                var b = RandomDirection(r) * Range(r, 0.3f, 1.2f);
                var c = RandomDirection(r) * Range(r, 0.3f, 1.2f);
                var s = new Triangle(a, b, c);
                return new Spec<Triangle>(s, $"T {V(a)} {V(b)} {V(c)}", MathF.Max(a.Length(), MathF.Max(b.Length(), c.Length())))
                {
                    FrontNormal = Vector3.Normalize(Vector3.Cross(c - a, b - a)),
                    Centroid = (a + b + c) / 3
                };
            }
            case 'H':
            {
                while (true)
                {
                    var points = RandomHullPoints(r);
                    if (!ConvexHullHelper.CreateShape(points, pool, out _, out ConvexHull hull))
                        continue;
                    hull.ComputeAngularExpansionData(out var radius, out _);
                    return new Spec<ConvexHull>(hull, PointsText(points), radius);
                }
            }
        }
        throw new ArgumentException(kind.ToString());
    }

    static void WritePairs(string path, int casesPerOrderedPair, int seed)
    {
        var pool = new BufferPool();
        var shapes = new Shapes(pool, 16);
        var registry = DefaultTypes.CreateDefaultCollisionTaskRegistry();
        var callbacks = new Callbacks { Results = new Dictionary<int, string>() };
        var batcher = new CollisionBatcher<Callbacks>(pool, shapes, registry, 1 / 60f, callbacks);
        var random = new Random(seed);
        var kinds = "SCBYTH";
        var inputs = new List<string>();
        foreach (var kindA in kinds)
        {
            foreach (var kindB in kinds)
            {
                for (int i = 0; i < casesPerOrderedPair; ++i)
                {
                    var a = RandomShape(kindA, random, pool);
                    var b = RandomShape(kindB, random, pool);
                    // Distances from deep overlap to slightly beyond the speculative margin.
                    var offsetB = RandomDirection(random) * (a.Size + b.Size) * Range(random, 0, 1.1f);
                    var qa = RandomOrientation(random);
                    var qb = RandomOrientation(random);
                    // Triangles are one sided: most of the time, put the other shape on the solid side so that the
                    // cases exercise contact generation rather than back face rejection.
                    if (a.FrontNormal.HasValue && b.FrontNormal.HasValue && random.Next(4) != 0)
                    {
                        // Two triangles: B near A's front plane, facing back at A with a small tilt.
                        var worldNormalA = Vector3.Transform(a.FrontNormal.Value, qa);
                        var tangent = Vector3.Normalize(Vector3.Cross(worldNormalA, RandomDirection(random)));
                        var centroidOffset = worldNormalA * Range(random, -0.05f, 0.25f) + tangent * Range(random, 0, 0.8f);
                        var tilt = Quaternion.CreateFromAxisAngle(RandomDirection(random), Range(random, 0, 0.3f));
                        // Rotation taking B's local front normal to -worldNormalA, then the tilt.
                        var alignB = RotationBetween(b.FrontNormal.Value, -worldNormalA);
                        var spin = Quaternion.CreateFromAxisAngle(worldNormalA, Range(random, 0, MathF.PI * 2));
                        qb = Quaternion.Normalize(Quaternion.Concatenate(Quaternion.Concatenate(alignB, spin), tilt));
                        // Place B's centroid at the offset from A's centroid.
                        offsetB = Vector3.Transform(a.Centroid, qa) + centroidOffset - Vector3.Transform(b.Centroid, qb);
                    }
                    else if ((a.FrontNormal.HasValue || b.FrontNormal.HasValue) && random.Next(4) != 0)
                    {
                        if (a.FrontNormal.HasValue && Vector3.Dot(offsetB, Vector3.Transform(a.FrontNormal.Value, qa)) < 0)
                            offsetB = -offsetB;
                        if (b.FrontNormal.HasValue && Vector3.Dot(offsetB, Vector3.Transform(b.FrontNormal.Value, qb)) > 0)
                        {
                            if (a.FrontNormal.HasValue)
                            {
                                // Both triangles: turn B around so the two front faces oppose.
                                var worldNormalB = Vector3.Transform(b.FrontNormal.Value, qb);
                                var axis = Vector3.Cross(worldNormalB, RandomDirection(random));
                                qb = Quaternion.Normalize(Quaternion.Concatenate(qb, Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis), MathF.PI)));
                            }
                            else
                            {
                                offsetB = -offsetB;
                            }
                        }
                    }
                    var margin = Range(random, 0, 0.3f);
                    int pairId = inputs.Count;
                    inputs.Add($"{a.Text} ; {b.Text} ; {F(margin)} ; {V(offsetB)} ; {Q(qa)} ; {Q(qb)}");
                    a.Add(ref batcher, b, offsetB, qa, qb, margin, pairId);
                }
            }
        }
        batcher.Flush();
        using var writer = OpenGzip(path);
        writer.WriteLine("# Generated by tools/bepu-reference from bepuphysics2; see Program.cs for the format.");
        for (int i = 0; i < inputs.Count; ++i)
            writer.WriteLine(inputs[i] + " ; " + batcher.Callbacks.Results[i]);
        Console.WriteLine($"{inputs.Count} pairs -> {path}");
    }

    /// <summary>
    /// Hull construction: "H n points ; center ; faceCount ; face0 indices , face1 indices , ... ; originalVertexMapping"
    /// (face indices are original point indices; the mapping gives the original index of each hull vertex in order).
    /// </summary>
    static void WriteHulls(string path, int count, int seed)
    {
        var pool = new BufferPool();
        var random = new Random(seed);
        using var writer = OpenGzip(path);
        writer.WriteLine("# Generated by tools/bepu-reference from bepuphysics2; see Program.cs for the format.");
        for (int i = 0; i < count; ++i)
        {
            var points = i % 4 == 3
                ? FibonacciSphere(4 + random.Next(400))
                : RandomHullPoints(random);
            ConvexHullHelper.ComputeHull(points, pool, out var hullData);
            var line = new StringBuilder(PointsText(points));
            bool created = ConvexHullHelper.CreateShape(points, hullData, pool, out var center, out var hull);
            line.Append(" ; ").Append(created ? V(center) : "none");
            int faceCount = hullData.FaceStartIndices.Allocated ? hullData.FaceStartIndices.Length : 0;
            line.Append(" ; ").Append(faceCount).Append(" ;");
            for (int f = 0; f < faceCount; ++f)
            {
                hullData.GetFace(f, out var face);
                line.Append(f == 0 ? " " : " , ");
                for (int j = 0; j < face.VertexCount; ++j)
                    line.Append(j == 0 ? "" : " ").Append(face[j]);
            }
            line.Append(" ;");
            int mappingCount = hullData.OriginalVertexMapping.Allocated ? hullData.OriginalVertexMapping.Length : 0;
            for (int j = 0; j < mappingCount; ++j)
                line.Append(' ').Append(hullData.OriginalVertexMapping[j]);
            writer.WriteLine(line.ToString());
        }
        Console.WriteLine($"{count} hulls -> {path}");
    }

    /// <summary>A shape stored in the Shapes collection, for the compound pairs.</summary>
    sealed class StoredShape
    {
        public TypedIndex Index;
        public string Text;
        public float Size;
        /// <summary>For meshes: the grid's local extent (half width) along x and z; the surface is near y = 0.</summary>
        public float GridHalfExtent;
    }

    static StoredShape StoreConvex(char kind, Random r, BufferPool pool, Shapes shapes)
    {
        var spec = RandomShape(kind, r, pool);
        var index = spec.AddTo(shapes);
        return new StoredShape { Index = index, Text = spec.Text, Size = spec.Size };
    }

    static StoredShape StoreCompound(char kind, Random r, BufferPool pool, Shapes shapes)
    {
        int childCount = 2 + r.Next(0, 4);
        pool.Take<CompoundChild>(childCount, out var children);
        var text = new StringBuilder(kind == 'K' ? "K " : "G ").Append(childCount);
        float size = 0;
        for (int i = 0; i < childCount; ++i)
        {
            var child = StoreConvex("SCBYH"[r.Next(5)], r, pool, shapes);
            var position = RandomDirection(r) * Range(r, 0, 1f);
            var orientation = RandomOrientation(r);
            children[i] = new CompoundChild(new RigidPose(position, orientation), child.Index);
            text.Append(" | ").Append(V(position)).Append(' ').Append(Q(orientation)).Append(' ').Append(child.Text);
            size = MathF.Max(size, position.Length() + child.Size);
        }
        TypedIndex index = kind == 'K' ? shapes.Add(new Compound(children)) : shapes.Add(new BigCompound(children, shapes, pool));
        return new StoredShape { Index = index, Text = text.ToString(), Size = size };
    }

    static StoredShape StoreMesh(Random r, BufferPool pool, Shapes shapes)
    {
        // Heightfield grid facing +y: cells x cells quads of two triangles, solid side up (cross(ac, ab) = +y).
        int cells = 2 + r.Next(0, 4);
        float cellSize = Range(r, 0.4f, 1.2f);
        var heights = new float[cells + 1, cells + 1];
        for (int i = 0; i <= cells; ++i)
            for (int j = 0; j <= cells; ++j)
                heights[i, j] = r.Next(3) == 0 ? 0 : Range(r, -0.3f, 0.3f);
        float half = cells * cellSize * 0.5f;
        Vector3 P(int i, int j) => new Vector3(i * cellSize - half, heights[i, j], j * cellSize - half);
        pool.Take<Triangle>(cells * cells * 2, out var triangles);
        int t = 0;
        for (int i = 0; i < cells; ++i)
        {
            for (int j = 0; j < cells; ++j)
            {
                // (a, b, c) with cross(c - a, b - a) pointing up: a = (i, j), b = (i + 1, j), c = (i, j + 1).
                triangles[t++] = new Triangle(P(i, j), P(i + 1, j), P(i, j + 1));
                triangles[t++] = new Triangle(P(i + 1, j), P(i + 1, j + 1), P(i, j + 1));
            }
        }
        var scale = r.Next(3) == 0 ? new Vector3(1) : new Vector3(Range(r, 0.6f, 1.5f), Range(r, 0.6f, 1.5f), Range(r, 0.6f, 1.5f));
        var mesh = new Mesh(triangles, scale, pool);
        var text = new StringBuilder("M ").Append(V(scale)).Append(' ').Append(triangles.Length);
        for (int i = 0; i < triangles.Length; ++i)
            text.Append(" | ").Append(V(triangles[i].A)).Append(' ').Append(V(triangles[i].B)).Append(' ').Append(V(triangles[i].C));
        return new StoredShape { Index = shapes.Add(mesh), Text = text.ToString(), Size = half * 1.5f * MathF.Max(scale.X, scale.Z), GridHalfExtent = half };
    }

    static StoredShape StoreAny(char kind, Random r, BufferPool pool, Shapes shapes) => kind switch
    {
        'K' or 'G' => StoreCompound(kind, r, pool, shapes),
        'M' => StoreMesh(r, pool, shapes),
        _ => StoreConvex(kind, r, pool, shapes)
    };

    /// <summary>
    /// Compound and mesh pairs, through the batcher's bounds tested path with velocities:
    /// "shapeA ; shapeB ; margin ; offsetB ; qa ; qb ; linearA ; angularA ; linearB ; angularB ; maximumExpansion ; order childA childB ... ; children (childA childB count normal contacts) | ... ; C|N count ; contact*"
    /// with contacts "ox oy oz nx ny nz depth featureId". Compounds: "K|G n | px py pz qx qy qz qw childShape | ...",
    /// meshes: "M sx sy sz n | ax ay az bx by bz cx cy cz | ..." (unscaled triangles).
    /// </summary>
    static void WriteCompoundPairs(string path, int casesPerOrderedPair, int seed)
    {
        var pool = new BufferPool();
        var shapes = new Shapes(pool, 16);
        var registry = DefaultTypes.CreateDefaultCollisionTaskRegistry();
        var callbacks = new Callbacks { Results = new Dictionary<int, string>(), Extended = true, ChildOrder = new Dictionary<int, StringBuilder>(), ChildManifolds = new Dictionary<int, StringBuilder>() };
        var batcher = new CollisionBatcher<Callbacks>(pool, shapes, registry, 1 / 60f, callbacks);
        var random = new Random(seed);
        var kindPairs = new List<(char, char)>();
        foreach (var convex in "SCBYTH")
            foreach (var compound in "KGM")
            {
                kindPairs.Add((convex, compound));
                kindPairs.Add((compound, convex));
            }
        foreach (var a in "KGM")
            foreach (var b in "KGM")
                kindPairs.Add((a, b));
        var inputs = new List<string>();
        // Bounds tested pairs keep pointers into the Shapes batches, so all shapes are created before any pair is added.
        var pending = new List<Action>();
        foreach (var (kindA, kindB) in kindPairs)
        {
            for (int i = 0; i < casesPerOrderedPair; ++i)
            {
                var a = StoreAny(kindA, random, pool, shapes);
                var b = StoreAny(kindB, random, pool, shapes);
                var qa = RandomOrientation(random);
                var qb = RandomOrientation(random);
                Vector3 offsetB;
                if (kindA == 'M' || kindB == 'M')
                {
                    // Put the other shape over the grid, from slightly below to above the surface.
                    var mesh = kindA == 'M' ? a : b;
                    var other = kindA == 'M' ? b : a;
                    var meshOrientation = kindA == 'M' ? qa : qb;
                    var meshScale = shapes.GetShape<Mesh>(mesh.Index.Index).Scale;
                    var local = new Vector3(Range(random, -1, 1) * mesh.GridHalfExtent * meshScale.X, Range(random, -0.3f, 0.6f) * other.Size + Range(random, -0.2f, 0.3f), Range(random, -1, 1) * mesh.GridHalfExtent * meshScale.Z);
                    var meshToOther = Vector3.Transform(local, meshOrientation);
                    offsetB = kindA == 'M' ? meshToOther : -meshToOther;
                }
                else
                {
                    offsetB = RandomDirection(random) * (a.Size + b.Size) * Range(random, 0, 1.1f);
                }
                var margin = Range(random, 0, 0.3f);
                // Angular velocity only on bepu's task A (the lower shape type), whose B rotation term differs from the port.
                var linearA = RandomDirection(random) * Range(random, 0, 3);
                var linearB = random.Next(2) == 0 ? Vector3.Zero : RandomDirection(random) * Range(random, 0, 3);
                var spin = random.Next(2) == 0 ? Vector3.Zero : RandomDirection(random) * Range(random, 0, 6);
                bool aIsTaskA = a.Index.Type <= b.Index.Type;
                var angularA = aIsTaskA ? spin : Vector3.Zero;
                var angularB = aIsTaskA ? Vector3.Zero : spin;
                var maximumExpansion = random.Next(4) == 0 ? float.MaxValue : margin;
                int pairId = inputs.Count;
                inputs.Add($"{a.Text} ; {b.Text} ; {F(margin)} ; {V(offsetB)} ; {Q(qa)} ; {Q(qb)} ; {V(linearA)} ; {V(angularA)} ; {V(linearB)} ; {V(angularB)} ; {F(maximumExpansion)}");
                var velocityA = new BodyVelocity(linearA, angularA);
                var velocityB = new BodyVelocity(linearB, angularB);
                pending.Add(() => batcher.Add(a.Index, b.Index, offsetB, qa, qb, velocityA, velocityB, margin, maximumExpansion, new PairContinuation(pairId)));
            }
        }
        foreach (var add in pending)
            add();
        batcher.Flush();
        using var writer = OpenGzip(path);
        writer.WriteLine("# Generated by tools/bepu-reference from bepuphysics2; see Program.cs for the format.");
        for (int i = 0; i < inputs.Count; ++i)
            writer.WriteLine(inputs[i] + " ; order " + (batcher.Callbacks.ChildOrder.TryGetValue(i, out var order) ? order.ToString() : "")
                + " ; children " + (batcher.Callbacks.ChildManifolds.TryGetValue(i, out var childManifolds) ? childManifolds.ToString() : "") + " ; " + batcher.Callbacks.Results[i]);
        Console.WriteLine($"{inputs.Count} compound pairs -> {path}");
    }

    /// <summary>
    /// Writes a tree's topology and bounds: nodeCount, then per node "aIndex aLeafCount aMin aMax bIndex bLeafCount bMin bMax",
    /// then per leaf "nodeIndex childIndex", then per node "parent indexInParent".
    /// </summary>
    static string DumpTree(in Tree tree)
    {
        var s = new StringBuilder();
        s.Append(tree.NodeCount);
        for (int i = 0; i < tree.NodeCount; ++i)
        {
            ref var node = ref tree.Nodes[i];
            s.Append($" {node.A.Index} {node.A.LeafCount} {V(node.A.Min)} {V(node.A.Max)} {node.B.Index} {node.B.LeafCount} {V(node.B.Min)} {V(node.B.Max)}");
        }
        for (int i = 0; i < tree.LeafCount; ++i)
            s.Append($" {tree.Leaves[i].NodeIndex} {tree.Leaves[i].ChildIndex}");
        for (int i = 0; i < tree.NodeCount; ++i)
            s.Append($" {tree.Metanodes[i].Parent} {tree.Metanodes[i].IndexInParent}");
        return s.ToString();
    }

    static string Floats(IEnumerable<float> values) => string.Join(" ", values.Select(F));

    /// <summary>
    /// Tree builds and refinements, for comparing the port's tree code node for node. Line formats (" ; " separated):
    ///   B name ; n ; leafBounds (6n: min xyz max xyz) ; tree        -- Tree.BinnedBuild over the leaves (as Mesh/BigCompound do)
    ///   R name ; n ; frames ; active(1)/static(0) ; leafBounds ; velocities (3n) ; tree ; subtreeRefinementStartIndex
    ///      -- leaves added with Tree.Add, then per frame: if active, every leaf's bounds move by its velocity (written
    ///         without refit, like the broad phase); Refine2 with the broad phase's default active/static schedule;
    ///         if active, Refit2WithCacheOptimization. This is BroadPhase.Update2's single threaded path.
    /// </summary>
    static unsafe void WriteTrees(string path, int seed)
    {
        var random = new Random(seed);
        var pool = new BufferPool();
        using var writer = OpenGzip(path);
        writer.WriteLine("# Generated by tools/bepu-reference from bepuphysics2; see Program.cs (WriteTrees) for the format.");
        float[] RandomBounds(int n, float spread, float size)
        {
            var b = new float[n * 6];
            for (int i = 0; i < n; ++i)
                for (int k = 0; k < 3; ++k)
                {
                    float c = random.NextSingle() * spread, e = random.NextSingle() * size;
                    b[i * 6 + k] = c - e;
                    b[i * 6 + 3 + k] = c + e;
                }
            return b;
        }
        void WriteBuild(string name, float[] bounds)
        {
            int n = bounds.Length / 6;
            var tree = new Tree(pool, n) { NodeCount = int.Max(1, n - 1), LeafCount = n };
            pool.Take<NodeChild>(n, out var subtrees);
            for (int i = 0; i < n; ++i)
            {
                subtrees[i].Min = new Vector3(bounds[i * 6], bounds[i * 6 + 1], bounds[i * 6 + 2]);
                subtrees[i].Max = new Vector3(bounds[i * 6 + 3], bounds[i * 6 + 4], bounds[i * 6 + 5]);
                subtrees[i].LeafCount = 1;
                subtrees[i].Index = Tree.Encode(i);
            }
            tree.BinnedBuild(subtrees, pool);
            pool.Return(ref subtrees);
            writer.WriteLine($"B {name} ; {n} ; {Floats(bounds)} ; {DumpTree(tree)}");
            tree.Dispose(pool);
        }
        foreach (var n in new[] { 3, 10, 65, 100, 257, 1000, 5000 })
            WriteBuild("random" + n, RandomBounds(n, 100, 2));
        WriteBuild("clustered2000", RandomBounds(2000, 5, 3));
        {
            // A flat 48x48 cell triangle grid, as MeshTerrainScene's tree sees it before the hills (many equal keys).
            int cells = 48;
            var b = new List<float>();
            for (int i = 0; i < cells; ++i)
                for (int j = 0; j < cells; ++j)
                    for (int t = 0; t < 2; ++t)
                        b.AddRange(new float[] { i * 1.25f - 30, 0, j * 1.25f - 30, (i + 1) * 1.25f - 30, 0, (j + 1) * 1.25f - 30 });
            WriteBuild("grid48", b.ToArray());
        }
        {
            var same = new float[300 * 6];
            for (int i = 0; i < 300; ++i)
                for (int k = 0; k < 3; ++k) { same[i * 6 + k] = -1; same[i * 6 + 3 + k] = 1; }
            WriteBuild("identical300", same);
            var line = new float[300 * 6];
            for (int i = 0; i < 300; ++i)
                for (int k = 0; k < 3; ++k) { line[i * 6 + k] = k == 0 ? i - 0.5f : -0.5f; line[i * 6 + 3 + k] = k == 0 ? i + 0.5f : 0.5f; }
            WriteBuild("line300", line);
        }

        void WriteRefine(string name, int n, int frames, bool active)
        {
            var bounds = RandomBounds(n, 100, 2);
            var velocities = new float[n * 3];
            for (int i = 0; i < velocities.Length; ++i)
                velocities[i] = (random.NextSingle() * 2 - 1) * 0.3f;
            var tree = new Tree(pool, 16);
            for (int i = 0; i < n; ++i)
                tree.Add(new BoundingBox(new Vector3(bounds[i * 6], bounds[i * 6 + 1], bounds[i * 6 + 2]), new Vector3(bounds[i * 6 + 3], bounds[i * 6 + 4], bounds[i * 6 + 5])), pool);
            var initialBounds = (float[])bounds.Clone();
            int startIndex = 0;
            for (int frame = 0; frame < frames; ++frame)
            {
                if (active)
                {
                    for (int i = 0; i < n; ++i)
                    {
                        tree.GetBoundsPointers(i, out var min, out var max);
                        var v = new Vector3(velocities[i * 3], velocities[i * 3 + 1], velocities[i * 3 + 2]);
                        *min += v;
                        *max += v;
                    }
                    BroadPhase.DefaultActiveRefinementScheduler(frame, tree, out var rootSize, out var subtreeCount, out var subtreeSize, out var usePriorityQueue);
                    tree.Refine2(rootSize, ref startIndex, subtreeCount, subtreeSize, pool, usePriorityQueue);
                    tree.Refit2WithCacheOptimization(pool);
                }
                else
                {
                    BroadPhase.DefaultStaticRefinementScheduler(frame, tree, out var rootSize, out var subtreeCount, out var subtreeSize, out var usePriorityQueue);
                    tree.Refine2(rootSize, ref startIndex, subtreeCount, subtreeSize, pool, usePriorityQueue);
                }
            }
            writer.WriteLine($"R {name} ; {n} ; {frames} ; {(active ? 1 : 0)} ; {Floats(initialBounds)} ; {Floats(velocities)} ; {DumpTree(tree)} ; {startIndex}");
            tree.Dispose(pool);
        }
        WriteRefine("static500", 500, 40, false);
        WriteRefine("static3000", 3000, 40, false);
        WriteRefine("active200", 200, 120, true);
        WriteRefine("active1500", 1500, 120, true);
        Console.WriteLine($"trees -> {path}");
    }

    /// <summary>
    /// Serialized meshes and trees for the port's byte level comparison. Lines:
    /// "mesh ; name ; scale ; triangle floats (a b c per triangle) ; hex bytes" and
    /// "tree ; name ; box floats (min max per leaf) ; hex bytes" (trees built by adding the leaves in order).
    /// </summary>
    static void WriteSerialization(string path, int seed)
    {
        var random = new Random(seed);
        var pool = new BufferPool();
        using var writer = OpenGzip(path);
        string Hex(Span<byte> bytes) => Convert.ToHexString(bytes);
        void WriteMesh(string name, Triangle[] triangles, Vector3 scale)
        {
            pool.Take<Triangle>(triangles.Length, out var buffer);
            for (int i = 0; i < triangles.Length; ++i)
                buffer[i] = triangles[i];
            var mesh = new Mesh(buffer, scale, pool);
            var bytes = new byte[mesh.GetSerializedByteCount()];
            mesh.Serialize(bytes);
            var floats = string.Join(" ", triangles.Select(t => $"{V(t.A)} {V(t.B)} {V(t.C)}"));
            writer.WriteLine($"mesh ; {name} ; {V(scale)} ; {floats} ; {Hex(bytes)}");
            mesh.Dispose(pool);
        }
        float R(float min, float max) => min + (float)random.NextDouble() * (max - min);
        Vector3 RV(float range) => new Vector3(R(-range, range), R(-range, range), R(-range, range));

        // Heightfield grid.
        {
            const int cells = 12;
            var triangles = new List<Triangle>();
            Vector3 P(int i, int j) => new Vector3(i * 1.5f - 9, MathF.Sin(i * 0.7f) * MathF.Cos(j * 0.4f), j * 1.5f - 9);
            for (int i = 0; i < cells; ++i)
                for (int j = 0; j < cells; ++j)
                {
                    triangles.Add(new Triangle(P(i, j), P(i, j + 1), P(i + 1, j)));
                    triangles.Add(new Triangle(P(i + 1, j), P(i, j + 1), P(i + 1, j + 1)));
                }
            WriteMesh("grid", triangles.ToArray(), Vector3.One);
            WriteMesh("scaled grid", triangles.ToArray(), new Vector3(2, 0.5f, -1.5f));
        }
        // Closed box.
        {
            var c = new Vector3[8];
            for (int i = 0; i < 8; ++i)
                c[i] = new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -0.5f : 0.5f, (i & 4) == 0 ? -2 : 2);
            int[] indices = { 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5 };
            var triangles = new Triangle[12];
            for (int i = 0; i < 12; ++i)
                triangles[i] = new Triangle(c[indices[3 * i]], c[indices[3 * i + 1]], c[indices[3 * i + 2]]);
            WriteMesh("box", triangles, Vector3.One);
        }
        // Triangle soup.
        {
            var triangles = new Triangle[300];
            for (int i = 0; i < triangles.Length; ++i)
            {
                var center = RV(20);
                triangles[i] = new Triangle(center + RV(1.5f), center + RV(1.5f), center + RV(1.5f));
            }
            WriteMesh("soup", triangles, Vector3.One);
        }
        WriteMesh("one", new[] { new Triangle(new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 0, 1)) }, Vector3.One);
        WriteMesh("two", new[] { new Triangle(new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 0, 1)),
            new Triangle(new Vector3(1, 0, 0), new Vector3(1, 0, 1), new Vector3(0, 0, 1)) }, new Vector3(3, 3, 3));

        void WriteTree(string name, int leafCount)
        {
            var tree = new Tree(pool, 16);
            var floats = new List<string>();
            for (int i = 0; i < leafCount; ++i)
            {
                var center = RV(30);
                var halfSize = new Vector3(R(0.1f, 2), R(0.1f, 2), R(0.1f, 2));
                var box = new BoundingBox(center - halfSize, center + halfSize);
                tree.Add(box, pool);
                floats.Add($"{V(box.Min)} {V(box.Max)}");
            }
            var bytes = new byte[tree.GetSerializedByteCount()];
            tree.Serialize(bytes);
            writer.WriteLine($"tree ; {name} ; {string.Join(" ", floats)} ; {Hex(bytes)}");
            tree.Dispose(pool);
        }
        WriteTree("added200", 200);
        WriteTree("added3", 3);
        WriteTree("added1", 1);
        WriteTree("empty", 0);
        Console.WriteLine($"serialization -> {path}");
    }

    static StreamWriter OpenGzip(string path) =>
        new StreamWriter(new GZipStream(File.Create(path), CompressionLevel.SmallestSize), new UTF8Encoding(false)) { NewLine = "\n" };

    static Vector3[] FibonacciSphere(int count)
    {
        var points = new Vector3[count];
        for (int i = 0; i < count; ++i)
        {
            float y = 1 - 2 * (i + 0.5f) / count;
            float radius = MathF.Sqrt(1 - y * y);
            float phi = i * 2.39996323f;
            points[i] = new Vector3(MathF.Cos(phi) * radius, y, MathF.Sin(phi) * radius) * 2;
        }
        return points;
    }


    struct CcdNarrowPhaseCallbacks : INarrowPhaseCallbacks
    {
        public void Initialize(Simulation simulation) { }
        public bool AllowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, ref float speculativeMargin) => a.Mobility == CollidableMobility.Dynamic || b.Mobility == CollidableMobility.Dynamic;
        public bool AllowContactGeneration(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB) => true;
        public bool ConfigureContactManifold<TManifold>(int workerIndex, CollidablePair pair, ref TManifold manifold, out PairMaterialProperties pairMaterial) where TManifold : unmanaged, IContactManifold<TManifold>
        {
            pairMaterial = new PairMaterialProperties(1, 2, new SpringSettings(30, 1));
            return true;
        }
        public bool ConfigureContactManifold(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB, ref ConvexContactManifold manifold) => true;
        public void Dispose() { }
    }

    struct CcdPoseIntegratorCallbacks : IPoseIntegratorCallbacks
    {
        public AngularIntegrationMode AngularIntegrationMode => AngularIntegrationMode.Nonconserving;
        public bool AllowSubstepsForUnconstrainedBodies => false;
        public bool IntegrateVelocityForKinematics => false;
        public void Initialize(Simulation simulation) { }
        public void PrepareForIntegration(float dt) { }
        public void IntegrateVelocity(Vector<int> bodyIndices, Vector3Wide position, QuaternionWide orientation, BodyInertiaWide localInertia, Vector<int> integrationMask, int workerIndex, Vector<float> dt, ref BodyVelocityWide velocity) { }
    }

    /// <summary>Debugging aid: fast projectiles against thin walls in bepu itself, and a direct compound sweep.</summary>
    static void CcdCheck()
    {
        var pool = new BufferPool();
        for (int scenario = 0; scenario < 4; ++scenario)
        {
            var simulation = Simulation.Create(pool, new CcdNarrowPhaseCallbacks(), new CcdPoseIntegratorCallbacks(), new SolveDescription(8, 1));
            bool meshWall = scenario >= 2;
            bool continuous = scenario % 2 == 1;
            TypedIndex projectileShape;
            BodyInertia inertia;
            if (meshWall)
            {
                pool.Take<Triangle>(2, out var triangles);
                triangles[0] = new Triangle(new Vector3(5, -5, -5), new Vector3(5, 5, -5), new Vector3(5, 5, 5));
                triangles[1] = new Triangle(new Vector3(5, -5, -5), new Vector3(5, 5, 5), new Vector3(5, -5, 5));
                simulation.Statics.Add(new StaticDescription(new Vector3(), simulation.Shapes.Add(new Mesh(triangles, Vector3.One, pool))));
                var sphere = new Sphere(0.25f);
                projectileShape = simulation.Shapes.Add(sphere);
                inertia = sphere.ComputeInertia(1);
            }
            else
            {
                simulation.Statics.Add(new StaticDescription(new Vector3(5, 0, 0), simulation.Shapes.Add(new Box(0.1f, 10, 10))));
                var builder = new CompoundBuilder(pool, simulation.Shapes, 2);
                builder.Add(new Sphere(0.25f), new RigidPose(new Vector3(0, -0.5f, 0)), 1);
                builder.Add(new Box(0.4f, 0.4f, 0.4f), new RigidPose(new Vector3(0, 0.5f, 0)), 1);
                builder.BuildDynamicCompound(out var children, out inertia, out _);
                projectileShape = simulation.Shapes.Add(new Compound(children));
                builder.Dispose();
            }
            var continuity = continuous ? ContinuousDetection.Continuous(1e-3f, 1e-3f) : ContinuousDetection.Discrete;
            var handle = simulation.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(new Vector3()), new BodyVelocity(new Vector3(300, 0, 0)), inertia,
                new CollidableDescription(projectileShape, 0.01f, continuity), 0.01f));
            float maximumX = float.MinValue;
            for (int i = 0; i < 30; ++i)
            {
                simulation.Timestep(1 / 60f);
                maximumX = Math.Max(maximumX, simulation.Bodies[handle].Pose.Position.X);
            }
            Console.WriteLine($"{(meshWall ? "sphere vs mesh wall" : "compound vs box wall")} {(continuous ? "continuous" : "discrete")}: max x {maximumX}");
            simulation.Dispose();
        }
    }


    struct AllowAllSweepFilter : ISweepFilter
    {
        public bool AllowTest(int childA, int childB) => true;
    }

    /// <summary>
    /// Random sweeps of every registered shape type pair through bepu's SweepTaskRegistry. Line format (" ; " separated):
    ///   shapeA ; shapeB ; offsetB ; orientationA ; orientationB ; linearA ; angularA ; linearB ; angularB ; maximumT ;
    ///   minimumProgression ; convergenceThreshold ; hit t0 t1 ; hitLocation ; hitNormal
    /// maximumT is 1: bepu's compound and mesh overlap finders cast the sweep displacement with the ray parameter range
    /// [0, maximumT], which only covers the whole displacement when maximumT is 1 (the port always covers it).
    /// </summary>
    static unsafe void WriteSweeps(string path, int casesPerOrderedPair, int seed)
    {
        var pool = new BufferPool();
        var shapes = new Shapes(pool, 16);
        var registry = DefaultTypes.CreateDefaultSweepTaskRegistry();
        var random = new Random(seed);
        var kinds = "SCBYTH";
        var kindPairs = new List<(char, char)>();
        foreach (var a in kinds)
            foreach (var b in kinds)
                kindPairs.Add((a, b));
        foreach (var convex in kinds)
            foreach (var compound in "KGM")
            {
                kindPairs.Add((convex, compound));
                kindPairs.Add((compound, convex));
            }
        foreach (var a in "KGM")
            foreach (var b in "KGM")
                if (a != 'M' || b != 'M')
                    kindPairs.Add((a, b));
        using var writer = OpenGzip(path);
        writer.WriteLine("# Generated by tools/bepu-reference from bepuphysics2; see Program.cs (WriteSweeps) for the format.");
        int count = 0, hits = 0;
        foreach (var (kindA, kindB) in kindPairs)
        {
            for (int i = 0; i < casesPerOrderedPair; ++i)
            {
                var a = StoreAny(kindA, random, pool, shapes);
                var b = StoreAny(kindB, random, pool, shapes);
                var qa = RandomOrientation(random);
                var qb = RandomOrientation(random);
                Vector3 offsetB, linearA, linearB;
                if (kindA == 'M' || kindB == 'M')
                {
                    // The other shape starts above the grid and moves down onto it (with some sideways motion).
                    var mesh = kindA == 'M' ? a : b;
                    var other = kindA == 'M' ? b : a;
                    var meshOrientation = kindA == 'M' ? qa : qb;
                    var meshScale = shapes.GetShape<Mesh>(mesh.Index.Index).Scale;
                    var local = new Vector3(Range(random, -0.8f, 0.8f) * mesh.GridHalfExtent * meshScale.X, other.Size * Range(random, 0.5f, 3f) + 0.3f,
                        Range(random, -0.8f, 0.8f) * mesh.GridHalfExtent * meshScale.Z);
                    var meshToOther = Vector3.Transform(local, meshOrientation);
                    offsetB = kindA == 'M' ? meshToOther : -meshToOther;
                    var down = Vector3.Transform(new Vector3(Range(random, -0.5f, 0.5f), -1, Range(random, -0.5f, 0.5f)), meshOrientation) * Range(random, 0, 1.5f) * local.Y;
                    linearA = kindA == 'M' ? Vector3.Zero : down;
                    linearB = kindA == 'M' ? down : Vector3.Zero;
                }
                else
                {
                    offsetB = RandomDirection(random) * (a.Size + b.Size) * Range(random, 0.3f, 3f);
                    // B heads roughly toward A; the random parts make some sweeps miss.
                    linearA = RandomDirection(random) * Range(random, 0, 2);
                    linearB = -offsetB * Range(random, 0, 1.5f) + RandomDirection(random) * Range(random, 0, 2);
                }
                var angularA = random.Next(2) == 0 ? Vector3.Zero : RandomDirection(random) * Range(random, 0, 8);
                var angularB = random.Next(2) == 0 ? Vector3.Zero : RandomDirection(random) * Range(random, 0, 8);
                float maximumT = 1;
                float minimumProgression = random.Next(2) == 0 ? 1e-3f : 1e-4f;
                float convergenceThreshold = random.Next(2) == 0 ? 1e-3f : 1e-5f;
                var task = registry.GetTask(a.Index.Type, b.Index.Type);
                shapes[a.Index.Type].GetShapeData(a.Index.Index, out var dataA, out _);
                shapes[b.Index.Type].GetShapeData(b.Index.Index, out var dataB, out _);
                var filter = new AllowAllSweepFilter();
                bool hit = task.Sweep(dataA, a.Index.Type, qa, new BodyVelocity(linearA, angularA), dataB, b.Index.Type, offsetB, qb, new BodyVelocity(linearB, angularB),
                    maximumT, minimumProgression, convergenceThreshold, 25, ref filter, shapes, registry, pool, out var t0, out var t1, out var hitLocation, out var hitNormal);
                writer.WriteLine($"{a.Text} ; {b.Text} ; {V(offsetB)} ; {Q(qa)} ; {Q(qb)} ; {V(linearA)} ; {V(angularA)} ; {V(linearB)} ; {V(angularB)} ; {F(maximumT)} ; "
                    + $"{F(minimumProgression)} ; {F(convergenceThreshold)} ; {(hit ? 1 : 0)} {F(t0)} {F(t1)} ; {V(hitLocation)} ; {V(hitNormal)}");
                ++count;
                if (hit)
                    ++hits;
            }
        }
        Console.WriteLine($"{count} sweeps ({hits} hits) -> {path}");
    }

    struct SweepRecorder : ISweepHitHandler
    {
        public List<string> Hits;
        public bool Closest;
        public bool AllowTest(CollidableReference collidable) => true;
        public bool AllowTest(CollidableReference collidable, int childIndex) => true;
        public void OnHit(ref float maximumT, float t, Vector3 hitLocation, Vector3 hitNormal, CollidableReference collidable)
        {
            if (Closest)
            {
                if (t >= maximumT)
                    return;
                maximumT = t;
                Hits.Clear();
            }
            Hits.Add($"{collidable.Packed} {F(t)} {V(hitLocation)} {V(hitNormal)}");
        }
        public void OnHitAtZeroT(ref float maximumT, CollidableReference collidable)
        {
            if (Closest)
            {
                maximumT = 0;
                Hits.Clear();
            }
            Hits.Add($"{collidable.Packed} Z");
        }
    }

    static void SweepTyped<TShape>(Simulation simulation, TShape shape, RigidPose pose, BodyVelocity velocity, BufferPool pool, ref SweepRecorder recorder)
        where TShape : unmanaged, IConvexShape
        => simulation.Sweep(shape, pose, velocity, 1, pool, ref recorder);

    /// <summary>
    /// Simulation.Sweep against a scene of statics and kinematic bodies of every shape type. Scene lines come first:
    /// "static ; shape ; position ; orientation" and "body ; shape ; position ; orientation" (handles in order of appearance),
    /// then "sweep ; shape ; position ; orientation ; linear ; angular ; all hits ; closest hit" with hits
    /// "packed t location normal" (or "packed Z" at t = 0) separated by " | ". maximumT is 1; the default termination
    /// conditions of Simulation.Sweep are used. The all hits handler never lowers maximumT; the closest hit handler does.
    /// </summary>
    static void WriteSimulationSweeps(string path, int sweepCount, int seed)
    {
        var pool = new BufferPool();
        var random = new Random(seed);
        var simulation = Simulation.Create(pool, new CcdNarrowPhaseCallbacks(), new CcdPoseIntegratorCallbacks(), new SolveDescription(8, 1));
        using var writer = OpenGzip(path);
        writer.WriteLine("# Generated by tools/bepu-reference from bepuphysics2; see Program.cs (WriteSimulationSweeps) for the format.");
        Vector3 RandomPosition(float extent) => new Vector3(Range(random, -extent, extent), Range(random, -extent, extent), Range(random, -extent, extent));
        foreach (var kind in "SCBYTHKGM")
        {
            for (int i = 0; i < 3; ++i)
            {
                var stored = StoreAny(kind, random, pool, simulation.Shapes);
                var pose = new RigidPose(RandomPosition(8), RandomOrientation(random));
                simulation.Statics.Add(new StaticDescription(pose, stored.Index));
                writer.WriteLine($"static ; {stored.Text} ; {V(pose.Position)} ; {Q(pose.Orientation)}");
            }
        }
        foreach (var kind in "SCBYHKG")
        {
            for (int i = 0; i < 2; ++i)
            {
                var stored = StoreAny(kind, random, pool, simulation.Shapes);
                var pose = new RigidPose(RandomPosition(8), RandomOrientation(random));
                simulation.Bodies.Add(BodyDescription.CreateKinematic(pose, new CollidableDescription(stored.Index, 0.1f), new BodyActivityDescription(-1)));
                writer.WriteLine($"body ; {stored.Text} ; {V(pose.Position)} ; {Q(pose.Orientation)}");
            }
        }
        var sweptShapes = new Shapes(pool, 16);
        int hitCount = 0;
        for (int i = 0; i < sweepCount; ++i)
        {
            var kind = "SCBYTH"[random.Next(6)];
            var stored = StoreConvex(kind, random, pool, sweptShapes);
            var pose = new RigidPose(RandomPosition(10), RandomOrientation(random));
            var linear = (RandomPosition(6) - pose.Position) * Range(random, 1, 2);
            var angular = random.Next(2) == 0 ? Vector3.Zero : RandomDirection(random) * Range(random, 0, 6);
            var velocity = new BodyVelocity(linear, angular);
            var all = new SweepRecorder { Hits = new List<string>() };
            var closest = new SweepRecorder { Hits = new List<string>(), Closest = true };
            for (int pass = 0; pass < 2; ++pass)
            {
                ref var recorder = ref pass == 0 ? ref all : ref closest;
                var index = stored.Index.Index;
                switch (kind)
                {
                    case 'S': SweepTyped(simulation, sweptShapes.GetShape<Sphere>(index), pose, velocity, pool, ref recorder); break;
                    case 'C': SweepTyped(simulation, sweptShapes.GetShape<Capsule>(index), pose, velocity, pool, ref recorder); break;
                    case 'B': SweepTyped(simulation, sweptShapes.GetShape<Box>(index), pose, velocity, pool, ref recorder); break;
                    case 'Y': SweepTyped(simulation, sweptShapes.GetShape<Cylinder>(index), pose, velocity, pool, ref recorder); break;
                    case 'T': SweepTyped(simulation, sweptShapes.GetShape<Triangle>(index), pose, velocity, pool, ref recorder); break;
                    case 'H': SweepTyped(simulation, sweptShapes.GetShape<ConvexHull>(index), pose, velocity, pool, ref recorder); break;
                }
            }
            hitCount += all.Hits.Count;
            writer.WriteLine($"sweep ; {stored.Text} ; {V(pose.Position)} ; {Q(pose.Orientation)} ; {V(linear)} ; {V(angular)} ; "
                + $"{string.Join(" | ", all.Hits)} ; {string.Join(" | ", closest.Hits)}");
        }
        Console.WriteLine($"{sweepCount} simulation sweeps ({hitCount} hits) -> {path}");
        simulation.Dispose();
    }

    struct SpinNarrowPhaseCallbacks : INarrowPhaseCallbacks
    {
        public void Initialize(Simulation simulation) { }
        public bool AllowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, ref float speculativeMargin) => a.Mobility == CollidableMobility.Dynamic || b.Mobility == CollidableMobility.Dynamic;
        public bool AllowContactGeneration(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB) => true;
        public bool ConfigureContactManifold<TManifold>(int workerIndex, CollidablePair pair, ref TManifold manifold, out PairMaterialProperties pairMaterial) where TManifold : unmanaged, IContactManifold<TManifold>
        {
            // The demo's DemoNarrowPhaseCallbacks(new SpringSettings(120, 1), maximumRecoveryVelocity: 1f), friction 1.
            pairMaterial = new PairMaterialProperties(1, 1, new SpringSettings(120, 1));
            return true;
        }
        public bool ConfigureContactManifold(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB, ref ConvexContactManifold manifold) => true;
        public void Dispose() { }
    }
    /// <summary>The demos' DemoPoseIntegratorCallbacks: gravity -10 and 0.03 linear/angular damping.</summary>
    struct GravityPoseIntegratorCallbacks : IPoseIntegratorCallbacks
    {
        Vector3Wide gravityDt;
        Vector<float> dampingDt;
        public AngularIntegrationMode AngularIntegrationMode => AngularIntegrationMode.Nonconserving;
        public bool AllowSubstepsForUnconstrainedBodies => false;
        public bool IntegrateVelocityForKinematics => false;
        public void Initialize(Simulation simulation) { }
        public void PrepareForIntegration(float dt)
        {
            gravityDt = Vector3Wide.Broadcast(new Vector3(0, -10, 0) * dt);
            dampingDt = new Vector<float>(MathF.Pow(1 - .03f, dt));
        }
        public void IntegrateVelocity(Vector<int> bodyIndices, Vector3Wide position, QuaternionWide orientation, BodyInertiaWide localInertia, Vector<int> integrationMask, int workerIndex, Vector<float> dt, ref BodyVelocityWide velocity)
        {
            velocity.Linear = (velocity.Linear + gravityDt) * dampingDt;
            velocity.Angular = velocity.Angular * dampingDt;
        }
    }

    /// <summary>
    /// Debugging aid: the spinners of bepu's ContinuousCollisionDetectionDemo (without the box rain), printing the blades'
    /// angular velocity every second and the mean blade spin while the bases are within blade reach.
    /// </summary>
    static void SpinCheck()
    {
        var pool = new BufferPool();
        var simulation = Simulation.Create(pool, new SpinNarrowPhaseCallbacks(), new GravityPoseIntegratorCallbacks(), new SolveDescription(8, 1));
        (ConstraintHandle servo, BodyHandle blade) BuildSpinner(Vector3 initialPosition, float rotationSpeed, float maximumSpeculativeMargin, ContinuousDetection continuousDetection)
        {
            var spinnerBase = simulation.Bodies.Add(BodyDescription.CreateDynamic(initialPosition, new BodyInertia { InverseMass = 1e-2f }, simulation.Shapes.Add(new Box(2, 2, 2)), 0.01f));
            var bladeShape = new Box(5, 0.01f, 1);
            var spinnerBlade = simulation.Bodies.Add(BodyDescription.CreateDynamic(initialPosition, bladeShape.ComputeInertia(1), new(simulation.Shapes.Add(bladeShape), maximumSpeculativeMargin, continuousDetection), 0.01f));
            simulation.Solver.Add(spinnerBase, spinnerBlade, new Hinge { LocalHingeAxisA = new Vector3(0, 0, 1), LocalHingeAxisB = new Vector3(0, 0, 1), LocalOffsetB = new Vector3(0, 0, -3), SpringSettings = new SpringSettings(30, 1) });
            simulation.Solver.Add(spinnerBase, spinnerBlade, new AngularAxisMotor { LocalAxisA = new Vector3(0, 0, 1), Settings = new MotorSettings(10, 1e-4f), TargetVelocity = rotationSpeed });
            return (simulation.Solver.Add(spinnerBase, new OneBodyLinearServo { ServoSettings = ServoSettings.Default, SpringSettings = new SpringSettings(30, 1) }), spinnerBlade);
        }
        var a = BuildSpinner(new Vector3(-20, 14, 0), 53, 0.2f, ContinuousDetection.Passive);
        var b = BuildSpinner(new Vector3(-10, 14, 0), 59, 0.2f, ContinuousDetection.Passive);
        var continuous = ContinuousDetection.Continuous(1e-4f, 1e-4f);
        var c = BuildSpinner(new Vector3(10, 14, 0), 53, 0.2f, continuous);
        var d = BuildSpinner(new Vector3(20, 14, 0), 59, 0.2f, continuous);
        simulation.Statics.Add(new StaticDescription(new Vector3(0, -5f, 0), simulation.Shapes.Add(new Box(300, 10, 300))));
        double time = 0;
        double sumP = 0, sumC = 0;
        int reachP = 0, reachC = 0;
        for (int frame = 0; frame < 1800; ++frame)
        {
            var servo = new OneBodyLinearServo { ServoSettings = ServoSettings.Default, SpringSettings = new SpringSettings(30, 1) };
            var leftServoTarget = new Vector3(-3.5f * (float)Math.Sin(time), 10, -5);
            var rightServoTarget = new Vector3(3.5f * (float)Math.Sin(time), 10, -5);
            servo.Target = new Vector3(-20, 0, 0) + leftServoTarget;
            simulation.Solver.ApplyDescription(a.servo, servo);
            servo.Target = new Vector3(-10, 0, 0) + rightServoTarget;
            simulation.Solver.ApplyDescription(b.servo, servo);
            servo.Target = new Vector3(10, 0, 0) + leftServoTarget;
            simulation.Solver.ApplyDescription(c.servo, servo);
            servo.Target = new Vector3(20, 0, 0) + rightServoTarget;
            simulation.Solver.ApplyDescription(d.servo, servo);
            time += 1 / 60f;
            simulation.Timestep(1 / 60f);
            var ba = simulation.Bodies[a.blade]; var bb = simulation.Bodies[b.blade]; var bc = simulation.Bodies[c.blade]; var bd = simulation.Bodies[d.blade];
            if (MathF.Abs(ba.Pose.Position.X - bb.Pose.Position.X) < 5) { ++reachP; sumP += MathF.Abs(ba.Velocity.Angular.Z) + MathF.Abs(bb.Velocity.Angular.Z); }
            if (MathF.Abs(bc.Pose.Position.X - bd.Pose.Position.X) < 5) { ++reachC; sumC += MathF.Abs(bc.Velocity.Angular.Z) + MathF.Abs(bd.Velocity.Angular.Z); }
            if (frame % 60 == 0)
                Console.WriteLine($"w {ba.Velocity.Angular.Z:F1} {bb.Velocity.Angular.Z:F1} {bc.Velocity.Angular.Z:F1} {bd.Velocity.Angular.Z:F1} f{frame} z {ba.Pose.Position.Z:F2} x {ba.Pose.Position.X:F2}/{bb.Pose.Position.X:F2}");
        }
        Console.WriteLine($"in reach: passive {reachP} frames, mean |w| {sumP / 2 / reachP:F1}; continuous {reachC} frames, mean |w| {sumC / 2 / reachC:F1}");
        simulation.Dispose();
    }

    static void Main(string[] args)
    {
        if (args.Length > 0 && args[0] == "spincheck")
        {
            SpinCheck();
            return;
        }
        if (args.Length > 0 && args[0] == "ccdcheck")
        {
            CcdCheck();
            return;
        }
        if (args.Length > 0 && args[0] == "hull")
        {
            // Debugging aid: "hull x0 y0 z0 x1 ..." prints bepu's hull vertex mapping and faces for the points.
            var values = args[1..].Select(a => float.Parse(a, Invariant)).ToArray();
            var input = new Vector3[values.Length / 3];
            for (int i = 0; i < input.Length; ++i)
                input[i] = new Vector3(values[3 * i], values[3 * i + 1], values[3 * i + 2]);
            ConvexHullHelper.ComputeHull(input, new BufferPool(), out var data);
            Console.WriteLine("mapping " + string.Join(" ", Enumerable.Range(0, data.OriginalVertexMapping.Length).Select(i => data.OriginalVertexMapping[i])));
            for (int f = 0; f < data.FaceStartIndices.Length; ++f)
            {
                data.GetFace(f, out var face);
                Console.WriteLine("face " + string.Join(" ", Enumerable.Range(0, face.VertexCount).Select(j => face[j])));
            }
            return;
        }
        var defaultDirectory = Path.Combine(AppContext.BaseDirectory, "../../../../../bepuphysics/src/test/resources/bepu-reference");
        if (args.Length > 0 && args[0] == "sweeps")
        {
            // Only the sweep reference.
            WriteSweeps(Path.Combine(args.Length > 1 ? args[1] : defaultDirectory, "sweeps.txt.gz"), 20, 5);
            return;
        }
        if (args.Length > 0 && args[0] == "simsweeps")
        {
            WriteSimulationSweeps(Path.Combine(args.Length > 1 ? args[1] : defaultDirectory, "simulation-sweeps.txt.gz"), 300, 6);
            return;
        }
        if (args.Length > 0 && args[0] == "serialize")
        {
            WriteSerialization(Path.Combine(args.Length > 1 ? args[1] : defaultDirectory, "serialization.txt.gz"), 7);
            return;
        }
        if (args.Length > 0 && args[0] == "trees")
        {
            // Only the tree reference (the other files are unchanged by it).
            WriteTrees(Path.Combine(args.Length > 1 ? args[1] : defaultDirectory, "trees.txt.gz"), 4);
            return;
        }
        // Default: the Java tests' resources.
        var outputDirectory = args.Length > 0 ? args[0] : defaultDirectory;
        Directory.CreateDirectory(outputDirectory);
        WritePairs(Path.Combine(outputDirectory, "convex-pairs.txt.gz"), 100, 1);
        WriteHulls(Path.Combine(outputDirectory, "hulls.txt.gz"), 300, 2);
        WriteCompoundPairs(Path.Combine(outputDirectory, "compound-pairs.txt.gz"), 60, 3);
        WriteTrees(Path.Combine(outputDirectory, "trees.txt.gz"), 4);
        WriteSweeps(Path.Combine(outputDirectory, "sweeps.txt.gz"), 20, 5);
        WriteSimulationSweeps(Path.Combine(outputDirectory, "simulation-sweeps.txt.gz"), 300, 6);
        WriteSerialization(Path.Combine(outputDirectory, "serialization.txt.gz"), 7);
    }
}
