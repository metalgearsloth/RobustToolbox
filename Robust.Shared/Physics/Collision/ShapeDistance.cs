// Ported from Box2D v3 (distance.c b2ShapeDistance / b2ShapeCast).
// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

using System;
using System.Numerics;
using System.Runtime.CompilerServices;
using Robust.Shared.Maths;
using Robust.Shared.Physics.Systems;
using Robust.Shared.Utility;

namespace Robust.Shared.Physics.Collision;

/// <summary>
/// Convex point cloud with a radius.
/// </summary>
internal struct ShapeProxy
{
    public FixedArray8<Vector2> Points;
    public int Count;
    public float Radius;

    public static ShapeProxy Make(ReadOnlySpan<Vector2> points, float radius)
    {
        var proxy = new ShapeProxy
        {
            Count = Math.Min(points.Length, PhysicsConstants.MaxPolygonVertices),
            Radius = radius,
        };

        points[..proxy.Count].CopyTo(proxy.Points.AsSpan);
        return proxy;
    }

    public static ShapeProxy Make(Vector2 point, float radius)
    {
        var proxy = new ShapeProxy
        {
            Count = 1,
            Radius = radius,
        };

        proxy.Points[0] = point;
        return proxy;
    }

    public static ShapeProxy Make(Vector2 point1, Vector2 point2, float radius)
    {
        var proxy = new ShapeProxy
        {
            Count = 2,
            Radius = radius,
        };

        proxy.Points[0] = point1;
        proxy.Points[1] = point2;
        return proxy;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static int FindSupport(ReadOnlySpan<Vector2> points, Vector2 direction)
    {
        var bestIndex = 0;
        var bestValue = Vector2.Dot(points[0], direction);

        for (var i = 1; i < points.Length; i++)
        {
            var value = Vector2.Dot(points[i], direction);

            if (value > bestValue)
            {
                bestIndex = i;
                bestValue = value;
            }
        }

        return bestIndex;
    }
}

internal struct ShapeDistanceInput
{
    public ShapeProxy ProxyA;
    public ShapeProxy ProxyB;

    /// <summary>
    /// Transform of B in A's frame.
    /// </summary>
    public Transform Transform;

    public bool UseRadii;
}

internal struct ShapeDistanceOutput
{
    /// <summary>
    /// Closest point on A, in A's frame.
    /// </summary>
    public Vector2 PointA;

    /// <summary>
    /// Closest point on B, in A's frame.
    /// </summary>
    public Vector2 PointB;

    /// <summary>
    /// A to B normal in A's frame. Invalid if distance is zero.
    /// </summary>
    public Vector2 Normal;

    /// <summary>
    /// Zero if overlapped.
    /// </summary>
    public float Distance;

    public int Iterations;
}

internal struct ShapeCastPairInput
{
    public ShapeProxy ProxyA;
    public ShapeProxy ProxyB;

    /// <summary>
    /// Transform of B in A's frame.
    /// </summary>
    public Transform Transform;

    /// <summary>
    /// Translation of B in A's frame.
    /// </summary>
    public Vector2 TranslationB;

    /// <summary>
    /// The fraction of the translation to consider, typically 1.
    /// </summary>
    public float MaxFraction;
}

/// <summary>
/// GJK distance and conservative advancement shape cast. Runs in A's frame.
/// </summary>
internal static class ShapeDistance
{
    private const int MaxIterations = 20;

    private struct SimplexVertex
    {
        public Vector2 WA;
        public Vector2 WB;

        /// <summary>
        /// WA - WB
        /// </summary>
        public Vector2 W;

        public float A;
        public int IndexA;
        public int IndexB;
    }

    private struct Simplex
    {
        public SimplexVertex V1, V2, V3;
        public int Count;
    }

    private static Simplex MakeSimplex(in SimplexCache cache, ReadOnlySpan<Vector2> pointsA, ReadOnlySpan<Vector2> pointsB)
    {
        DebugTools.Assert(cache.Count <= 3);
        var s = new Simplex
        {
            Count = cache.Count,
        };

        for (var i = 0; i < s.Count; i++)
        {
            ref var v = ref GetVertex(ref s, i);

            unsafe
            {
                v.IndexA = cache.IndexA[i];
                v.IndexB = cache.IndexB[i];
            }

            v.WA = pointsA[v.IndexA];
            v.WB = pointsB[v.IndexB];
            v.W = v.WA - v.WB;

            // invalid
            v.A = -1f;
        }

        // If the cache is empty or invalid ...
        if (s.Count == 0)
        {
            ref var v = ref s.V1;
            v.IndexA = 0;
            v.IndexB = 0;
            v.WA = pointsA[0];
            v.WB = pointsB[0];
            v.W = v.WA - v.WB;
            v.A = 1f;
            s.Count = 1;
        }

        return s;
    }

    private static void WriteCache(in Simplex simplex, ref SimplexCache cache)
    {
        cache.Count = (ushort) simplex.Count;
        cache.Metric = 0f;

        unsafe
        {
            if (simplex.Count > 0)
            {
                cache.IndexA[0] = (byte) simplex.V1.IndexA;
                cache.IndexB[0] = (byte) simplex.V1.IndexB;
            }

            if (simplex.Count > 1)
            {
                cache.IndexA[1] = (byte) simplex.V2.IndexA;
                cache.IndexB[1] = (byte) simplex.V2.IndexB;
            }

            if (simplex.Count > 2)
            {
                cache.IndexA[2] = (byte) simplex.V3.IndexA;
                cache.IndexB[2] = (byte) simplex.V3.IndexB;
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static ref SimplexVertex GetVertex(ref Simplex s, int index)
    {
        switch (index)
        {
            case 0:
                return ref s.V1;
            case 1:
                return ref s.V2;
            default:
                return ref s.V3;
        }
    }

    private static void ComputeWitnessPoints(in Simplex s, out Vector2 a, out Vector2 b)
    {
        switch (s.Count)
        {
            case 1:
                a = s.V1.WA;
                b = s.V1.WB;
                break;
            case 2:
                a = s.V1.A * s.V1.WA + s.V2.A * s.V2.WA;
                b = s.V1.A * s.V1.WB + s.V2.A * s.V2.WB;
                break;
            case 3:
                a = s.V1.A * s.V1.WA + s.V2.A * s.V2.WA + s.V3.A * s.V3.WA;
                b = a;
                break;
            default:
                DebugTools.Assert(false);
                a = Vector2.Zero;
                b = Vector2.Zero;
                break;
        }
    }

    /// <summary>
    /// Solves a line segment using barycentric coordinates.
    /// </summary>
    /// <returns>A non-unit vector that points towards the origin.</returns>
    private static Vector2 SolveSimplex2(ref Simplex s)
    {
        var w1 = s.V1.W;
        var w2 = s.V2.W;
        var e12 = w2 - w1;

        // w1 region
        var d12_2 = -Vector2.Dot(w1, e12);
        if (d12_2 <= 0f)
        {
            // a2 <= 0, so we clamp it to 0
            s.V1.A = 1f;
            s.Count = 1;
            return -w1;
        }

        // w2 region
        var d12_1 = Vector2.Dot(w2, e12);
        if (d12_1 <= 0f)
        {
            // a1 <= 0, so we clamp it to 0
            s.V2.A = 1f;
            s.Count = 1;
            s.V1 = s.V2;
            return -w2;
        }

        // Must be in e12 region.
        var invD12 = 1f / (d12_1 + d12_2);
        s.V1.A = d12_1 * invD12;
        s.V2.A = d12_2 * invD12;
        s.Count = 2;
        return Vector2Helpers.Cross(Vector2Helpers.Cross(w1 + w2, e12), e12);
    }

    private static Vector2 SolveSimplex3(ref Simplex s)
    {
        var w1 = s.V1.W;
        var w2 = s.V2.W;
        var w3 = s.V3.W;

        // Edge12
        var e12 = w2 - w1;
        var d12_1 = Vector2.Dot(w2, e12);
        var d12_2 = -Vector2.Dot(w1, e12);

        // Edge13
        var e13 = w3 - w1;
        var d13_1 = Vector2.Dot(w3, e13);
        var d13_2 = -Vector2.Dot(w1, e13);

        // Edge23
        var e23 = w3 - w2;
        var d23_1 = Vector2.Dot(w3, e23);
        var d23_2 = -Vector2.Dot(w2, e23);

        // Triangle123
        var n123 = Vector2Helpers.Cross(e12, e13);

        var d123_1 = n123 * Vector2Helpers.Cross(w2, w3);
        var d123_2 = n123 * Vector2Helpers.Cross(w3, w1);
        var d123_3 = n123 * Vector2Helpers.Cross(w1, w2);

        // w1 region
        if (d12_2 <= 0f && d13_2 <= 0f)
        {
            s.V1.A = 1f;
            s.Count = 1;
            return -w1;
        }

        // e12
        if (d12_1 > 0f && d12_2 > 0f && d123_3 <= 0f)
        {
            var invD12 = 1f / (d12_1 + d12_2);
            s.V1.A = d12_1 * invD12;
            s.V2.A = d12_2 * invD12;
            s.Count = 2;
            return Vector2Helpers.Cross(Vector2Helpers.Cross(w1 + w2, e12), e12);
        }

        // e13
        if (d13_1 > 0f && d13_2 > 0f && d123_2 <= 0f)
        {
            var invD13 = 1f / (d13_1 + d13_2);
            s.V1.A = d13_1 * invD13;
            s.V3.A = d13_2 * invD13;
            s.Count = 2;
            s.V2 = s.V3;
            return Vector2Helpers.Cross(Vector2Helpers.Cross(w1 + w3, e13), e13);
        }

        // w2 region
        if (d12_1 <= 0f && d23_2 <= 0f)
        {
            s.V2.A = 1f;
            s.Count = 1;
            s.V1 = s.V2;
            return -w2;
        }

        // w3 region
        if (d13_1 <= 0f && d23_1 <= 0f)
        {
            s.V3.A = 1f;
            s.Count = 1;
            s.V1 = s.V3;
            return -w3;
        }

        // e23
        if (d23_1 > 0f && d23_2 > 0f && d123_1 <= 0f)
        {
            var invD23 = 1f / (d23_1 + d23_2);
            s.V2.A = d23_1 * invD23;
            s.V3.A = d23_2 * invD23;
            s.Count = 2;
            s.V1 = s.V3;
            return Vector2Helpers.Cross(Vector2Helpers.Cross(w2 + w3, e23), e23);
        }

        // Must be in triangle123
        var invD123 = 1f / (d123_1 + d123_2 + d123_3);
        s.V1.A = d123_1 * invD123;
        s.V2.A = d123_2 * invD123;
        s.V3.A = d123_3 * invD123;
        s.Count = 3;

        // No search direction
        return Vector2.Zero;
    }

    /// <summary>
    /// Closest points between two convex point clouds using GJK.
    /// https://box2d.org/files/ErinCatto_GJK_GDC2010.pdf
    /// </summary>
    public static ShapeDistanceOutput Compute(in ShapeDistanceInput input, ref SimplexCache cache)
    {
        DebugTools.Assert(input.ProxyA.Count > 0 && input.ProxyB.Count > 0);
        DebugTools.Assert(input.ProxyA.Radius >= 0f && input.ProxyB.Radius >= 0f);

        var output = new ShapeDistanceOutput();

        // Copy once, indexing through in would copy every access.
        var proxyA = input.ProxyA;
        var pointsA = proxyA.Points.AsSpan[..proxyA.Count];

        // ProxyB in frame A to avoid transforms in the main loop.
        var localProxyB = input.ProxyB;
        var pointsB = localProxyB.Points.AsSpan[..localProxyB.Count];
        var transform = input.Transform;

        for (var i = 0; i < pointsB.Length; i++)
        {
            pointsB[i] = Physics.Transform.Mul(transform, pointsB[i]);
        }

        var simplex = MakeSimplex(in cache, pointsA, pointsB);
        var nonUnitNormal = Vector2.Zero;

        // Vertices of the last simplex so we can check for duplicates and prevent cycling.
        Span<int> saveA = stackalloc int[3];
        Span<int> saveB = stackalloc int[3];

        var iteration = 0;

        while (iteration < MaxIterations)
        {
            var saveCount = simplex.Count;

            for (var i = 0; i < saveCount; i++)
            {
                ref var saved = ref GetVertex(ref simplex, i);
                saveA[i] = saved.IndexA;
                saveB[i] = saved.IndexB;
            }

            Vector2 d;

            switch (simplex.Count)
            {
                case 1:
                    d = -simplex.V1.W;
                    break;
                case 2:
                    d = SolveSimplex2(ref simplex);
                    break;
                case 3:
                    d = SolveSimplex3(ref simplex);
                    break;
                default:
                    DebugTools.Assert(false);
                    d = Vector2.Zero;
                    break;
            }

            // 3 points means the origin is in the triangle, overlap.
            if (simplex.Count == 3)
            {
                ComputeWitnessPoints(in simplex, out output.PointA, out output.PointB);
                return output;
            }

            // Ensure the search direction is numerically fit.
            if (d.LengthSquared() < PhysicsConstants.FloatEpsilon * PhysicsConstants.FloatEpsilon)
            {
                // The origin is probably contained by a line segment or triangle so must return overlap due to
                // invalid normal.
                ComputeWitnessPoints(in simplex, out output.PointA, out output.PointB);
                return output;
            }

            nonUnitNormal = d;

            // support = support(a, d) - support(b, -d)
            ref var vertex = ref GetVertex(ref simplex, simplex.Count);
            vertex.IndexA = ShapeProxy.FindSupport(pointsA, d);
            vertex.WA = pointsA[vertex.IndexA];
            vertex.IndexB = ShapeProxy.FindSupport(pointsB, -d);
            vertex.WB = pointsB[vertex.IndexB];
            vertex.W = vertex.WA - vertex.WB;

            // Iteration count is equated to the number of support point calls.
            iteration++;

            // Duplicate support points is the main termination criteria.
            var duplicate = false;

            for (var i = 0; i < saveCount; i++)
            {
                if (vertex.IndexA == saveA[i] && vertex.IndexB == saveB[i])
                {
                    duplicate = true;
                    break;
                }
            }

            if (duplicate)
                break;

            simplex.Count++;
        }

        var normal = Vector2.Normalize(nonUnitNormal);
        ComputeWitnessPoints(in simplex, out var localPointA, out var localPointB);
        output.Normal = normal;
        output.Distance = Vector2.Distance(localPointA, localPointB);
        output.PointA = localPointA;
        output.PointB = localPointB;
        output.Iterations = iteration;

        WriteCache(in simplex, ref cache);

        if (input.UseRadii)
        {
            var radiusA = proxyA.Radius;
            var radiusB = localProxyB.Radius;
            output.Distance = MathF.Max(0f, output.Distance - radiusA - radiusB);

            // Keep closest points on perimeter even if overlapped, this way the points move smoothly.
            output.PointA += radiusA * normal;
            output.PointB -= radiusB * normal;
        }

        return output;
    }

    /// <summary>
    /// Linear shape cast of B moving and A fixed using conservative advancement.
    /// Runs in A's frame so the hit point and normal are in A's frame.
    /// </summary>
    public static CastOutput Cast(in ShapeCastPairInput input)
    {
        const float linearSlop = PhysicsConstants.LinearSlop;
        var totalRadius = input.ProxyA.Radius + input.ProxyB.Radius;
        var target = MathF.Max(linearSlop, totalRadius - linearSlop);
        var tolerance = 0.25f * linearSlop;

        DebugTools.Assert(target > tolerance);

        var cache = new SimplexCache();
        var fraction = 0f;

        var distanceInput = new ShapeDistanceInput
        {
            ProxyA = input.ProxyA,
            ProxyB = input.ProxyB,
            Transform = input.Transform,
            UseRadii = false,
        };

        var delta2 = input.TranslationB;
        var output = new CastOutput();

        for (var iteration = 0; iteration < MaxIterations; iteration++)
        {
            output.Iterations++;

            var distanceOutput = Compute(in distanceInput, ref cache);

            if (distanceOutput.Distance < target + tolerance)
            {
                output.Hit = true;

                if (iteration == 0)
                {
                    // Initial overlap, use a common point
                    var c1 = distanceOutput.PointA + input.ProxyA.Radius * distanceOutput.Normal;
                    var c2 = distanceOutput.PointB - input.ProxyB.Radius * distanceOutput.Normal;
                    output.Point = Vector2.Lerp(c1, c2, 0.5f);
                    return output;
                }

                // Regular hit
                DebugTools.Assert(distanceOutput.Distance > 0f);
                output.Fraction = fraction;
                output.Point = distanceOutput.PointA + input.ProxyA.Radius * distanceOutput.Normal;
                output.Normal = distanceOutput.Normal;
                return output;
            }

            DebugTools.Assert(distanceOutput.Distance > 0f);

            // Are the shapes approaching each other
            var denominator = Vector2.Dot(delta2, distanceOutput.Normal);

            if (denominator >= 0f)
            {
                // Miss
                return output;
            }

            // Advance sweep
            fraction += (target - distanceOutput.Distance) / denominator;

            if (fraction >= input.MaxFraction)
            {
                // Miss
                return output;
            }

            distanceInput.Transform.Position = input.Transform.Position + fraction * delta2;
        }

        // Failure!
        return output;
    }
}
