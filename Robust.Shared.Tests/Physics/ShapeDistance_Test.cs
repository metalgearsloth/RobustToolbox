// Partially ported from Box2D v3 (test/test_distance.c, test/test_shape.c).
// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

using System.Numerics;
using NUnit.Framework;
using Robust.Shared.Maths;
using Robust.Shared.Physics;
using Robust.Shared.Physics.Collision;
using Robust.Shared.Physics.Collision.Shapes;
using Robust.Shared.Physics.Shapes;
using Robust.Shared.Physics.Systems;

namespace Robust.Shared.Tests.Physics;

[TestFixture, TestOf(typeof(ShapeDistance))]
internal sealed class ShapeDistance_Test
{
    private const float FltEpsilon = PhysicsConstants.FloatEpsilon;

    private static readonly Vector2[] Box =
    {
        new(-1f, -1f),
        new(1f, -1f),
        new(1f, 1f),
        new(-1f, 1f),
    };

    private static readonly Vector2[] Segment =
    {
        new(2f, -1f),
        new(2f, 1f),
    };

    [Test]
    public void TestShapeDistance()
    {
        var input = new ShapeDistanceInput
        {
            ProxyA = ShapeProxy.Make(Box, 0f),
            ProxyB = ShapeProxy.Make(Segment, 0f),
            Transform = Robust.Shared.Physics.Transform.Empty,
            UseRadii = false,
        };

        var cache = new SimplexCache();
        var output = ShapeDistance.Compute(in input, ref cache);

        Assert.That(output.Distance, Is.EqualTo(1f).Within(FltEpsilon));
        Assert.That(output.Normal.X, Is.EqualTo(1f).Within(FltEpsilon));
    }

    [Test]
    public void TestShapeDistanceOverlap()
    {
        var input = new ShapeDistanceInput
        {
            ProxyA = ShapeProxy.Make(Box, 0f),
            ProxyB = ShapeProxy.Make(Segment, 0f),
            Transform = new Transform(new Vector2(-2f, 0f), 0f),
            UseRadii = false,
        };

        var cache = new SimplexCache();
        var output = ShapeDistance.Compute(in input, ref cache);

        Assert.That(output.Distance, Is.EqualTo(0f));
    }

    [Test]
    public void TestShapeCast()
    {
        var input = new ShapeCastPairInput
        {
            ProxyA = ShapeProxy.Make(Box, 0f),
            ProxyB = ShapeProxy.Make(Segment, 0f),
            Transform = Robust.Shared.Physics.Transform.Empty,
            TranslationB = new Vector2(-2f, 0f),
            MaxFraction = 1f,
        };

        var output = ShapeDistance.Cast(in input);

        Assert.That(output.Hit);
        Assert.That(output.Fraction, Is.EqualTo(0.5f).Within(0.005f));
    }

    /// <summary>
    /// Box2D RayCastShapeTest.
    /// </summary>
    [Test]
    public void TestRayCastShapes()
    {
        var input = new RayCastInput
        {
            Origin = new Vector2(-4f, 0f),
            Translation = new Vector2(8f, 0f),
            MaxFraction = 1f,
        };

        var circle = RayCastSystem.RayCastCircle(input, new PhysShapeCircle(1f, new Vector2(1f, 0f)));
        Assert.That(circle.Hit);
        Assert.That(circle.Normal.X, Is.EqualTo(-1f).Within(FltEpsilon));
        Assert.That(circle.Normal.Y, Is.EqualTo(0f).Within(FltEpsilon));
        Assert.That(circle.Fraction, Is.EqualTo(0.5f).Within(FltEpsilon));

        var box = RayCastSystem.RayCastPolygon(input, new Polygon(new Box2(-1f, -1f, 1f, 1f)));
        Assert.That(box.Hit);
        Assert.That(box.Normal.X, Is.EqualTo(-1f).Within(FltEpsilon));
        Assert.That(box.Normal.Y, Is.EqualTo(0f).Within(FltEpsilon));
        Assert.That(box.Fraction, Is.EqualTo(3f / 8f).Within(FltEpsilon));

        var segment = RayCastSystem.RayCastSegment(input, new Vector2(0f, 1f), new Vector2(0f, -1f), true);
        Assert.That(segment.Hit);
        Assert.That(segment.Normal.X, Is.EqualTo(-1f).Within(FltEpsilon));
        Assert.That(segment.Normal.Y, Is.EqualTo(0f).Within(FltEpsilon));
        Assert.That(segment.Fraction, Is.EqualTo(0.5f).Within(FltEpsilon));
    }

    /// <summary>
    /// Polygon far from its origin, the ray math is shifted to the first vertex.
    /// </summary>
    [Test]
    public void TestRayCastFarPolygon()
    {
        var offset = new Vector2(10000f, -5000f);
        var input = new RayCastInput
        {
            Origin = offset + new Vector2(-4f, 0.25f),
            Translation = new Vector2(8f, 0f),
            MaxFraction = 1f,
        };

        var box = RayCastSystem.RayCastPolygon(input, new Polygon(new Box2(-1f, -1f, 1f, 1f).Translated(offset)));
        Assert.That(box.Hit);
        Assert.That(box.Fraction, Is.EqualTo(3f / 8f).Within(0.0001f));
        Assert.That(box.Point.X, Is.EqualTo(offset.X - 1f).Within(0.01f));
    }
}
