using System;
using System.Linq;
using System.Numerics;
using NUnit.Framework;
using Robust.Shared.GameObjects;
using Robust.Shared.Map;
using Robust.Shared.Maths;
using Robust.Shared.Physics;
using Robust.Shared.Physics.Collision.Shapes;
using Robust.Shared.Physics.Components;
using Robust.Shared.Physics.Dynamics;
using Robust.Shared.Physics.Shapes;
using Robust.Shared.Physics.Systems;
using Robust.UnitTesting.Server;

namespace Robust.UnitTesting.Shared.Physics;

[TestFixture, TestOf(typeof(RayCastSystem))]
internal sealed class RayCast_Test
{
    private IEntityManager _entMan = default!;
    private RayCastSystem _rayCast = default!;
    private MapId _mapId;
    private EntityUid _mapUid;

    private static readonly QueryFilter Filter = new()
    {
        LayerBits = 1,
        MaskBits = 1,
    };

    public enum SensorCastKind
    {
        RayAll,
        RayClosest,
        Shape,
        ShapeClosest,
    }

    private static TestCaseData[] _rayCases =
    {
        // Ray goes through
        new(new Vector2(0f, 0.5f), Vector2.UnitY * 2f, new Vector2(0f, 1f - PhysicsConstants.PolygonRadius)),

        // Ray stops inside
        new(new Vector2(0f, 0.5f), Vector2.UnitY, new Vector2(0f, 1f - PhysicsConstants.PolygonRadius)),

        // Ray starts inside
        new(new Vector2(0f, 1.5f), Vector2.UnitY, null),

        // No hit
        new(new Vector2(0f, 0.5f), -Vector2.UnitY, null),
    };

    private static TestCaseData[] _shapeCases =
    {
        // Circle
        // - Initial overlap, reported with a fraction of 0
        new(new PhysShapeCircle(0.5f, Vector2.Zero), new Transform(Vector2.UnitY / 2f, Angle.Zero), Vector2.UnitY, null, true),

        // - Cast
        new(new PhysShapeCircle(0.5f, Vector2.Zero), new Transform(Vector2.Zero, Angle.Zero), Vector2.UnitY, new Vector2(0f, 1f - PhysicsConstants.PolygonRadius), false),

        // - Miss
        new(new PhysShapeCircle(0.5f, Vector2.Zero), new Transform(Vector2.Zero, Angle.Zero), -Vector2.UnitY, null, false),

        // Polygon
        // - Initial overlap, reported with a fraction of 0
        new(new SlimPolygon(Box2.UnitCentered), new Transform(Vector2.UnitY / 2f, Angle.Zero), Vector2.UnitY, null, true),

        // - Cast, face on face so any point along the face is valid
        new(new SlimPolygon(Box2.UnitCentered), new Transform(Vector2.Zero, Angle.Zero), Vector2.UnitY, new Vector2(0f, 1f - PhysicsConstants.PolygonRadius), false),

        // - Miss
        new(new SlimPolygon(Box2.UnitCentered), new Transform(Vector2.Zero, Angle.Zero), -Vector2.UnitY, null, false),
    };

    private static TestCaseData[] _sensorCases =
    {
        new TestCaseData(SensorCastKind.RayAll, true, false)
            .SetName("RayCast all returns hard fixtures without sensor query flag"),
        new TestCaseData(SensorCastKind.RayAll, true, true)
            .SetName("RayCast all returns hard fixtures with sensor query flag"),
        new TestCaseData(SensorCastKind.RayAll, false, false)
            .SetName("RayCast all filters sensor fixtures without sensor query flag"),
        new TestCaseData(SensorCastKind.RayAll, false, true)
            .SetName("RayCast all returns sensor fixtures with sensor query flag"),
        new TestCaseData(SensorCastKind.RayClosest, true, false)
            .SetName("RayCast closest returns hard fixtures without sensor query flag"),
        new TestCaseData(SensorCastKind.RayClosest, true, true)
            .SetName("RayCast closest returns hard fixtures with sensor query flag"),
        new TestCaseData(SensorCastKind.RayClosest, false, false)
            .SetName("RayCast closest filters sensor fixtures without sensor query flag"),
        new TestCaseData(SensorCastKind.RayClosest, false, true)
            .SetName("RayCast closest returns sensor fixtures with sensor query flag"),
        new TestCaseData(SensorCastKind.Shape, true, false)
            .SetName("ShapeCast returns hard fixtures without sensor query flag"),
        new TestCaseData(SensorCastKind.Shape, true, true)
            .SetName("ShapeCast returns hard fixtures with sensor query flag"),
        new TestCaseData(SensorCastKind.Shape, false, false)
            .SetName("ShapeCast filters sensor fixtures without sensor query flag"),
        new TestCaseData(SensorCastKind.Shape, false, true)
            .SetName("ShapeCast returns sensor fixtures with sensor query flag"),
    };

    [SetUp]
    public void Setup()
    {
        var sim = RobustServerSimulation.NewSimulation().RegisterEntitySystems(f =>
        {
            f.LoadExtraSystemType<RayCastSystem>();
        }).InitializeInstance();

        _entMan = sim.Resolve<IEntityManager>();
        _rayCast = _entMan.System<RayCastSystem>();
        (_mapUid, _mapId) = sim.CreateMap();
    }

    [Test, TestCaseSource(nameof(_rayCases))]
    public void RayCast(Vector2 origin, Vector2 direction, Vector2? point)
    {
        SetupWall();

        var hits = _rayCast.CastRayClosest(_mapId,
            origin,
            direction,
            new QueryFilter()
            {
                LayerBits = 1,
            });

        if (point == null)
        {
            Assert.That(!hits.Hit);
        }
        else
        {
            Assert.That(hits.Results.First().Point, Is.EqualTo(point.Value));
        }
    }

    [Test, TestCaseSource(nameof(_shapeCases))]
    public void ShapeCast(IPhysShape shape, Transform origin, Vector2 direction, Vector2? point, bool initialOverlap)
    {
        SetupWall();

        var hits = _rayCast.CastShape(_mapId,
            shape,
            origin,
            direction,
            new QueryFilter()
            {
                LayerBits = 1,
            },
            RayCastSystem.RayCastAllCallback);

        if (initialOverlap)
        {
            Assert.That(hits.Hit);
            Assert.That(hits.Results.First().Fraction, Is.EqualTo(0f));
        }
        else if (point == null)
        {
            Assert.That(!hits.Hit);
        }
        else
        {
            var hit = hits.Results.First().Point;
            Assert.That(hit.Y, Is.EqualTo(point.Value.Y).Within(0.0001f));
            Assert.That(hit.X, Is.EqualTo(point.Value.X).Within(0.5f));
        }
    }

    [Test, TestCaseSource(nameof(_sensorCases))]
    public void SensorFixtureCasts(SensorCastKind kind, bool hardFixture, bool includeSensors)
    {
        var target = SetupSensorFixture(hardFixture);

        var flags = QueryFlags.Dynamic | QueryFlags.Static;
        if (includeSensors)
            flags |= QueryFlags.Sensors;

        var filter = new QueryFilter
        {
            LayerBits = 1,
            Flags = flags,
        };

        var hits = CastUpwards(kind, filter);

        var expected = hardFixture || includeSensors
            ? new[] { target }
            : Array.Empty<EntityUid>();

        Assert.That(hits.Results.Select(hit => hit.Entity).ToArray(), Is.EqualTo(expected));
    }

    [Test]
    public void CastsHitOffGridEntities([Values] SensorCastKind kind)
    {
        var target = SpawnStatic(new Vector2(0.5f, 1f), new PhysShapeCircle(0.25f));

        var hits = CastUpwards(kind, new QueryFilter { LayerBits = 1 });

        Assert.That(hits.Results.Select(hit => hit.Entity).ToArray(), Is.EqualTo(new[] { target }));
    }

    [Test]
    public void ClosestHitFromLaterBroadphaseIsInMapCoordinates(
        [Values(SensorCastKind.RayClosest, SensorCastKind.ShapeClosest)] SensorCastKind kind)
    {
        var mapSystem = _entMan.System<SharedMapSystem>();

        // The map's broadphase is checked first, so this hit is found first even though it's farther away.
        SpawnStatic(new Vector2(0.5f, 2.5f), new PhysShapeCircle(0.25f));

        // Offset the grid so its local coordinates differ from map coordinates.
        var grid = mapSystem.CreateGridEntity(_mapId);
        _entMan.System<SharedTransformSystem>().SetLocalPosition(grid.Owner, new Vector2(5f, 0f));
        mapSystem.SetTile(grid, new Vector2i(-5, 1), new Tile(1));
        var closer = SpawnStatic(new Vector2(-4.5f, 1.5f), new PhysShapeCircle(0.25f), parent: grid.Owner);

        var hits = CastUpwards(kind, new QueryFilter { LayerBits = 1 });

        Assert.That(hits.Results.Select(hit => hit.Entity).ToArray(), Is.EqualTo(new[] { closer }));
        // Where the cast reaches the closer target's circle, which has a radius of 0.25.
        Assert.That(hits.Results[0].Point.X, Is.EqualTo(0.5f).Within(0.001f));
        Assert.That(hits.Results[0].Point.Y, Is.EqualTo(1.25f).Within(0.001f));
    }


    [Test]
    public void TestRayCastEdge()
    {
        var edge = SpawnStatic(new Vector2(3f, 0f), new EdgeShape(new Vector2(0f, -1f), new Vector2(0f, 1f)));

        var hits = _rayCast.CastRay(_mapId, Vector2.Zero, new Vector2(10f, 0f), Filter);

        Assert.That(hits.Results.Count, Is.EqualTo(1));
        Assert.That(hits.Results[0].Entity, Is.EqualTo(edge));
        Assert.That(hits.Results[0].Point.X, Is.EqualTo(3f).Within(0.0001f));
        Assert.That(hits.Results[0].Fraction, Is.EqualTo(0.3f).Within(0.0001f));
    }

    /// <summary>
    /// Ray starting inside a shape: all hits reports it with a fraction of 0, closest skips it.
    /// </summary>
    [Test]
    public void TestRayCastInitialOverlap([Values] bool polygon)
    {
        var inside = SpawnStatic(Vector2.Zero, polygon ? Box(1f, 1f) : new PhysShapeCircle(1f));
        var next = SpawnStatic(new Vector2(5f, 0f), Box(0.5f, 0.5f));

        var all = _rayCast.CastRay(_mapId, Vector2.Zero, new Vector2(10f, 0f), Filter);
        Assert.That(all.Results.Count, Is.EqualTo(2));
        Assert.That(all.Results[0].Entity, Is.EqualTo(inside));
        Assert.That(all.Results[0].Fraction, Is.EqualTo(0f));
        Assert.That(all.Results[1].Entity, Is.EqualTo(next));

        var closestHit = _rayCast.CastRayClosest(_mapId, Vector2.Zero, new Vector2(10f, 0f), Filter);
        Assert.That(closestHit.Results.Count, Is.EqualTo(1));
        Assert.That(closestHit.Results[0].Entity, Is.EqualTo(next));
    }

    /// <summary>
    /// Ray casts against rounded polygons go through the shape cast, check it lands on the skin.
    /// </summary>
    [Test]
    public void TestRayCastRoundedBox([Values(0f, 0.3f, -0.45f)] float y)
    {
        SpawnStatic(new Vector2(5f, 0f), Box(0.5f, 0.5f));

        var hit = _rayCast.CastRayClosest(_mapId, new Vector2(0f, y), new Vector2(10f, 0f), Filter);

        Assert.That(hit.Hit);
        Assert.That(hit.Results[0].Point.X, Is.EqualTo(4.5f - PhysicsConstants.PolygonRadius).Within(0.001f));
        Assert.That(hit.Results[0].Point.Y, Is.EqualTo(y).Within(0.001f));
    }

    /// <summary>
    /// Edges can be hit from either side.
    /// </summary>
    [Test]
    public void TestShapeCastEdge([Values] bool polygon, [Values] bool flip)
    {
        var edge = SpawnStatic(new Vector2(3f, 0f), new EdgeShape(new Vector2(0f, -1f), new Vector2(0f, 1f)));
        IPhysShape shape = polygon ? Box(0.25f, 0.25f) : new PhysShapeCircle(0.25f);

        var hits = _rayCast.CastShape(_mapId,
            shape,
            new Transform(new Vector2(flip ? 6f : 0f, 0f), 0f),
            new Vector2(flip ? -10f : 10f, 0f),
            Filter,
            RayCastSystem.RayCastAllCallback);

        var radius = 0.25f + (polygon ? PhysicsConstants.PolygonRadius : 0f);

        Assert.That(hits.Results, Has.Count.EqualTo(1));
        Assert.That(hits.Results[0].Entity, Is.EqualTo(edge));
        Assert.That(hits.Results[0].Point.X, Is.EqualTo(3f).Within(0.01f));
        Assert.That(hits.Results[0].Fraction, Is.EqualTo((3f - radius) / 10f).Within(0.002f));
    }

    /// <summary>
    /// Should hit the segment that's below the cast and not another one on the chain.
    /// </summary>
    [Test]
    public void TestShapeCastChain([Values] bool polygon, [Values(3f, -1f)] float x)
    {
        SpawnChain();
        IPhysShape shape = polygon ? Box(0.25f, 0.25f) : new PhysShapeCircle(0.25f);

        var hits = _rayCast.CastShape(_mapId,
            shape,
            new Transform(new Vector2(x, 3f), 0f),
            new Vector2(0f, -5f),
            Filter,
            RayCastSystem.RayCastAllCallback);

        var height = x > 0f ? 0f : 1f;
        var radius = 0.25f + (polygon ? PhysicsConstants.PolygonRadius : 0f);

        Assert.That(hits.Results, Has.Count.EqualTo(1));
        Assert.That(hits.Results[0].Point.X, Is.EqualTo(x).Within(0.26f));
        Assert.That(hits.Results[0].Point.Y, Is.EqualTo(height).Within(0.01f));
        Assert.That(hits.Results[0].Fraction, Is.EqualTo((3f - height - radius) / 5f).Within(0.004f));
    }

    /// <summary>
    /// Chains are one-sided.
    /// </summary>
    [Test]
    public void TestShapeCastBehindChain([Values] bool polygon, [Values(3f, -1f)] float x)
    {
        SpawnChain();
        IPhysShape shape = polygon ? Box(0.25f, 0.25f) : new PhysShapeCircle(0.25f);

        var hits = _rayCast.CastShape(_mapId,
            shape,
            new Transform(new Vector2(x, -3f), 0f),
            new Vector2(0f, 6f),
            Filter,
            RayCastSystem.RayCastAllCallback);

        Assert.That(hits.Hit, Is.False);
    }


    private RayResult CastUpwards(SensorCastKind kind, QueryFilter filter)
    {
        return kind switch
        {
            SensorCastKind.RayAll => _rayCast.CastRay(
                _mapId,
                Vector2.UnitX / 2f,
                Vector2.UnitY * 3f,
                filter),
            SensorCastKind.RayClosest => _rayCast.CastRayClosest(
                _mapId,
                Vector2.UnitX / 2f,
                Vector2.UnitY * 3f,
                filter),
            SensorCastKind.Shape => _rayCast.CastShape(
                _mapId,
                new PhysShapeCircle(0.1f),
                new Transform(Vector2.UnitX / 2f, Angle.Zero),
                Vector2.UnitY * 3f,
                filter,
                RayCastSystem.RayCastAllCallback),
            SensorCastKind.ShapeClosest => _rayCast.CastShape(
                _mapId,
                new PhysShapeCircle(0.1f),
                new Transform(Vector2.UnitX / 2f, Angle.Zero),
                Vector2.UnitY * 3f,
                filter,
                RayCastSystem.RayCastClosestCallback),
            _ => throw new ArgumentOutOfRangeException(nameof(kind), kind, null),
        };
    }

    private void SetupWall()
    {
        var mapSystem = _entMan.System<SharedMapSystem>();
        var grid = mapSystem.CreateGridEntity(_mapId);

        for (var i = 0; i < 3; i++)
        {
            mapSystem.SetTile(grid, new Vector2i(i, 0), new Tile(1));
        }

        // Spawn a wall in the middle tile.
        SpawnStatic(new Vector2(1.5f, 0.5f), Box(0.5f, 0.5f), parent: grid.Owner);

        // Rotate it to be vertical
        _entMan.System<SharedTransformSystem>().SetLocalRotation(grid.Owner, Angle.FromDegrees(90));
        _entMan.System<SharedTransformSystem>().SetLocalPosition(grid.Owner, Vector2.UnitX / 2f);
    }

    private EntityUid SetupSensorFixture(bool hard)
    {
        var mapSystem = _entMan.System<SharedMapSystem>();
        var grid = mapSystem.CreateGridEntity(_mapId);

        for (var i = 0; i < 3; i++)
        {
            mapSystem.SetTile(grid, new Vector2i(0, i), new Tile(1));
        }

        return SpawnStatic(new Vector2(0.5f, 1f), new PhysShapeCircle(0.25f), hard, grid.Owner);
    }

    private EntityUid SpawnStatic(Vector2 position, IPhysShape shape, bool hard = true, EntityUid? parent = null)
    {
        var uid = _entMan.SpawnAttachedTo(null, new EntityCoordinates(parent ?? _mapUid, position));
        var body = _entMan.AddComponent<PhysicsComponent>(uid);
        _entMan.System<FixtureSystem>().CreateFixture(uid, "fix1", new Fixture(shape, 1, 1, hard), body: body);
        _entMan.System<SharedPhysicsSystem>().SetCanCollide(uid, true, body: body);
        Assert.That(body.CanCollide);
        return uid;
    }

    private static PolygonShape Box(float halfWidth, float halfHeight)
    {
        var shape = new PolygonShape();
        shape.SetAsBox(halfWidth, halfHeight);
        return shape;
    }

    /// <summary>
    /// Going right to left the front of the chain is up, with the left side a step higher.
    /// </summary>
    private void SpawnChain()
    {
        var chain = new ChainShape();
        chain.CreateChain([new(4f, 0f), new(2f, 0f), new(0f, 1f), new(-2f, 1f), new(-4f, 1f)],
            new Vector2(6f, 0f),
            new Vector2(-6f, 1f));
        SpawnStatic(Vector2.Zero, chain);
    }
}
