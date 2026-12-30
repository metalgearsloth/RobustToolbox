using System;
using System.Numerics;
using Robust.Shared.GameObjects;
using Robust.Shared.Maths;
using Robust.Shared.Physics.Collision;
using Robust.Shared.Physics.Collision.Shapes;
using Robust.Shared.Physics.Dynamics;
using Robust.Shared.Physics.Shapes;
using Robust.Shared.Utility;

namespace Robust.Shared.Physics.Systems;

public sealed partial class RayCastSystem
{
    /*
     * This is really "geometry and friends" as it has all the private methods.
     */

    #region Callbacks

    /// <summary>
    /// Returns every entity from the callback, including ones the cast started inside of with a fraction of 0.
    /// </summary>
    public static float RayCastAllCallback(FixtureProxy proxy, Vector2 point, Vector2 normal, float fraction, ref RayResult result)
    {
        result.Results.Add(new RayHit(proxy.Entity, normal, fraction)
        {
            Point = point,
        });
        return 1f;
    }

    /// <summary>
    /// Gets the closest entity from the callback, ignoring ones the cast started inside of.
    /// </summary>
    public static float RayCastClosestCallback(FixtureProxy proxy, Vector2 point, Vector2 normal, float fraction, ref RayResult result)
    {
        // Ignore initial overlap
        if (fraction == 0f)
            return -1f;

        if (result.Results.Count > 0)
        {
            var best = result.Results[0].Fraction;

            if (best <= fraction)
                return best;

            result.Results.Clear();
        }

        result.Results.Add(new RayHit(proxy.Entity, normal, fraction)
        {
            Point = point,
        });

        return fraction;
    }

    #endregion

    #region Raycast

    private CastOutput RayCastShape(RayCastInput input, IPhysShape shape, int childIndex, Transform transform)
    {
        var localInput = input;
        localInput.Origin = Physics.Transform.InvTransformPoint(transform, input.Origin);
        localInput.Translation = Quaternion2D.InvRotateVector(transform.Quaternion2D, input.Translation);

        CastOutput output;

        switch (shape)
        {
            case PhysShapeCircle circle:
                output = RayCastCircle(localInput, circle);
                break;
            case PolygonShape polyShape:
                output = RayCastPolygon(localInput, (Polygon) polyShape);
                break;
            case Polygon poly:
                output = RayCastPolygon(localInput, poly);
                break;
            case SlimPolygon slim:
                output = RayCastPolygon(localInput, new Polygon(slim));
                break;
            case EdgeShape edge:
                output = RayCastSegment(localInput, edge.Vertex1, edge.Vertex2, edge.OneSided);
                break;
            case ChainShape chain:
                GetChainSegment(chain, childIndex, out var v1, out var v2);
                output = RayCastSegment(localInput, v1, v2, true);
                break;
            default:
                return new CastOutput();
        }

        output.Point = Physics.Transform.Mul(transform, output.Point);
        output.Normal = Quaternion2D.RotateVector(transform.Quaternion2D, output.Normal);
        return output;
    }

    private static void GetChainSegment(ChainShape chain, int childIndex, out Vector2 v1, out Vector2 v2)
    {
        v1 = chain.Vertices[childIndex];
        v2 = chain.Vertices[childIndex + 1];
    }

    /// <summary>
    /// This callback is invoked upon every AABB collision.
    /// </summary>
    private static float RayCastCallback(RayCastInput input, FixtureProxy proxy, ref WorldRayCastContext worldContext)
    {
        if ((proxy.Fixture.CollisionLayer & worldContext.Filter.MaskBits) == 0 && (proxy.Fixture.CollisionMask & worldContext.Filter.LayerBits) == 0)
        {
            return input.MaxFraction;
        }

        if ((worldContext.Filter.Flags & QueryFlags.Sensors) == 0x0 && !proxy.Fixture.Hard)
        {
            return input.MaxFraction;
        }

        if (worldContext.Filter.IsIgnored?.Invoke(proxy.Entity) == true)
        {
            return input.MaxFraction;
        }

        var transform = worldContext.Physics.GetLocalPhysicsTransform(proxy.Entity);

        // Re-center on the body so the per-shape cast stays in float precision far from the origin.
        var basePos = transform.Position;
        var localInput = input;
        localInput.Origin -= basePos;
        transform.Position = Vector2.Zero;

        var output = worldContext.System.RayCastShape(localInput, proxy.Fixture.Shape, proxy.ChildIndex, transform);

        if (output.Hit)
        {
            var fraction = worldContext.fcn(proxy, output.Point + basePos, output.Normal, output.Fraction, ref worldContext.Result);

            // The callback may return -1 to skip this shape
            if (0f <= fraction && fraction <= 1f)
                worldContext.Fraction = fraction;

            return fraction;
        }

        return input.MaxFraction;
    }

    // Precision Improvements for Ray / Sphere Intersection - Ray Tracing Gems 2019
    // http://www.codercorner.com/blog/?p=321
    internal static CastOutput RayCastCircle(RayCastInput input, PhysShapeCircle shape)
    {
        DebugTools.Assert(input.IsValidRay());

        var p = shape.Position;

        var output = new CastOutput();

        // Shift ray so circle center is the origin
        var s = Vector2.Subtract(input.Origin, p);

        var r = shape.Radius;
        var rr = r * r;

        float length = 0f;
        var d = input.Translation.GetLengthAndNormalize(ref length);
        if (length == 0.0f)
        {
            // zero length ray

            if (s.LengthSquared() < rr)
            {
                // initial overlap
                output.Point = input.Origin;
                output.Hit = true;
            }

            return output;
        }

        // Find closest point on ray to origin

        // solve: dot(s + t * d, d) = 0
        float t = -Vector2.Dot(s, d);

        // c is the closest point on the line to the origin
        var c = Vector2.Add(s, t * d);

        float cc = Vector2.Dot(c, c);

        if (cc > rr)
        {
            // closest point is outside the circle
            return output;
        }

        // Pythagorus
        float h = MathF.Sqrt(rr - cc);

        float fraction = t - h;

        if ( fraction < 0.0f || input.MaxFraction * length < fraction )
        {
            // intersection is outside the range of the ray segment

            if (s.LengthSquared() < rr)
            {
                // initial overlap
                output.Point = input.Origin;
                output.Hit = true;
            }

            return output;
        }

        // hit point relative to center
        var hitPoint = Vector2.Add(s, fraction * d);

        output.Fraction = fraction / length;
        output.Normal = hitPoint.Normalized();
        output.Point = Vector2.Add(p, shape.Radius * output.Normal);
        output.Hit = true;

        return output;
    }

    internal static CastOutput RayCastPolygon(RayCastInput input, Polygon shape)
    {
        DebugTools.Assert(input.IsValidRay());

        var verts = shape._vertices.AsSpan;

	    if (shape.Radius == 0.0f)
	    {
            // Shift all math to the first vertex since the polygon may be far from the origin.
            var basePos = verts[0];

		    var p1 = input.Origin - basePos;
		    var d = input.Translation;

		    float lower = 0.0f, upper = input.MaxFraction;

		    var index = -1;

            var output = new CastOutput();
            var norms = shape._normals.AsSpan;

		    for ( var i = 0; i < shape.VertexCount; ++i )
		    {
			    // p = p1 + a * d
			    // dot(normal, p - v) = 0
			    // dot(normal, p1 - v) + a * dot(normal, d) = 0
                var vertex = verts[i] - basePos;
			    float numerator = Vector2.Dot(norms[i], Vector2.Subtract(vertex, p1));
			    float denominator = Vector2.Dot(norms[i], d);

			    if ( denominator == 0.0f )
			    {
                    // Parallel and runs outside edge
				    if ( numerator < 0.0f )
				    {
					    return output;
				    }
			    }
			    else
			    {
				    // Note: we want this predicate without division:
				    // lower < numerator / denominator, where denominator < 0
				    // Since denominator < 0, we have to flip the inequality:
				    // lower < numerator / denominator <==> denominator * lower > numerator.
				    if ( denominator < 0.0f && numerator < lower * denominator )
				    {
					    // Increase lower.
					    // The segment enters this half-space.
					    lower = numerator / denominator;
					    index = i;
				    }
				    else if ( denominator > 0.0f && numerator < upper * denominator )
				    {
					    // Decrease upper.
					    // The segment exits this half-space.
					    upper = numerator / denominator;
				    }
			    }

			    if ( upper < lower )
			    {
                    // Ray misses
				    return output;
			    }
		    }

		    DebugTools.Assert( 0.0f <= lower && lower <= input.MaxFraction );

		    if (index >= 0)
		    {
			    output.Fraction = lower;
			    output.Normal = norms[index];
			    output.Point = input.Origin + lower * d;
			    output.Hit = true;
		    }
            else
            {
                // initial overlap
                output.Point = input.Origin;
                output.Hit = true;
            }

		    return output;
	    }

	    var castInput = new ShapeCastPairInput
        {
            ProxyA = ShapeProxy.Make(verts[..shape.VertexCount], shape.Radius),
            ProxyB = ShapeProxy.Make(input.Origin, 0f),
            Transform = Physics.Transform.Empty,
            TranslationB = input.Translation,
            MaxFraction = input.MaxFraction,
        };

        return ShapeDistance.Cast(in castInput);
    }

    // Ray vs line segment
    internal static CastOutput RayCastSegment(RayCastInput input, Vector2 v1, Vector2 v2, bool oneSided)
    {
        var output = new CastOutput();

        if (oneSided)
        {
            // Skip left-side collision
            float offset = Vector2Helpers.Cross(Vector2.Subtract(input.Origin, v1), Vector2.Subtract(v2, v1));
            if ( offset < 0.0f )
            {
                return output;
            }
        }

        // Put the ray into the edge's frame of reference.
        var p1 = input.Origin;
        var d = input.Translation;

        var e = Vector2.Subtract( v2, v1 );

        float length = 0f;
        var eUnit = e.GetLengthAndNormalize(ref length);
        if (length == 0.0f)
        {
            return output;
        }

        // Normal points to the right, looking from v1 towards v2
        var normal = eUnit.RightPerp();

        // Intersect ray with infinite segment using normal
        // Similar to intersecting a ray with an infinite plane
        // p = p1 + t * d
        // dot(normal, p - v1) = 0
        // dot(normal, p1 - v1) + t * dot(normal, d) = 0
        float numerator = Vector2.Dot(normal, Vector2.Subtract(v1, p1));
        float denominator = Vector2.Dot(normal, d);

        if (denominator == 0.0f)
        {
            // parallel
            return output;
        }

        float t = numerator / denominator;
        if ( t < 0.0f || input.MaxFraction < t )
        {
            // out of ray range
            return output;
        }

        // Intersection point on infinite segment
        var p = Vector2.Add(p1, t * d);

        // Compute position of p along segment
        // p = v1 + s * e
        // s = dot(p - v1, e) / dot(e, e)

        float s = Vector2.Dot(Vector2.Subtract(p, v1), eUnit);
        if ( s < 0.0f || length < s )
        {
            // out of segment range
            return output;
        }

        if ( numerator > 0.0f )
        {
            normal = -normal;
        }

        output.Fraction = t;
        output.Point = p;
        output.Normal = normal;
        output.Hit = true;

        return output;
    }

    #endregion

    #region Shape

    private CastOutput ShapeCastShape(in ShapeCastInput input, IPhysShape shape, int childIndex, Transform transform)
    {
        // Proxy is copied by value so the caller's points are left alone.
        var localInput = input;
        var points = localInput.Proxy.Points.AsSpan[..localInput.Proxy.Count];

        for (var i = 0; i < points.Length; i++)
        {
            points[i] = Physics.Transform.InvTransformPoint(transform, points[i]);
        }

        localInput.Translation = Quaternion2D.InvRotateVector(transform.Quaternion2D, input.Translation);

        CastOutput output;

        switch (shape)
        {
            case PhysShapeCircle circle:
                output = ShapeCast(ShapeProxy.Make(circle.Position, circle.Radius), in localInput);
                break;
            case PolygonShape pShape:
                output = ShapeCast(ShapeProxy.Make(pShape.Vertices.AsSpan(0, pShape.VertexCount), pShape.Radius), in localInput);
                break;
            case Polygon poly:
                output = ShapeCast(ShapeProxy.Make(poly._vertices.AsSpan[..poly.VertexCount], poly.Radius), in localInput);
                break;
            case SlimPolygon slim:
                output = ShapeCast(ShapeProxy.Make(slim._vertices.AsSpan[..slim.VertexCount], slim.Radius), in localInput);
                break;
            case EdgeShape edge:
                output = ShapeCast(ShapeProxy.Make(edge.Vertex1, edge.Vertex2, 0f), in localInput);
                break;
            case ChainShape chain:
            {
                GetChainSegment(chain, childIndex, out var v1, out var v2);

                // Check for back side collision
                var approximateCentroid = Vector2.Zero;

                foreach (var point in points)
                {
                    approximateCentroid += point;
                }

                approximateCentroid /= points.Length;

                if (Vector2Helpers.Cross(approximateCentroid - v1, v2 - v1) < 0f)
                {
                    // Shape cast starts behind
                    return new CastOutput();
                }

                output = ShapeCast(ShapeProxy.Make(v1, v2, 0f), in localInput);
                break;
            }
            default:
                return new CastOutput();
        }

        output.Point = Physics.Transform.Mul(transform, output.Point);
        output.Normal = Quaternion2D.RotateVector(transform.Quaternion2D, output.Normal);
        return output;
    }

    private static CastOutput ShapeCast(in ShapeProxy proxyA, in ShapeCastInput input)
    {
        var pairInput = new ShapeCastPairInput
        {
            ProxyA = proxyA,
            ProxyB = input.Proxy,
            Transform = Physics.Transform.Empty,
            TranslationB = input.Translation,
            MaxFraction = input.MaxFraction,
        };

        return ShapeDistance.Cast(in pairInput);
    }

    /// <summary>
    /// This callback is invoked upon getting the AABB inside of B2DynamicTree.
    /// </summary>
    /// <returns>The max fraction to continue checking for. If this is lower then we will start dropping more shapes early</returns>
    private float ShapeCastCallback(ShapeCastInput input, FixtureProxy proxy, ref WorldRayCastContext worldContext)
    {
        var filter = worldContext.Filter;

        if ((proxy.Fixture.CollisionLayer & filter.MaskBits) == 0 && (proxy.Fixture.CollisionMask & filter.LayerBits) == 0)
        {
            return input.MaxFraction;
        }

        if ((filter.Flags & QueryFlags.Sensors) == 0x0 && !proxy.Fixture.Hard)
        {
            return input.MaxFraction;
        }

        if (worldContext.Filter.IsIgnored?.Invoke(proxy.Entity) == true)
        {
            return input.MaxFraction;
        }

        var transform = worldContext.Physics.GetLocalPhysicsTransform(proxy.Entity);

        // Re-center on the body so the per-shape cast stays in float precision far from the origin.
        var basePos = transform.Position;
        var points = input.Proxy.Points.AsSpan[..input.Proxy.Count];

        for (var i = 0; i < points.Length; i++)
        {
            points[i] -= basePos;
        }

        transform.Position = Vector2.Zero;

        var output = ShapeCastShape(in input, proxy.Fixture.Shape, proxy.ChildIndex, transform);

        if (output.Hit)
        {
            var fraction = worldContext.fcn(proxy, output.Point + basePos, output.Normal, output.Fraction, ref worldContext.Result);

            // The callback may return -1 to skip this shape
            if (0f <= fraction && fraction <= 1f)
                worldContext.Fraction = fraction;

            return fraction;
        }

        return input.MaxFraction;
    }

    #endregion
}

internal ref struct WorldRayCastContext
{
    public RayCastSystem System;
    public SharedPhysicsSystem Physics;

    public CastResult fcn;
    public QueryFilter Filter;
    public float Fraction;

    public RayResult Result;
}

internal record struct ShapeCastInput
{
    /// <summary>
    /// The point cloud and radius to cast.
    /// </summary>
    public ShapeProxy Proxy;

    /// The translation of the shape cast
    public Vector2 Translation;

    /// The maximum fraction of the translation to consider, typically 1
    public float MaxFraction;
}

internal record struct RayCastInput
{
    public Vector2 Origin;

    public Vector2 Translation;

    public float MaxFraction;

    public bool IsValidRay()
    {
        bool isValid = Origin.IsValid() && Translation.IsValid() && MaxFraction.IsValid() &&
                       0.0f <= MaxFraction && MaxFraction < float.MaxValue;
        return isValid;
    }
}

internal struct CastOutput
{
    public Vector2 Normal;

    public Vector2 Point;

    public float Fraction;

    public int Iterations;

    public bool Hit;
}
