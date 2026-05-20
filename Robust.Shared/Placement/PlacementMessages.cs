using System;
using Robust.Shared.GameObjects;
using Robust.Shared.Map;
using Robust.Shared.Maths;
using Robust.Shared.Serialization;

namespace Robust.Shared.Placement;

[Serializable, NetSerializable]
public sealed class BeginEntityPlacementEvent : EntityEventArgs
{
    public int Range { get; }
    public string EntityType { get; }
    public string PlacementOption { get; }
    public bool UseEditorContext { get; }

    public BeginEntityPlacementEvent(int range, string entityType, string placementOption, bool useEditorContext = true)
    {
        Range = range;
        EntityType = entityType;
        PlacementOption = placementOption;
        UseEditorContext = useEditorContext;
    }
}

[Serializable, NetSerializable]
public sealed class BeginTilePlacementEvent : EntityEventArgs
{
    public int Range { get; }
    public int TileType { get; }
    public string PlacementOption { get; }
    public bool UseEditorContext { get; }

    public BeginTilePlacementEvent(int range, int tileType, string placementOption, bool useEditorContext = true)
    {
        Range = range;
        TileType = tileType;
        PlacementOption = placementOption;
        UseEditorContext = useEditorContext;
    }
}

[Serializable, NetSerializable]
public sealed class CancelPlacementEvent : EntityEventArgs;

[Serializable, NetSerializable]
public abstract class PlacementRequestEvent : EntityEventArgs;

[Serializable, NetSerializable]
public sealed class RequestEntityPlacementEvent : PlacementRequestEvent
{
    public string EntityType { get; }
    public NetCoordinates[] Coordinates { get; }
    public Direction Direction { get; }
    public bool Replacement { get; }

    public RequestEntityPlacementEvent(string entityType, NetCoordinates[] coordinates, Direction direction, bool replacement)
    {
        EntityType = entityType;
        Coordinates = coordinates;
        Direction = direction;
        Replacement = replacement;
    }
}

[Serializable, NetSerializable]
public sealed class RequestTilePlacementEvent : PlacementRequestEvent
{
    public int TileType { get; }
    public NetCoordinates[] Coordinates { get; }
    public Direction Direction { get; }
    public bool Mirrored { get; }
    public float MapRotation { get; }

    public RequestTilePlacementEvent(int tileType, NetCoordinates[] coordinates, Direction direction, bool mirrored, float mapRotation)
    {
        TileType = tileType;
        Coordinates = coordinates;
        Direction = direction;
        Mirrored = mirrored;
        MapRotation = mapRotation;
    }
}

[Serializable, NetSerializable]
public sealed class RequestEntityRemovalEvent : PlacementRequestEvent
{
    public NetEntity EntityUid { get; }

    public RequestEntityRemovalEvent(NetEntity entityUid)
    {
        EntityUid = entityUid;
    }
}

[Serializable, NetSerializable]
public sealed class RequestRectRemovalEvent : PlacementRequestEvent
{
    public NetEntity[] Entities { get; }

    public RequestRectRemovalEvent(NetEntity[] entities)
    {
        Entities = entities;
    }
}
