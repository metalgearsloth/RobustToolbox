using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using Robust.Shared.Collections;
using Robust.Shared.GameObjects;
using Robust.Shared.IoC;
using Robust.Shared.Map;
using Robust.Shared.Map.Components;
using Robust.Shared.Maths;
using Robust.Shared.Network;
using Robust.Shared.Player;
using Robust.Shared.Prototypes;

namespace Robust.Shared.Placement;

public abstract partial class SharedPlacementManagerSystem : EntitySystem
{
    [Dependency] protected IMapManager _mapManager = default!;
    [Dependency] protected INetManager _netManager = default!;
    [Dependency] protected IPrototypeManager _prototype = default!;
    [Dependency] protected SharedMapSystem _mapSystem = default!;
    [Dependency] protected SharedTransformSystem _transformSystem = default!;

    [Dependency] protected EntityQuery<MapGridComponent> _gridQuery = default!;
    [Dependency] protected EntityQuery<ActorComponent> _actorQuery = default!;

    protected IMapManager MapManager => _mapManager;
    protected IPrototypeManager PrototypeManager => _prototype;
    protected SharedMapSystem MapSystem => _mapSystem;
    protected SharedTransformSystem TransformSystem => _transformSystem;
    public override void Initialize()
    {
        base.Initialize();

        SubscribeAllEvent<RequestEntityPlacementEvent>(OnEntityPlacementRequested);
        SubscribeAllEvent<RequestTilePlacementEvent>(OnTilePlacementRequested);
        SubscribeAllEvent<RequestEntityRemovalEvent>(OnEntityRemovalRequested);
        SubscribeAllEvent<RequestRectRemovalEvent>(OnRectRemovalRequested);
    }

    protected virtual bool IsPlacementRequestAllowed(PlacementRequestEvent ev, EntitySessionEventArgs args)
    {
        return true;
    }

    private void OnEntityPlacementRequested(RequestEntityPlacementEvent ev, EntitySessionEventArgs args)
    {
        if (!IsPlacementRequestAllowed(ev, args))
            return;

        foreach (var netCoordinates in ev.Coordinates)
        {
            var coordinates = GetCoordinates(netCoordinates);

            if (!coordinates.IsValid(EntityManager))
            {
                Log.Warning($"{args.SenderSession} tried to place {ev.EntityType} at invalid coordinate {coordinates}");
                continue;
            }

            PlaceEntity(coordinates, ev.EntityType, ev.Direction, ev.Replacement, args.SenderSession.UserId);
        }
    }

    private void OnTilePlacementRequested(RequestTilePlacementEvent ev, EntitySessionEventArgs args)
    {
        if (!IsPlacementRequestAllowed(ev, args))
            return;

        var coordinates = new List<EntityCoordinates>(ev.Coordinates.Length);
        foreach (var netCoordinates in ev.Coordinates)
        {
            var coords = GetCoordinates(netCoordinates);
            if (!coords.IsValid(EntityManager))
            {
                Log.Warning($"{args.SenderSession} tried to place tile {ev.TileType} at invalid coordinate {coords}");
                continue;
            }

            coordinates.Add(coords);
        }

        if (coordinates.Count == 0)
            return;

        var rotation = (byte) (Tile.DirectionToByte(ev.Direction) + (ev.Mirrored ? 4 : 0));
        PlaceTiles(coordinates, new Tile(ev.TileType, rotationMirroring: rotation), new Angle(ev.MapRotation), args.SenderSession.UserId);
    }

    private void OnEntityRemovalRequested(RequestEntityRemovalEvent ev, EntitySessionEventArgs args)
    {
        if (!IsPlacementRequestAllowed(ev, args))
            return;

        var entity = GetEntity(ev.EntityUid);
        if (Deleted(entity))
            return;

        var coordinates = EntityManager.TransformQuery.GetComponent(entity).Coordinates;
        RaiseLocalEvent(new PlacementEntityEvent(entity, coordinates, PlacementEventAction.Erase, args.SenderSession.UserId));
        PredictedQueueDel(entity);
    }

    private void OnRectRemovalRequested(RequestRectRemovalEvent ev, EntitySessionEventArgs args)
    {
        if (!IsPlacementRequestAllowed(ev, args))
            return;

        foreach (var netEntity in ev.Entities)
        {
            if (!TryGetEntity(netEntity, out var entityUid) || entityUid is not { } entity || Deleted(entity))
                continue;

            if (_gridQuery.HasComponent(entity)
                || _actorQuery.HasComponent(entity))
            {
                continue;
            }

            var xform = EntityManager.TransformQuery.GetComponent(entity);
            var parent = xform.ParentUid;
            var isChildOfActor = false;

            while (parent.IsValid())
            {
                if (_actorQuery.HasComponent(parent))
                {
                    isChildOfActor = true;
                    break;
                }

                if (!EntityManager.TransformQuery.HasComponent(parent))
                    break;

                parent = EntityManager.TransformQuery.GetComponent(parent).ParentUid;
            }

            if (isChildOfActor)
                continue;

            RaiseLocalEvent(new PlacementEntityEvent(entity, xform.Coordinates, PlacementEventAction.Erase, args.SenderSession.UserId));
            PredictedQueueDel(entity);
        }
    }

    protected void PlaceEntity(EntityCoordinates coordinates, EntProtoId entityType, Direction direction, bool replacement, NetUserId? userId)
    {
        if (replacement &&
            _prototype.Index<EntityPrototype>(entityType).Components.TryGetValue(
                EntityManager.ComponentFactory.GetComponentName<PlacementReplacementComponent>(),
                out var compRegistry))
        {
            var key = ((PlacementReplacementComponent) compRegistry.Component).Key;
            var gridUid = _transformSystem.GetGrid(coordinates);

            if (gridUid is { } grid && _gridQuery.TryGetComponent(grid, out var gridComp))
            {
                var replacementQuery = GetEntityQuery<PlacementReplacementComponent>();
                var anchored = _mapSystem.GetAnchoredEntitiesEnumerator(grid, gridComp, _mapSystem.CoordinatesToTile(grid, gridComp, coordinates));
                var toDelete = new ValueList<EntityUid>();

                while (anchored.MoveNext(out var ent))
                {
                    if (!replacementQuery.TryGetComponent(ent, out var repl) || repl.Key != key)
                        continue;

                    toDelete.Add(ent.Value);
                }

                foreach (var ent in toDelete)
                {
                    RaiseLocalEvent(new PlacementEntityEvent(ent, coordinates, PlacementEventAction.Erase, userId));
                    PredictedQueueDel(ent);
                }
            }
        }

        var created = PredictedSpawnAttachedTo(entityType, coordinates, rotation: direction.ToAngle());
        RaiseLocalEvent(new PlacementEntityEvent(created, coordinates, PlacementEventAction.Create, userId));
    }

    protected void PlaceTiles(IReadOnlyList<EntityCoordinates> coordinates, Tile tile, Angle mapRotation, NetUserId? userId)
    {
        var existingGridPlacements = new Dictionary<EntityUid, List<(Vector2i GridIndices, Tile Tile)>>();
        var newGridPlacements = new Dictionary<EntityUid, List<MapCoordinates>>();

        foreach (var coordinatesEntry in coordinates)
        {
            var gridUid = _transformSystem.GetGrid(coordinatesEntry);
            if (gridUid is { } resolvedGrid && _gridQuery.TryGetComponent(resolvedGrid, out var grid))
            {
                if (!existingGridPlacements.TryGetValue(resolvedGrid, out var tiles))
                {
                    tiles = new List<(Vector2i GridIndices, Tile Tile)>();
                    existingGridPlacements.Add(resolvedGrid, tiles);
                }

                tiles.Add((_mapSystem.CoordinatesToTile(resolvedGrid, grid, coordinatesEntry), tile));
                continue;
            }

            if (tile.IsEmpty)
                continue;

            var mapCoordinates = _transformSystem.ToMapCoordinates(coordinatesEntry);
            if (mapCoordinates.MapId == MapId.Nullspace)
                continue;

            var mapEntity = _mapSystem.GetMap(mapCoordinates.MapId);

            if (!newGridPlacements.TryGetValue(mapEntity, out var mapTiles))
            {
                mapTiles = new List<MapCoordinates>();
                newGridPlacements.Add(mapEntity, mapTiles);
            }

            mapTiles.Add(mapCoordinates);
        }

        foreach (var (gridUid, tiles) in existingGridPlacements)
        {
            if (!_gridQuery.TryGetComponent(gridUid, out var grid))
                continue;

            _mapSystem.SetTiles(gridUid, grid, tiles);
        }

        foreach (var (mapUid, mapCoordinates) in newGridPlacements)
        {
            if (mapCoordinates.Count == 0)
                continue;

            if (_netManager.IsClient)
                continue;

            var newGrid = _mapManager.CreateGridEntity(mapUid);
            var newGridXform = EntityManager.TransformQuery.GetComponent(newGrid);
            var anchor = mapCoordinates[0].Position;
            _transformSystem.SetWorldRotation(newGridXform, mapRotation);
            _transformSystem.SetWorldPosition((newGrid, newGridXform), anchor - mapRotation.RotateVec(newGrid.Comp.TileSizeHalfVector));

            var tiles = new List<(Vector2i GridIndices, Tile Tile)>(mapCoordinates.Count);
            foreach (var mapCoordinatesEntry in mapCoordinates)
            {
                tiles.Add((_mapSystem.WorldToTile(newGrid.Owner, newGrid.Comp, mapCoordinatesEntry.Position), tile));
            }

            _mapSystem.SetTiles(newGrid.Owner, newGrid.Comp, tiles);
        }

        RaiseLocalEvent(new PlacementTileEvents(tile.TypeId, coordinates, userId));
    }
}
