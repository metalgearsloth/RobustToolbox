using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using Robust.Client.GameObjects;
using Robust.Client.Graphics;
using Robust.Client.Input;
using Robust.Shared.GameObjects;
using Robust.Shared.IoC;
using Robust.Shared.Map;
using Robust.Shared.Map.Components;
using Robust.Shared.Maths;
using Robust.Shared.Placement;
using Robust.Shared.Prototypes;

namespace Robust.Client.Placement;

/// <summary>
/// Handles the common placement modes for RobustToolbox
/// </summary>
public sealed partial class PlacementModeSystem : EntitySystem
{
    private const uint SnapToRange = 50;
    private const float TileSearchBoxSize = 0.9f;
    private static readonly Vector2[] WallProperOffsets =
    [
        new(0f, 0.5f),
        new(0.5f, 0f),
        new(0, -0.5f),
        new(-0.5f, 0f)
    ];
    private static readonly Vector2[] DefaultWallMountingPoints =
    [
        new(0f, 0.5f),
        new(0f, 1.0f),
        new(0f, 1.5f)
    ];

    [Dependency] private SharedMapSystem _mapSystem = default!;
    [Dependency] private SharedTransformSystem _transformSystem = default!;
    [Dependency] private PlacementManagerSystem _placementManager = default!;
    [Dependency] private EntityLookupSystem _lookupSystem = default!;
    [Dependency] private EntityQuery<MapGridComponent> _gridQuery = default!;
    [Dependency] private EntityQuery<SpriteComponent> _spriteQuery = default!;

    private Dictionary<string, Action<PlacementAlignEvent>> _alignHandlers = default!;
    private Dictionary<string, Func<PlacementValidationEvent, bool>> _validateHandlers = default!;
    private Dictionary<string, Action<PlacementRenderEvent>> _renderHandlers = default!;

    public override void Initialize()
    {
        base.Initialize();

        _alignHandlers = new Dictionary<string, Action<PlacementAlignEvent>>
        {
            ["PlaceFree"] = AlignFree,
            ["PlaceNearby"] = AlignFree,
            ["SnapgridCenter"] = ev => AlignSnapgridCenter(_placementManager, ev.Context, ev.MouseScreen),
            ["SnapgridBorder"] = ev => AlignSnapgridBorder(_placementManager, ev.Context, ev.MouseScreen),
            ["AlignSimilar"] = AlignSimilar,
            ["AlignTileAny"] = ev => AlignTile(ev, TileAlignment.Any),
            ["AlignTileDense"] = ev => AlignTile(ev, TileAlignment.Dense),
            ["AlignTileEmpty"] = ev => AlignTile(ev, TileAlignment.Empty),
            ["AlignTileNonDense"] = ev => AlignTile(ev, TileAlignment.NonDense),
            ["AlignWall"] = AlignWall,
            ["AlignWallProper"] = AlignWallProper,
        };

        _validateHandlers = new Dictionary<string, Func<PlacementValidationEvent, bool>>
        {
            ["PlaceFree"] = _ => true,
            ["PlaceNearby"] = ev => !_placementManager.CurrentPermission!.IsTile && _placementManager.RangeCheck(ev.Position),
            ["SnapgridCenter"] = ev => _placementManager.RangeCheck(ev.Position),
            ["SnapgridBorder"] = ev => _placementManager.RangeCheck(ev.Position),
            ["AlignSimilar"] = ValidateSimilar,
            ["AlignTileAny"] = ev => _placementManager.RangeCheck(ev.Position),
            ["AlignTileDense"] = ev => _placementManager.RangeCheck(ev.Position) &&
                                      (_placementManager.CurrentPermission!.IsTile || _placementManager.IsColliding(ev.Position)),
            ["AlignTileEmpty"] = ValidateTileEmpty,
            ["AlignTileNonDense"] = ev => _placementManager.RangeCheck(ev.Position) &&
                                         (_placementManager.CurrentPermission!.IsTile || !_placementManager.IsColliding(ev.Position)),
            ["AlignWall"] = ev => !_placementManager.CurrentPermission!.IsTile && _placementManager.RangeCheck(ev.Position),
            ["AlignWallProper"] = ev => !_placementManager.CurrentPermission!.IsTile && _placementManager.RangeCheck(ev.Position),
            ["AlignAtmosPipeLayers"] = ev => _placementManager.RangeCheck(ev.Position),
        };

        _renderHandlers = new Dictionary<string, Action<PlacementRenderEvent>>
        {
            ["SnapgridCenter"] = ev => RenderSnapgrid(_placementManager, ev.Context, ev.WorldHandle),
            ["SnapgridBorder"] = ev => RenderSnapgrid(_placementManager, ev.Context, ev.WorldHandle),
            ["AlignAtmosPipeLayers"] = ev => RenderSnapgrid(_placementManager, ev.Context, ev.WorldHandle),
        };

        SubscribeLocalEvent<PlacementAlignEvent>(OnAlign);
        SubscribeLocalEvent<PlacementValidationEvent>(OnValidate);
        SubscribeLocalEvent<PlacementRenderEvent>(OnRender);
    }

    private void OnAlign(PlacementAlignEvent ev)
    {
        if (_alignHandlers.TryGetValue(ev.Context.ModeId.Id, out var handler))
            handler(ev);
    }

    private void OnValidate(PlacementValidationEvent ev)
    {
        if (_validateHandlers.TryGetValue(ev.Context.ModeId.Id, out var handler))
            ev.Valid &= handler(ev);
    }

    private void OnRender(PlacementRenderEvent ev)
    {
        if (_renderHandlers.TryGetValue(ev.Context.ModeId.Id, out var handler))
            handler(ev);
    }

    public void AlignSnapgridCenter(PlacementManagerSystem manager, PlacementContext context, ScreenCoordinates mouseScreen)
    {
        context.MouseCoords = manager.ScreenToCursorGrid(mouseScreen);
        SetSnapGridData(context);

        var mouseLocal = new Vector2(
            (float) (MathF.Round(context.MouseCoords.Position.X / context.SnapSize - 0.5f, MidpointRounding.AwayFromZero) + 0.5) * context.SnapSize,
            (float) (MathF.Round(context.MouseCoords.Position.Y / context.SnapSize - 0.5f, MidpointRounding.AwayFromZero) + 0.5) * context.SnapSize);

        context.MouseCoords = new EntityCoordinates(
            context.MouseCoords.EntityId,
            mouseLocal + new Vector2(manager.PlacementOffset.X, manager.PlacementOffset.Y));
    }

    public void AlignSnapgridBorder(PlacementManagerSystem manager, PlacementContext context, ScreenCoordinates mouseScreen)
    {
        context.MouseCoords = manager.ScreenToCursorGrid(mouseScreen);
        SetSnapGridData(context);

        var mouseLocal = new Vector2(
            MathF.Round(context.MouseCoords.X / context.SnapSize, MidpointRounding.AwayFromZero) * context.SnapSize,
            MathF.Round(context.MouseCoords.Y / context.SnapSize, MidpointRounding.AwayFromZero) * context.SnapSize);

        context.MouseCoords = new EntityCoordinates(
            context.MouseCoords.EntityId,
            mouseLocal + new Vector2(manager.PlacementOffset.X, manager.PlacementOffset.Y));
    }

    private void AlignFree(PlacementAlignEvent ev)
    {
        ev.Context.MouseCoords = _placementManager.ScreenToCursorGrid(ev.MouseScreen);
        ev.Context.CurrentTile = _placementManager.GetTileRef(ev.Context.MouseCoords);
    }

    private void AlignSimilar(PlacementAlignEvent ev)
    {
        var manager = _placementManager;
        var context = ev.Context;
        context.MouseCoords = manager.ScreenToCursorGrid(ev.MouseScreen);
        context.CurrentTile = manager.GetTileRef(context.MouseCoords);

        if (manager.CurrentPermission!.IsTile || !manager.RangeCheck(context.MouseCoords))
            return;

        var mapId = _transformSystem.GetMapId(context.MouseCoords);
        var mouseMapPos = _transformSystem.ToMapCoordinates(context.MouseCoords).Position;

        EntityUid? closestEntity = null;
        var closestDistance = float.MaxValue;
        foreach (var entity in _lookupSystem.GetEntitiesInRange(context.MouseCoords, SnapToRange))
        {
            if (MetaData(entity).EntityPrototype?.ID != manager.CurrentModePrototype?.ID ||
                Transform(entity).MapID != mapId)
            {
                continue;
            }

            var distance = (_transformSystem.GetWorldPosition(entity) - mouseMapPos).LengthSquared();
            if (distance >= closestDistance)
                continue;

            closestDistance = distance;
            closestEntity = entity;
        }

        if (closestEntity == null)
            return;

        var closestTransform = Transform(closestEntity.Value);
        if (!_spriteQuery.TryGetComponent(closestEntity.Value, out var component) || component.BaseRSI == null)
            return;

        var closestBounds = component.BaseRSI.Size;
        var closestPos = _transformSystem.GetWorldPosition(closestTransform);
        var closestRect = Box2.FromDimensions(
            closestPos.X - closestBounds.X / 2f,
            closestPos.Y - closestBounds.Y / 2f,
            closestBounds.X,
            closestBounds.Y);

        var closestSide = new Vector2(closestRect.Left + closestRect.Width / 2f, closestRect.Top - closestBounds.Y / 2f);
        var closestSideDistance = (closestSide - context.MouseCoords.Position).LengthSquared();

        var candidate = new Vector2(closestRect.Left + closestRect.Width / 2f, closestRect.Bottom + closestBounds.Y / 2f);
        var candidateDistance = (candidate - context.MouseCoords.Position).LengthSquared();
        if (candidateDistance < closestSideDistance)
        {
            closestSide = candidate;
            closestSideDistance = candidateDistance;
        }

        candidate = new Vector2(closestRect.Left - closestBounds.X / 2f, closestRect.Top + closestRect.Height / 2f);
        candidateDistance = (candidate - context.MouseCoords.Position).LengthSquared();
        if (candidateDistance < closestSideDistance)
        {
            closestSide = candidate;
            closestSideDistance = candidateDistance;
        }

        candidate = new Vector2(closestRect.Right + closestBounds.X / 2f, closestRect.Top + closestRect.Height / 2f);
        if ((candidate - context.MouseCoords.Position).LengthSquared() < closestSideDistance)
            closestSide = candidate;

        context.MouseCoords = new EntityCoordinates(context.MouseCoords.EntityId, closestSide);
    }

    private void AlignTile(PlacementAlignEvent ev, TileAlignment alignment)
    {
        var manager = _placementManager;
        var context = ev.Context;
        context.MouseCoords = manager.ScreenToCursorGrid(ev.MouseScreen);

        if (alignment == TileAlignment.Any)
            context.MouseCoords = context.MouseCoords.AlignWithClosestGridTile(TileSearchBoxSize, EntityManager, manager.MapManager);

        if (alignment == TileAlignment.Any &&
            _transformSystem.GetGrid(context.MouseCoords) == null)
        {
            context.CurrentTile = manager.GetTileRef(context.MouseCoords);
            context.Grid = null;
            context.GridDistancing = 1f;
            return;
        }

        var tileSize = ResolveCurrentTile(context, manager);

        var offset = manager.CurrentPermission!.IsTile
            ? Vector2.Zero
            : new Vector2(manager.PlacementOffset.X, manager.PlacementOffset.Y);

        SetTileCenterCoords(context, tileSize, offset);
    }

    private void AlignWall(PlacementAlignEvent ev)
    {
        var manager = _placementManager;
        var context = ev.Context;
        PrepareTileContext(context, manager, ev.MouseScreen);

        if (manager.CurrentPermission!.IsTile)
            return;

        Vector2 closestNode;
        if (manager.CurrentPrototype?.MountingPoints != null)
        {
            using var enumerator = manager.CurrentPrototype.MountingPoints.GetEnumerator();
            if (!enumerator.MoveNext())
                return;

            closestNode = new Vector2(context.MouseCoords.X, context.CurrentTile.Y + enumerator.Current);
            var closestDistance = (closestNode - context.MouseCoords.Position).LengthSquared();
            while (enumerator.MoveNext())
            {
                var candidate = new Vector2(context.MouseCoords.X, context.CurrentTile.Y + enumerator.Current);
                var candidateDistance = (candidate - context.MouseCoords.Position).LengthSquared();
                if (candidateDistance >= closestDistance)
                    continue;

                closestNode = candidate;
                closestDistance = candidateDistance;
            }
        }
        else
        {
            closestNode = new Vector2(context.MouseCoords.X + DefaultWallMountingPoints[0].X, context.CurrentTile.Y + DefaultWallMountingPoints[0].Y);
            var closestDistance = (closestNode - context.MouseCoords.Position).LengthSquared();

            for (var i = 1; i < DefaultWallMountingPoints.Length; i++)
            {
                var point = DefaultWallMountingPoints[i];
                var candidate = new Vector2(context.MouseCoords.X + point.X, context.CurrentTile.Y + point.Y);
                var candidateDistance = (candidate - context.MouseCoords.Position).LengthSquared();
                if (candidateDistance >= closestDistance)
                    continue;

                closestNode = candidate;
                closestDistance = candidateDistance;
            }
        }
        context.MouseCoords = new EntityCoordinates(
            context.MouseCoords.EntityId,
            closestNode + new Vector2(manager.PlacementOffset.X, manager.PlacementOffset.Y));
    }

    private void AlignWallProper(PlacementAlignEvent ev)
    {
        var manager = _placementManager;
        var context = ev.Context;
        PrepareTileContext(context, manager, ev.MouseScreen);

        if (manager.CurrentPermission!.IsTile)
            return;

        var tileCoordinates = new EntityCoordinates(context.MouseCoords.EntityId, context.CurrentTile.GridIndices);
        var closestNode = tileCoordinates.Offset(WallProperOffsets[0]);
        var closestDistance = closestNode.TryDistance(EntityManager, context.MouseCoords, out var firstDistance)
            ? firstDistance
            : float.MaxValue;

        for (var i = 1; i < WallProperOffsets.Length; i++)
        {
            var candidate = tileCoordinates.Offset(WallProperOffsets[i]);
            var candidateDistance = candidate.TryDistance(EntityManager, context.MouseCoords, out var distance)
                ? distance
                : float.MaxValue;

            if (candidateDistance >= closestDistance)
                continue;

            closestNode = candidate;
            closestDistance = candidateDistance;
        }

        context.MouseCoords = closestNode;
    }

    private bool ValidateSimilar(PlacementValidationEvent ev)
    {
        if (_placementManager.CurrentPermission!.IsTile || !_placementManager.RangeCheck(ev.Position))
            return false;

        return !_placementManager.IsColliding(ev.Position);
    }

    private bool ValidateTileEmpty(PlacementValidationEvent ev)
    {
        if (!_placementManager.RangeCheck(ev.Position))
            return false;

        var tile = _placementManager.GetTileRef(ev.Position);
        return !_lookupSystem.AnyEntitiesIntersecting(tile);
    }

    private void SetSnapGridData(PlacementContext context)
    {
        context.SnapSize = 1f;

        var gridIdOpt = _transformSystem.GetGrid(context.MouseCoords);
        if (gridIdOpt is { } gridId && gridId.IsValid())
        {
            context.Grid = _gridQuery.GetComponent(gridId);
            context.SnapSize = context.Grid.TileSize;
        }
        else
        {
            context.Grid = null;
        }

        context.GridDistancing = context.SnapSize;
    }

    private float ResolveCurrentTile(PlacementContext context, PlacementManagerSystem manager)
    {
        var tileSize = 1f;
        var gridIdOpt = _transformSystem.GetGrid(context.MouseCoords);
        if (gridIdOpt is { } gridId && gridId.IsValid())
        {
            var mapGrid = _gridQuery.GetComponent(gridId);
            tileSize = mapGrid.TileSize;
            context.CurrentTile = _mapSystem.GetTileRef(gridId, mapGrid, context.MouseCoords);
        }
        else
        {
            context.CurrentTile = manager.GetTileRef(context.MouseCoords);
        }

        context.GridDistancing = tileSize;
        return tileSize;
    }

    private void SetTileCenterCoords(PlacementContext context, float tileSize, Vector2 offset)
    {
        context.MouseCoords = new EntityCoordinates(
            context.MouseCoords.EntityId,
            new Vector2(context.CurrentTile.X + tileSize / 2, context.CurrentTile.Y + tileSize / 2) + offset);
    }

    private void PrepareTileContext(PlacementContext context, PlacementManagerSystem manager, ScreenCoordinates mouseScreen)
    {
        context.MouseCoords = manager.ScreenToCursorGrid(mouseScreen);
        context.CurrentTile = manager.GetTileRef(context.MouseCoords);
    }

    private void RenderSnapgrid(PlacementManagerSystem manager, PlacementContext context, DrawingHandleWorld worldHandle)
    {
        if (context.Grid == null)
            return;

        var viewportSize = (Vector2) manager.Clyde.ScreenSize;
        var gridUid = _transformSystem.GetGrid(context.MouseCoords);

        if (gridUid == null)
            return;

        var gridPosition = _mapSystem.MapToGrid(gridUid.Value, manager.EyeManager.ScreenToMap(Vector2.Zero));
        var gridStart = manager.EyeManager.CoordinatesToScreen(
            gridPosition.WithPosition(new Vector2(MathF.Floor(gridPosition.X), MathF.Floor(gridPosition.Y))));

        for (var a = gridStart.X; a < viewportSize.X; a += context.SnapSize * EyeManager.PixelsPerMeter)
        {
            var from = manager.ScreenToWorld(new Vector2(a, 0));
            var to = manager.ScreenToWorld(new Vector2(a, viewportSize.Y));
            worldHandle.DrawLine(from, to, new Color(0, 0, 0.3f));
        }

        for (var a = gridStart.Y; a < viewportSize.Y; a += context.SnapSize * EyeManager.PixelsPerMeter)
        {
            var from = manager.ScreenToWorld(new Vector2(0, a));
            var to = manager.ScreenToWorld(new Vector2(viewportSize.X, a));
            worldHandle.DrawLine(from, to, new Color(0, 0, 0.3f));
        }
    }

    private enum TileAlignment : byte
    {
        Any,
        Dense,
        Empty,
        NonDense
    }
}
