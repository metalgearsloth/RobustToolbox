using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using Robust.Client.GameObjects;
using Robust.Client.Graphics;
using Robust.Client.Input;
using Robust.Shared.GameObjects;
using Robust.Shared.Map;
using Robust.Shared.Map.Components;
using Robust.Shared.Maths;
using Robust.Shared.Placement;
using Robust.Shared.Prototypes;

namespace Robust.Client.Placement;

public sealed partial class PlacementManagerSystem
{
    private bool CurrentMousePosition(out ScreenCoordinates coordinates)
    {
        var map = MapId.Nullspace;
        if (_playerManager.LocalEntity is { Valid: true } local)
            map = Transform(local).MapID;

        if (map == MapId.Nullspace || CurrentPermission == null || CurrentMode == null || CurrentContext == null)
        {
            coordinates = default;
            return false;
        }

        coordinates = _inputManager.MouseScreenPosition;
        return coordinates.IsValid;
    }

    private bool CurrentEraserMouseCoordinates(out EntityCoordinates coordinates)
    {
        var ent = _playerManager.LocalEntity ?? EntityUid.Invalid;
        if (ent == EntityUid.Invalid)
        {
            coordinates = default;
            return false;
        }

        var mousePosition = _eyeManager.PixelToMap(_inputManager.MouseScreenPosition);
        var map = Transform(ent).MapID;
        if (map == MapId.Nullspace || !Eraser || mousePosition.MapId == MapId.Nullspace)
        {
            coordinates = default;
            return false;
        }

        coordinates = TransformSystem.ToCoordinates(mousePosition);
        return true;
    }

    public override void FrameUpdate(float frameTime)
    {
        base.FrameUpdate(frameTime);

        if (!CurrentMousePosition(out var mouseScreen))
        {
            if (EraserRect.HasValue && CurrentEraserMouseCoordinates(out var end))
                EraserRect = BuildRect(StartPoint, end, EyeManager.CurrentEye.Rotation);

            ClearPreviewState();
            return;
        }

        AlignCurrentMode(mouseScreen);
        RefreshPreviewData();
    }

    public void AlignCurrentMode(ScreenCoordinates mouseScreen)
    {
        if (CurrentContext == null)
            return;

        RaiseLocalEvent(new PlacementAlignEvent(CurrentContext, mouseScreen));
    }

    private void RefreshPreviewData()
    {
        UpdatePreviewCoordinates();
        RefreshPreviewValidity();
        SyncPreviewState();
    }

    private void ClearPreviewState()
    {
        ClearEntityPreviewGhosts();
        _previewCoordinates.Clear();
        _previewValidity.Clear();
    }

    private void UpdatePreviewCoordinates()
    {
        _previewCoordinates.Clear();

        if (!IsActive || CurrentContext == null || CurrentPermission == null || Eraser)
            return;

        IEnumerable<EntityCoordinates> coordinates = PlacementType switch
        {
            PlacementTypes.Line => LineCoordinates(),
            PlacementTypes.Grid => GridCoordinates(),
            _ => SingleCoordinate(),
        };

        _previewCoordinates.AddRange(coordinates.Distinct());
    }

    private void RefreshPreviewValidity()
    {
        _previewValidity.Clear();

        foreach (var coordinates in _previewCoordinates)
        {
            _previewValidity[coordinates] = IsValidPosition(coordinates);
        }
    }

    private bool IsPreviewCoordinateValid(EntityCoordinates coordinates)
    {
        return _previewValidity.TryGetValue(coordinates, out var valid) && valid;
    }

    private IEnumerable<EntityCoordinates> SingleCoordinate()
    {
        if (CurrentContext != null)
            yield return CurrentContext.MouseCoords;
    }

    public IEnumerable<EntityCoordinates> LineCoordinates()
    {
        if (CurrentContext == null)
            yield break;

        var mouseScreen = _inputManager.MouseScreenPosition;
        var mousePos = _eyeManager.PixelToMap(mouseScreen);

        if (mousePos.MapId == MapId.Nullspace)
            yield break;

        var spacing = CurrentContext.GridDistancing;
        var endCoords = TransformSystem.ToCoordinates(StartPoint.EntityId, mousePos);
        var delta = endCoords.Position - StartPoint.Position;

        if (TransformSystem.GetGrid(StartPoint) == null)
        {
            var localDelta = EyeManager.CurrentEye.Rotation.RotateVec(delta);
            float iterations;
            Vector2 stepLocal;
            if (Math.Abs(localDelta.X) > Math.Abs(localDelta.Y))
            {
                var xSign = Math.Sign(localDelta.X);
                iterations = MathF.Ceiling(Math.Abs((localDelta.X + spacing / 2f * xSign) / spacing));
                stepLocal = new Vector2(localDelta.X > 0 ? 1 : -1, 0f) * spacing;
            }
            else
            {
                var ySign = Math.Sign(localDelta.Y);
                iterations = MathF.Ceiling(Math.Abs((localDelta.Y + spacing / 2f * ySign) / spacing));
                stepLocal = new Vector2(0f, localDelta.Y > 0 ? 1 : -1) * spacing;
            }

            var stepWorld = (-EyeManager.CurrentEye.Rotation).RotateVec(stepLocal);
            for (var i = 0; i < iterations; i++)
            {
                yield return new EntityCoordinates(StartPoint.EntityId, StartPoint.Position + stepWorld * i);
            }

            yield break;
        }

        float gridIterations;
        Vector2 gridDistance;
        if (Math.Abs(delta.X) > Math.Abs(delta.Y))
        {
            var xSign = Math.Sign(delta.X);
            gridIterations = MathF.Ceiling(Math.Abs((delta.X + spacing / 2f * xSign) / spacing));
            gridDistance = new Vector2(delta.X > 0 ? 1 : -1, 0);
        }
        else
        {
            var ySign = Math.Sign(delta.Y);
            gridIterations = MathF.Ceiling(Math.Abs((delta.Y + spacing / 2f * ySign) / spacing));
            gridDistance = new Vector2(0, delta.Y > 0 ? 1 : -1);
        }

        for (var i = 0; i < gridIterations; i++)
        {
            yield return new EntityCoordinates(StartPoint.EntityId, StartPoint.Position + gridDistance * i * spacing);
        }
    }

    public IEnumerable<EntityCoordinates> GridCoordinates()
    {
        if (CurrentContext == null)
            yield break;

        var mouseScreen = _inputManager.MouseScreenPosition;
        var mousePos = _eyeManager.PixelToMap(mouseScreen);

        if (mousePos.MapId == MapId.Nullspace)
            yield break;

        var spacing = CurrentContext.GridDistancing;
        var endCoords = TransformSystem.ToCoordinates(StartPoint.EntityId, mousePos);
        var placementdiff = endCoords.Position - StartPoint.Position;

        if (TransformSystem.GetGrid(StartPoint) == null)
        {
            var localDelta = EyeManager.CurrentEye.Rotation.RotateVec(placementdiff);
            var xSign = Math.Sign(localDelta.X);
            var ySign = Math.Sign(localDelta.Y);
            var iterationsX = Math.Ceiling(Math.Abs((localDelta.X + spacing / 2f * xSign) / spacing));
            var iterationsY = Math.Ceiling(Math.Abs((localDelta.Y + spacing / 2f * ySign) / spacing));
            var stepX = (-EyeManager.CurrentEye.Rotation).RotateVec(new Vector2(xSign * spacing, 0f));
            var stepY = (-EyeManager.CurrentEye.Rotation).RotateVec(new Vector2(0f, ySign * spacing));

            for (var x = 0; x < iterationsX; x++)
            {
                for (var y = 0; y < iterationsY; y++)
                {
                    yield return new EntityCoordinates(StartPoint.EntityId, StartPoint.Position + stepX * x + stepY * y);
                }
            }

            yield break;
        }

        var gridXSign = Math.Sign(placementdiff.X);
        var gridYSign = Math.Sign(placementdiff.Y);
        var gridIterationsX = Math.Ceiling(Math.Abs((placementdiff.X + spacing / 2f * gridXSign) / spacing));
        var gridIterationsY = Math.Ceiling(Math.Abs((placementdiff.Y + spacing / 2f * gridYSign) / spacing));

        for (var x = 0; x < gridIterationsX; x++)
        {
            for (var y = 0; y < gridIterationsY; y++)
            {
                yield return new EntityCoordinates(StartPoint.EntityId, StartPoint.Position + new Vector2(x * gridXSign, y * gridYSign) * spacing);
            }
        }
    }

    private void SyncPreviewState()
    {
        if (!IsActive || CurrentContext == null || CurrentPermission == null || Eraser)
        {
            Hijack?.ClearPreview();
            ClearEntityPreviewGhosts();
            return;
        }

        if (Hijack != null && Hijack.UpdatePreview(_previewCoordinates))
        {
            ClearEntityPreviewGhosts();
            return;
        }

        if (CurrentPermission.IsTile)
        {
            ClearEntityPreviewGhosts();
            return;
        }

        SyncEntityPreviewGhosts();
    }

    private void SyncEntityPreviewGhosts()
    {
        if (CurrentContext == null ||
            CurrentPermission is not EntityPlacementInformation entityInfo ||
            string.IsNullOrEmpty(entityInfo.EntityType))
        {
            ClearEntityPreviewGhosts();
            return;
        }

        if (_entityPreviewPrototype != entityInfo.EntityType)
        {
            ClearEntityPreviewGhosts();
            _entityPreviewPrototype = entityInfo.EntityType;
        }

        var toRemove = _entityPreviewGhosts.Keys.Except(_previewCoordinates).ToArray();
        foreach (var coordinates in toRemove)
        {
            if (_entityPreviewGhosts.Remove(coordinates, out var ghost) && Exists(ghost))
                Del(ghost);
        }

        foreach (var coordinates in _previewCoordinates)
        {
            if (!_entityPreviewGhosts.TryGetValue(coordinates, out var ghost) || Deleted(ghost))
            {
                if (!TryCreateEntityPreviewGhost(entityInfo.EntityType, out ghost))
                    continue;

                _entityPreviewGhosts[coordinates] = ghost;
            }

            var ghostSprite = Comp<SpriteComponent>(ghost);
            _transformSystem.SetCoordinates(
                (ghost, Transform(ghost), MetaData(ghost)),
                coordinates,
                GetPlacementAngle(coordinates));
            _spriteSystem.SetColor(
                (ghost, ghostSprite),
                IsPreviewCoordinateValid(coordinates)
                    ? CurrentContext.ValidPlaceColor
                    : CurrentContext.InvalidPlaceColor);
        }
    }

    private void ClearEntityPreviewGhosts()
    {
        foreach (var ghost in _entityPreviewGhosts.Values)
        {
            if (Exists(ghost))
                Del(ghost);
        }

        _entityPreviewGhosts.Clear();
        _entityPreviewPrototype = null;
    }

    private bool TryCreateEntityPreviewGhost(string entityType, out EntityUid ghost)
    {
        ghost = Spawn(null, MapCoordinates.Nullspace);

        if (!PrototypeManager.TryIndex<EntityPrototype>(entityType, out _))
        {
            Del(ghost);
            ghost = EntityUid.Invalid;
            return false;
        }

        var template = Spawn(entityType, MapCoordinates.Nullspace);
        EntityManager.RunMapInit(template, MetaData(template));

        if (!TryComp(template, out SpriteComponent? templateSprite))
        {
            Del(template);
            Del(ghost);
            ghost = EntityUid.Invalid;
            return false;
        }

        var sprite = EnsureComp<SpriteComponent>(ghost);
        _spriteSystem.CopySprite((template, templateSprite), (ghost, sprite));
        for (var i = 0; i < sprite.AllLayers.Count(); i++)
        {
            sprite.LayerSetShader(i, "unshaded");
        }

        Del(template);
        return true;
    }

    internal void Render(in OverlayDrawArgs args)
    {
        if (CurrentContext == null || !IsActive)
        {
            if (EraserRect.HasValue)
                args.WorldHandle.DrawRect(EraserRect.Value, new Color(255, 0, 0, 50));

            return;
        }

        RaiseLocalEvent(new PlacementRenderEvent(CurrentContext, args.WorldHandle));

        if (CurrentPermission is not { Range: > 0 } ||
            !IsCurrentModeRangeRequired() ||
            _playerManager.LocalEntity is not { Valid: true } controlled)
        {
            return;
        }

        args.WorldHandle.DrawCircle(TransformSystem.GetWorldPosition(controlled), CurrentPermission.Range, new Color(1, 1, 1, 0.25f));
    }

    internal void RenderTilePreview(in OverlayDrawArgs args)
    {
        if (!IsActive || CurrentContext == null || CurrentPermission is not TilePlacementInformation tileInfo)
            return;

        if (!_tileDefinitions.TryGetDefinition(tileInfo.TileType, out var tileDef) ||
            tileDef.Sprite == null)
        {
            return;
        }

        var oldTransform = args.WorldHandle.GetTransform();
        try
        {
            foreach (var coordinates in _previewCoordinates)
            {
                var tileSize = 1f;
                if (TryComp(coordinates.EntityId, out MapGridComponent? grid))
                    tileSize = grid.TileSize;

                var localBox = Box2.CenteredAround(coordinates.Position, new Vector2(tileSize, tileSize));
                var color = IsPreviewCoordinateValid(coordinates)
                    ? new Color(0f, 1f, 0f, 0.75f)
                    : new Color(1f, 0f, 0f, 0.75f);
                var tileAngle = TransformSystem.GetGrid(coordinates) == null || tileDef.AllowRotationMirror
                    ? GetTilePlacementAngle(coordinates)
                    : Angle.Zero;

                args.WorldHandle.SetTransform(TransformSystem.GetWorldMatrix(coordinates.EntityId));
                args.WorldHandle.DrawTile(tileDef, new Box2Rotated(localBox, tileAngle - MathHelper.PiOver2, localBox.Center), color);
            }
        }
        finally
        {
            args.WorldHandle.SetTransform(oldTransform);
        }
    }

    public bool IsValidPosition(EntityCoordinates coordinates)
    {
        if (CurrentContext == null)
            return false;

        var ev = new PlacementValidationEvent(CurrentContext, coordinates);
        RaiseLocalEvent(ev);
        return ev.Valid;
    }

    private static Box2Rotated BuildRect(EntityCoordinates start, EntityCoordinates end, Angle eyeRotation)
    {
        var localEnd = eyeRotation.RotateVec(end.Position - start.Position);
        var localBox = Box2.FromTwoPoints(Vector2.Zero, localEnd);
        return new Box2Rotated(localBox.Translated(start.Position), -eyeRotation, start.Position);
    }
}
