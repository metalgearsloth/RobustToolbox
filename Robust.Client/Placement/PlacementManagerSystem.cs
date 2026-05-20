using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using Robust.Client.GameObjects;
using Robust.Client.Graphics;
using Robust.Client.Input;
using Robust.Client.Player;
using Robust.Shared.GameObjects;
using Robust.Shared.Input;
using Robust.Shared.Input.Binding;
using Robust.Shared.IoC;
using Robust.Shared.Map;
using Robust.Shared.Map.Components;
using Robust.Shared.Maths;
using Robust.Shared.Physics.Systems;
using Robust.Shared.Placement;
using Robust.Shared.Prototypes;
using Direction = Robust.Shared.Maths.Direction;

namespace Robust.Client.Placement;

public sealed partial class PlacementManagerSystem : SharedPlacementManagerSystem
{
    [Dependency] private IPlayerManager _playerManager = default!;
    [Dependency] private IEyeManager _eyeManager = default!;
    [Dependency] private IInputManager _inputManager = default!;
    [Dependency] private IBaseClient _baseClient = default!;
    [Dependency] private IOverlayManager _overlayManager = default!;
    [Dependency] private IClyde _clyde = default!;
    [Dependency] private SpriteSystem _spriteSystem = default!;
    [Dependency] private SharedPhysicsSystem _physicsSystem = default!;
    [Dependency] private EntityLookupSystem _lookupSystem = default!;

    [Dependency] private InputSystem _inputSystem = default!;

    public new IEntityManager EntityManager => base.EntityManager;
    public IClyde Clyde => _clyde;
    public IEyeManager EyeManager => _eyeManager;
    public new IMapManager MapManager => base.MapManager;

    private readonly Dictionary<EntityCoordinates, EntityUid> _entityPreviewGhosts = new();
    private readonly List<EntityCoordinates> _previewCoordinates = new();
    private readonly Dictionary<EntityCoordinates, bool> _previewValidity = new();

    private bool _placing;
    private bool _inputSetup;
    private EntProtoId? _entityPreviewPrototype;
    private string[]? _allModeNames;

    public const string DefaultModeName = "Default";

    public PlacementTypes PlacementType { get; private set; }
    public EntityCoordinates StartPoint { get; private set; }

    public bool IsActive
    {
        get;
        private set
        {
            field = value;

            if (CurrentPermission?.UseEditorContext is false)
                return;

            SwitchEditorContext(value);
        }
    }

    public bool Eraser { get; private set; }

    public bool Replacement { get; set; } = true;

    public Box2Rotated? EraserRect { get; private set; }

    public ProtoId<PlacementModePrototype>? CurrentMode { get; private set; }
    public PlacementContext? CurrentContext { get; private set; }
    public PlacementInformation? CurrentPermission { get; private set; }
    public IPlacementHijack? Hijack { get; private set; }

    public EntityPrototype? CurrentPrototype
    {
        get;
        set
        {
            field = value;
            if (value != null)
                PlacementOffset = value.PlacementOffset;

            _colliderAabb = new Box2(0f, 0f, 0f, 0f);
        }
    }

    public Vector2i PlacementOffset { get; set; }

    private Box2 _colliderAabb = new(0f, 0f, 0f, 0f);
    public Box2 ColliderAABB
    {
        get => _colliderAabb;
        set => _colliderAabb = value;
    }

    public Direction Direction
    {
        get;
        set
        {
            field = value;
            DirectionChanged?.Invoke(this, EventArgs.Empty);
        }
    } = Direction.South;

    private bool _mirrored;
    public bool Mirrored
    {
        get => _mirrored;
        set
        {
            _mirrored = value;
            MirroredChanged?.Invoke(this, EventArgs.Empty);
        }
    }

    public string[] AllModeNames => _allModeNames ??= BuildModeNames(PrototypeManager);

    public static string[] GetAllModeNames(IPrototypeManager prototypeManager)
    {
        return BuildModeNames(prototypeManager);
    }

    private static string[] BuildModeNames(IPrototypeManager prototypeManager)
    {
        return
        [
            DefaultModeName,
            .. prototypeManager.EnumeratePrototypes<PlacementModePrototype>()
                .Select(proto => proto.ID)
                .Where(id => id != DefaultModeName)
                .Order()
        ];
    }

    public event EventHandler? DirectionChanged;
    public event EventHandler? MirroredChanged;
    public event EventHandler? PlacementChanged;

    private PlacementOverlay _placementOverlay = default!;
    private TilePlacementOverlay _tilePlacementOverlay = default!;

    public override void Initialize()
    {
        base.Initialize();

        UpdatesOutsidePrediction = true;

        SubscribeNetworkEvent<BeginEntityPlacementEvent>(HandleBeginEntityPlacement);
        SubscribeNetworkEvent<BeginTilePlacementEvent>(HandleBeginTilePlacement);
        SubscribeNetworkEvent<CancelPlacementEvent>(_ => Clear());
        SubscribeLocalEvent<PrototypesReloadedEventArgs>(_ => _allModeNames = null);

        _placementOverlay = new PlacementOverlay(this);
        _tilePlacementOverlay = new TilePlacementOverlay(this);
        _overlayManager.AddOverlay(_placementOverlay);
        _overlayManager.AddOverlay(_tilePlacementOverlay);

        _baseClient.PlayerJoinedServer += OnPlayerJoinedServer;
        _baseClient.PlayerLeaveServer += OnPlayerLeaveServer;

        InitializeEntitySpawningUi();
        InitializeTileSpawningUi();
    }

    private void OnPlayerJoinedServer(object? sender, EventArgs args)
    {
        SetupInput();
    }

    private void OnPlayerLeaveServer(object? sender, EventArgs args)
    {
        TearDownInput();
    }

    private void SetupInput()
    {
        if (_inputSetup)
            return;

        _inputSetup = true;

        CommandBinds.Builder
            .Bind(EngineKeyFunctions.EditorLinePlace, InputCmdHandler.FromDelegate(_ =>
            {
                if (IsActive && !Eraser)
                    ActivateLineMode();
            }))
            .Bind(EngineKeyFunctions.EditorGridPlace, InputCmdHandler.FromDelegate(_ =>
            {
                if (!IsActive)
                    return;

                if (Eraser)
                    EraseRectMode();
                else
                    ActivateGridMode();
            }))
            .Bind(EngineKeyFunctions.EditorPlaceObject, new PointerStateInputCmdHandler(
                (session, netCoords, nent) =>
                {
                    if (!IsActive)
                        return false;

                    if (EraserRect.HasValue)
                    {
                        HandleRectDeletion(StartPoint, EraserRect.Value);
                        EraserRect = null;
                        return true;
                    }

                    if (Eraser)
                    {
                        if (HandleDeletion(netCoords))
                            return true;

                        if (nent == EntityUid.Invalid)
                            return false;

                        HandleDeletion(nent);
                        return true;
                    }

                    _placing = true;
                    return true;
                },
                (session, coords, uid) =>
                {
                    if (!IsActive || Eraser || !_placing)
                        return false;

                    HandlePlacement();
                    _placing = false;
                    return true;
                },
                true))
            .Bind(EngineKeyFunctions.EditorRotateObject, InputCmdHandler.FromDelegate(_ =>
            {
                if (IsActive && !Eraser)
                    Rotate();
            }))
            .Bind(EngineKeyFunctions.EditorCancelPlace, InputCmdHandler.FromDelegate(_ =>
            {
                if (!IsActive)
                    return;

                if (DeactivateSpecialPlacement())
                    return;

                Clear();
            }, outsidePrediction: true))
            .Register<PlacementManagerSystem>();

        _playerManager.LocalPlayerDetached += OnDetached;
    }

    private void TearDownInput()
    {
        if (!_inputSetup)
            return;

        _inputSetup = false;

        CommandBinds.Unregister<PlacementManagerSystem>();
        _playerManager.LocalPlayerDetached -= OnDetached;
    }

    private void OnDetached(EntityUid obj)
    {
        Clear();
    }

    private void SwitchEditorContext(bool enabled)
    {
        if (enabled)
            _inputManager.Contexts.SetActiveContext("editor");
        else
            _inputSystem.SetEntityContextActive();
    }

    public override void Shutdown()
    {
        base.Shutdown();

        ClearWithoutDeactivation();
        TearDownInput();
        _baseClient.PlayerJoinedServer -= OnPlayerJoinedServer;
        _baseClient.PlayerLeaveServer -= OnPlayerLeaveServer;
        ShutdownEntitySpawningUi();
        ShutdownTileSpawningUi();

        if (_placementOverlay != null)
            _overlayManager.RemoveOverlay(_placementOverlay);

        if (_tilePlacementOverlay != null)
            _overlayManager.RemoveOverlay(_tilePlacementOverlay);

        _placementOverlay?.Dispose();
        _tilePlacementOverlay?.Dispose();
    }

    public void Clear()
    {
        ClearWithoutDeactivation();
        IsActive = false;
    }

    private void ClearWithoutDeactivation()
    {
        PlacementChanged?.Invoke(this, EventArgs.Empty);
        Hijack?.ClearPreview();
        Hijack = null;
        ClearPreviewState();
        CurrentPrototype = null;
        CurrentPermission = null;
        CurrentMode = null;
        CurrentContext = null;
        DeactivateSpecialPlacement();
        _placing = false;
        Eraser = false;
        EraserRect = null;
        PlacementOffset = Vector2i.Zero;
    }

    public void ToggleEraser()
    {
        if (!Eraser && !IsActive)
        {
            IsActive = true;
            Eraser = true;
            PlacementChanged?.Invoke(this, EventArgs.Empty);
            return;
        }

        Clear();
    }

    public void ToggleEraserHijacked(IPlacementHijack hijack)
    {
        if (!Eraser && !IsActive)
        {
            IsActive = true;
            Eraser = true;
            Hijack = hijack;
            Hijack.StartHijack(this);
            PlacementChanged?.Invoke(this, EventArgs.Empty);
            return;
        }

        Clear();
    }

    public void BeginPlacing(EntityPlacementInformation info, IPlacementHijack? hijack = null)
    {
        BeginPlacingInternal(info, hijack);
    }

    public void BeginPlacing(TilePlacementInformation info, IPlacementHijack? hijack = null)
    {
        BeginPlacingInternal(info, hijack);
    }

    private void BeginPlacingInternal(PlacementInformation info, IPlacementHijack? hijack = null)
    {
        ClearWithoutDeactivation();

        var option = info.PlacementOption ?? DefaultModeName;
        if (!PrototypeManager.TryIndex<PlacementModePrototype>(option, out var placeMode))
        {
            Log.Warning($"Invalid placement mode `{info.PlacementOption}`");
            Clear();
            return;
        }

        CurrentPermission = info;
        CurrentMode = placeMode.ID;
        CurrentContext = new PlacementContext(placeMode.ID);
        CurrentPrototype = info.EntityType is { Length: > 0 } prototypeId && PrototypeManager.TryIndex(prototypeId, out var prototype)
            ? prototype
            : null;

        Hijack = hijack ?? (info.IsTile ? new DefaultTileHijack() : new DefaultEntityHijack());
        Hijack.StartHijack(this);

        IsActive = true;
        PlacementChanged?.Invoke(this, EventArgs.Empty);
        RefreshPreviewData();
    }

    public void Rotate()
    {
        if (Hijack != null && !Hijack.CanRotate)
            return;

        Direction = Direction switch
        {
            Direction.North => Direction.East,
            Direction.East => Direction.South,
            Direction.South => Direction.West,
            _ => Direction.North
        };

        RefreshPreviewData();
    }

    public void HandlePlacement()
    {
        if (!IsActive || Eraser || CurrentMode == null || CurrentContext == null || CurrentPermission == null || Hijack == null)
            return;

        RefreshPreviewData();
        var coordinates = _previewCoordinates.Where(IsPreviewCoordinateValid).ToArray();
        if (coordinates.Length == 0)
            return;

        Hijack.CommitPlacement(coordinates);

        if (PlacementType != PlacementTypes.None)
            DeactivateSpecialPlacement();

        RefreshPreviewData();
    }

    public bool HandleDeletion(EntityCoordinates coordinates)
    {
        if (!IsActive || !Eraser)
            return false;

        return Hijack?.HijackDeletion(coordinates) ?? false;
    }

    public void HandleDeletion(EntityUid entity)
    {
        if (!IsActive || !Eraser)
            return;

        if (Hijack != null && Hijack.HijackDeletion(entity))
            return;

        RaisePredictiveEvent(new RequestEntityRemovalEvent(GetNetEntity(entity)));
    }

    public void HandleRectDeletion(EntityCoordinates start, Box2Rotated rect)
    {
        var rectEntities = new List<NetEntity>();
        var startMap = _transformSystem.GetMapId(start);
        foreach (var entity in _lookupSystem.GetEntitiesIntersecting(startMap, rect))
        {
            if (Deleted(entity)
                || _gridQuery.HasComponent(entity)
                || _actorQuery.HasComponent(entity))
            {
                continue;
            }

            var xform = Transform(entity);
            var parent = xform.ParentUid;
            var isChildOfActor = false;

            while (parent.IsValid())
            {
                if (_actorQuery.HasComponent(parent))
                {
                    isChildOfActor = true;
                    break;
                }

                if (!EntityManager.HasComponent<TransformComponent>(parent))
                    break;

                parent = Transform(parent).ParentUid;
            }

            if (isChildOfActor)
                continue;

            rectEntities.Add(GetNetEntity(entity));
        }

        if (rectEntities.Count > 0)
            RaisePredictiveEvent(new RequestRectRemovalEvent(rectEntities.ToArray()));
    }

    private void ActivateLineMode()
    {
        if (CurrentMode == null || CurrentContext == null || !CurrentMousePosition(out var mouseScreen) || !HasCurrentModeLine())
            return;

        AlignCurrentMode(mouseScreen);
        StartPoint = CurrentContext.MouseCoords;
        PlacementType = PlacementTypes.Line;
        RefreshPreviewData();
    }

    private void ActivateGridMode()
    {
        if (CurrentMode == null || CurrentContext == null || !CurrentMousePosition(out var mouseScreen) || !HasCurrentModeGrid())
            return;

        AlignCurrentMode(mouseScreen);
        StartPoint = CurrentContext.MouseCoords;
        PlacementType = PlacementTypes.Grid;
        RefreshPreviewData();
    }

    private void EraseRectMode()
    {
        if (!CurrentEraserMouseCoordinates(out var coordinates))
            return;

        StartPoint = coordinates;
        EraserRect = new Box2Rotated(new Box2(coordinates.Position, coordinates.Position), Angle.Zero, coordinates.Position);
    }

    private bool DeactivateSpecialPlacement()
    {
        if (PlacementType == PlacementTypes.None)
            return false;

        PlacementType = PlacementTypes.None;
        return true;
    }

    private void HandleBeginEntityPlacement(BeginEntityPlacementEvent ev)
    {
        BeginPlacing(new EntityPlacementInformation
        {
            EntityType = ev.EntityType,
            PlacementOption = ev.PlacementOption,
            Range = ev.Range,
            UseEditorContext = ev.UseEditorContext
        });
    }

    private void HandleBeginTilePlacement(BeginTilePlacementEvent ev)
    {
        BeginPlacing(new TilePlacementInformation
        {
            TileType = ev.TileType,
            PlacementOption = ev.PlacementOption,
            Range = ev.Range,
            UseEditorContext = ev.UseEditorContext
        });
    }

    public TileRef GetTileRef(EntityCoordinates coordinates)
    {
        var gridUidOpt = TransformSystem.GetGrid(coordinates);
        return gridUidOpt is { } gridUid && gridUid.IsValid()
            ? MapSystem.GetTileRef(gridUid, _gridQuery.GetComponent(gridUid), coordinates)
            : new TileRef(gridUidOpt ?? EntityUid.Invalid,
                coordinates.ToVector2i(EntityManager, MapManager, TransformSystem), Tile.Empty);
    }

    public bool RangeCheck(EntityCoordinates coordinates)
    {
        if (!IsCurrentModeRangeRequired())
            return true;

        var controlled = _playerManager.LocalEntity ?? EntityUid.Invalid;
        if (controlled == EntityUid.Invalid)
            return false;

        var range = CurrentPermission!.Range;
        if (range > 0 && !TransformSystem.InRange(Transform(controlled).Coordinates, coordinates, range))
            return false;

        return true;
    }

    public bool IsColliding(EntityCoordinates coordinates)
    {
        var bounds = ColliderAABB;
        var mapCoords = TransformSystem.ToMapCoordinates(coordinates);
        var (x, y) = mapCoords.Position;

        var collisionBox = Box2.FromDimensions(
            bounds.Left + x,
            bounds.Bottom + y,
            bounds.Width,
            bounds.Height);

        return _physicsSystem.TryCollideRect(collisionBox, mapCoords.MapId);
    }

    public Vector2 ScreenToWorld(Vector2 point)
    {
        return _eyeManager.ScreenToMap(point).Position;
    }

    public EntityCoordinates ScreenToCursorGrid(ScreenCoordinates coords)
    {
        var mapCoords = _eyeManager.PixelToMap(coords.Position);
        if (!MapManager.TryFindGridAt(mapCoords, out var gridUid, out _))
        return TransformSystem.ToCoordinates(mapCoords);

        return TransformSystem.ToCoordinates(gridUid, mapCoords);
    }

    private void RequestEntityPlacements(IReadOnlyList<EntityCoordinates> coordinates)
    {
        if (CurrentPermission?.EntityType is not { Length: > 0 } entityType)
            return;

        var direction = GetPlacementDirection(coordinates[0]);
        RaisePredictiveEvent(new RequestEntityPlacementEvent(
            entityType,
            coordinates.Select(coords => GetNetCoordinates(coords)).ToArray(),
            direction,
            Replacement));
    }

    private void RequestTilePlacements(IReadOnlyList<EntityCoordinates> coordinates)
    {
        if (CurrentPermission is not TilePlacementInformation tileInfo)
            return;

        var direction = GetTilePlacementDirection(coordinates[0]);
        RaisePredictiveEvent(new RequestTilePlacementEvent(
            tileInfo.TileType,
            coordinates.Select(coords => GetNetCoordinates(coords)).ToArray(),
            direction,
            Mirrored,
            (float) GetTilePlacementAngle(coordinates[0]).Theta));
    }

    public Angle GetPlacementAngle(EntityCoordinates coordinates)
    {
        var angle = Direction.ToAngle() - EyeManager.CurrentEye.Rotation;

        if (TryComp(coordinates.EntityId, out TransformComponent? parentTransform))
            angle -= TransformSystem.GetWorldRotation(parentTransform);

        return angle;
    }

    public Direction GetPlacementDirection(EntityCoordinates coordinates)
    {
        return GetPlacementAngle(coordinates).GetCardinalDir();
    }

    public Angle GetTilePlacementAngle(EntityCoordinates coordinates)
    {
        if (TransformSystem.GetGrid(coordinates) != null)
            return Direction.ToAngle();

        var angle = Direction.ToAngle() - EyeManager.CurrentEye.Rotation;

        if (TryComp(coordinates.EntityId, out TransformComponent? parentTransform))
            angle -= TransformSystem.GetWorldRotation(parentTransform);

        return angle;
    }

    public Direction GetTilePlacementDirection(EntityCoordinates coordinates)
    {
        return GetTilePlacementAngle(coordinates).GetCardinalDir();
    }

    private sealed class DefaultEntityHijack : PlacementHijack
    {
        public override bool CommitPlacement(IReadOnlyList<EntityCoordinates> coordinates)
        {
            Manager.RequestEntityPlacements(coordinates);
            return true;
        }
    }

    private sealed class DefaultTileHijack : PlacementHijack
    {
        public override bool CommitPlacement(IReadOnlyList<EntityCoordinates> coordinates)
        {
            Manager.RequestTilePlacements(coordinates);
            return true;
        }
    }

    public enum PlacementTypes : byte
    {
        None = 0,
        Line = 1,
        Grid = 2
    }

    internal PlacementModePrototype? CurrentModePrototype =>
        CurrentMode is { } mode && PrototypeManager.TryIndex(mode, out var proto) ? proto : null;

    private bool HasCurrentModeLine() => CurrentModePrototype?.HasLineMode ?? false;

    private bool HasCurrentModeGrid() => CurrentModePrototype?.HasGridMode ?? false;

    private bool IsCurrentModeRangeRequired() => CurrentModePrototype?.RangeRequired ?? false;
}
