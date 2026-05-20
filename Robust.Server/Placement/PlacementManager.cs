using System;
using Robust.Server.Player;
using Robust.Shared.GameObjects;
using Robust.Shared.IoC;
using Robust.Shared.Map;
using Robust.Shared.Placement;
using Robust.Shared.Player;

namespace Robust.Server.Placement;

public sealed partial class PlacementManagerSystem : SharedPlacementManagerSystem
{
    [Dependency] private IPlayerManager _playerManager = default!;
    [Dependency] private ITileDefinitionManager _tileDefinitionManager = default!;

    public Func<PlacementRequestEvent, EntitySessionEventArgs, bool>? AllowPlacementFunc { get; set; }

    protected override bool IsPlacementRequestAllowed(PlacementRequestEvent ev, EntitySessionEventArgs args)
    {
        return AllowPlacementFunc?.Invoke(ev, args) ?? true;
    }

    public void SendPlacementBegin(EntityUid mob, int range, string objectType, string alignOption, bool useEditorContext = true)
    {
        if (!_playerManager.TryGetSessionByEntity(mob, out var actor))
            return;

        RaiseNetworkEvent(new BeginEntityPlacementEvent(range, objectType, alignOption, useEditorContext), actor.Channel);
    }

    public void SendPlacementBeginTile(EntityUid mob, int range, string tileType, string alignOption, bool useEditorContext = true)
    {
        if (!_playerManager.TryGetSessionByEntity(mob, out var actor))
            return;

        RaiseNetworkEvent(
            new BeginTilePlacementEvent(range, _tileDefinitionManager[tileType].TileId, alignOption, useEditorContext),
            actor.Channel);
    }

    public void SendPlacementCancel(EntityUid mob)
    {
        if (!_playerManager.TryGetSessionByEntity(mob, out var actor))
            return;

        RaiseNetworkEvent(new CancelPlacementEvent(), actor.Channel);
    }

    public void StartBuilding(EntityUid mob, int range, string objectType, string alignOption, bool useEditorContext = true)
    {
        SendPlacementBegin(mob, range, objectType, alignOption, useEditorContext);
    }

    public void StartBuildingTile(EntityUid mob, int range, string tileType, string alignOption, bool useEditorContext = true)
    {
        SendPlacementBeginTile(mob, range, tileType, alignOption, useEditorContext);
    }

    public void CancelBuilding(EntityUid mob)
    {
        SendPlacementCancel(mob);
    }
}
