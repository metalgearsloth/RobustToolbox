using Robust.Shared.GameObjects;

namespace Robust.Shared.Placement;

public abstract class PlacementInformation
{
    public abstract bool IsTile { get; }

    public string? EntityType => this is EntityPlacementInformation entity ? entity.EntityType : null;

    public int TileType => this is TilePlacementInformation tile ? tile.TileType : 0;

    /// <summary>
    /// ID of the mob that initiated this placement mode, if any.
    /// </summary>
    public EntityUid MobUid { get; set; }

    /// <summary>
    /// Specifies the placement alignment mode.
    /// </summary>
    public string? PlacementOption { get; set; }

    /// <summary>
    /// Determines the max range at which the target can be placed.
    /// </summary>
    public int Range { get; set; }

    /// <summary>
    /// Sets whether the input context should switch to editor mode.
    /// </summary>
    public bool UseEditorContext { get; set; } = true;
}

public sealed class EntityPlacementInformation : PlacementInformation
{
    public override bool IsTile => false;

    public new string EntityType { get; set; } = string.Empty;
}

public sealed class TilePlacementInformation : PlacementInformation
{
    public override bool IsTile => true;

    public new int TileType { get; set; }
}
