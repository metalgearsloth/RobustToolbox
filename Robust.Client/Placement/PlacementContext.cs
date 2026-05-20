using Robust.Shared.Map;
using Robust.Shared.Map.Components;
using Robust.Shared.Maths;
using Robust.Shared.Placement;
using Robust.Shared.Prototypes;

namespace Robust.Client.Placement;

public sealed class PlacementContext
{
    public PlacementContext(ProtoId<PlacementModePrototype> modeId)
    {
        ModeId = modeId;
    }

    public ProtoId<PlacementModePrototype> ModeId { get; }

    /// <summary>
    /// Holds the current tile we are hovering our mouse over.
    /// </summary>
    public TileRef CurrentTile { get; set; }

    /// <summary>
    /// Local coordinates of our cursor on the map.
    /// </summary>
    public EntityCoordinates MouseCoords { get; set; }

    public MapGridComponent? Grid { get; set; }

    public float SnapSize { get; set; } = 1f;

    /// <summary>
    /// Used for line and grid placement to determine how spaced apart the entities should be.
    /// </summary>
    public float GridDistancing { get; set; } = 1f;

    /// <summary>
    /// Color set on entity previews when they have a valid spawn position.
    /// </summary>
    public Color ValidPlaceColor { get; set; } = new(48, 255, 48, 90);

    /// <summary>
    /// Color set on entity previews when they have an invalid spawn position.
    /// </summary>
    public Color InvalidPlaceColor { get; set; } = new(255, 48, 48, 90);
}
