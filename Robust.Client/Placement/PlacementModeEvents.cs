using Robust.Client.Graphics;
using Robust.Shared.Map;

namespace Robust.Client.Placement;

public sealed class PlacementAlignEvent
{
    public PlacementAlignEvent(PlacementContext context, ScreenCoordinates mouseScreen)
    {
        Context = context;
        MouseScreen = mouseScreen;
    }

    public PlacementContext Context { get; }
    public ScreenCoordinates MouseScreen { get; }
}

public sealed class PlacementValidationEvent
{
    public PlacementValidationEvent(PlacementContext context, EntityCoordinates position)
    {
        Context = context;
        Position = position;
    }

    public PlacementContext Context { get; }
    public EntityCoordinates Position { get; }
    public bool Valid { get; set; } = true;
}

public sealed class PlacementRenderEvent
{
    public PlacementRenderEvent(PlacementContext context, DrawingHandleWorld worldHandle)
    {
        Context = context;
        WorldHandle = worldHandle;
    }

    public PlacementContext Context { get; }
    public DrawingHandleWorld WorldHandle { get; }
}
