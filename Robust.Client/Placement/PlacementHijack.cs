using System.Collections.Generic;
using Robust.Shared.GameObjects;
using Robust.Shared.Map;

namespace Robust.Client.Placement;

public interface IPlacementHijack
{
    bool CanRotate { get; }

    bool CommitPlacement(IReadOnlyList<EntityCoordinates> coordinates);

    bool HijackDeletion(EntityCoordinates coordinates);

    bool HijackDeletion(EntityUid entity);

    bool UpdatePreview(IReadOnlyList<EntityCoordinates> coordinates);

    void StartHijack(PlacementManagerSystem manager);

    void ClearPreview();
}

public abstract class PlacementHijack : IPlacementHijack
{
    public PlacementManagerSystem Manager { get; internal set; } = default!;
    public virtual bool CanRotate => true;

    public virtual bool CommitPlacement(IReadOnlyList<EntityCoordinates> coordinates)
    {
        return false;
    }

    public virtual bool HijackDeletion(EntityCoordinates coordinates)
    {
        return false;
    }

    public virtual bool HijackDeletion(EntityUid entity)
    {
        return false;
    }

    public virtual bool UpdatePreview(IReadOnlyList<EntityCoordinates> coordinates)
    {
        return false;
    }

    public virtual void StartHijack(PlacementManagerSystem manager)
    {
        Manager = manager;
    }

    public virtual void ClearPreview()
    {
    }
}
