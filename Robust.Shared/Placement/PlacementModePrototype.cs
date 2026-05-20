using Robust.Shared.Prototypes;
using Robust.Shared.Serialization.Manager.Attributes;

namespace Robust.Shared.Placement;

[Prototype("placementMode")]
public sealed partial class PlacementModePrototype : IPrototype
{
    [IdDataField]
    public string ID { get; private set; } = string.Empty;

    [DataField]
    public bool HasLineMode { get; private set; }

    [DataField]
    public bool HasGridMode { get; private set; }

    [DataField]
    public bool RangeRequired { get; private set; }
}
