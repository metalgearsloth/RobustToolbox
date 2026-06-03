using Robust.Shared.GameObjects;
using Robust.Shared.GameStates;
using Robust.Shared.Prototypes;
using Robust.Shared.Serialization.Manager.Attributes;

namespace Robust.Shared.Audio.Components;

/// <summary>
/// Overrides the audio occlusion density used when this entity blocks sound propagation.
/// </summary>
[RegisterComponent, NetworkedComponent, AutoGenerateComponentState]
public sealed partial class AudioOccluderComponent : Component
{
    /// <summary>
    /// Multiplier applied to the ray penetration depth through this entity.
    /// Higher values muffle and attenuate audio more strongly.
    /// </summary>
    [DataField, AutoNetworkedField]
    public float Density = 0.8f;

    /// <summary>
    /// Optional material profile used when audio passes through this occluder.
    /// If unset, the engine default occlusion filter coefficients are used.
    /// </summary>
    [DataField, AutoNetworkedField]
    public ProtoId<AudioFilterPrototype>? Material;
}
