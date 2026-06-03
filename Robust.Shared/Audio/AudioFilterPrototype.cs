using Robust.Shared.Prototypes;
using Robust.Shared.Serialization.Manager.Attributes;

namespace Robust.Shared.Audio;

/// <summary>
/// Defines reusable audio filter behavior for source-authored filters and occluding materials.
/// </summary>
[Prototype]
public sealed partial class AudioFilterPrototype : IPrototype
{
    [IdDataField]
    public string ID { get; private set; } = default!;

    /// <summary>
    /// Direct source gain multiplier when this filter is applied directly to an audio source.
    /// </summary>
    [DataField]
    public float DirectGain = 1f;

    /// <summary>
    /// High-frequency gain multiplier when this filter is applied directly to an audio source.
    /// </summary>
    [DataField]
    public float HighFrequencyGain = 1f;

    /// <summary>
    /// Direct gain absorption coefficient per weighted meter of occluder penetration.
    /// </summary>
    [DataField]
    public float DirectAbsorption = 0.7f;

    /// <summary>
    /// High-frequency absorption coefficient per weighted meter of occluder penetration.
    /// </summary>
    [DataField]
    public float HighFrequencyAbsorption = 1.4f;

    /// <summary>
    /// Minimum direct gain contribution from one occluder using this filter.
    /// </summary>
    [DataField]
    public float MinDirectGain = 0.05f;

    /// <summary>
    /// Minimum high-frequency gain contribution from one occluder using this filter.
    /// </summary>
    [DataField]
    public float MinHighFrequencyGain = 0.05f;
}

/// <summary>
/// Effective audio filter state after combining source filters and occlusion.
/// </summary>
[DataDefinition]
public partial struct AudioFilterParameters
{
    public static readonly AudioFilterParameters Default = new();

    [DataField]
    public float DirectGain = 1f;

    [DataField]
    public float HighFrequencyGain = 1f;

    public AudioFilterParameters()
    {
    }
}
