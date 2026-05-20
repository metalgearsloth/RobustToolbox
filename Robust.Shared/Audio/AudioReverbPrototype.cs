using System.Numerics;
using Robust.Shared.Audio.Effects;
using Robust.Shared.Maths;
using Robust.Shared.Prototypes;
using Robust.Shared.Serialization.Manager.Attributes;

namespace Robust.Shared.Audio;

/// <summary>
/// Prototype definition for an OpenAL EFX EAX reverb preset.
/// </summary>
[Prototype]
public sealed partial class AudioReverbPrototype : IPrototype, IAudioEffect
{
    [IdDataField]
    public string ID { get; private set; } = default!;

    /// <summary>
    /// If true, the client keeps this reverb loaded even before any sound uses it.
    /// </summary>
    [DataField]
    public bool Preload { get; private set; }

    [DataField] public float Density { get; set; }
    [DataField] public float Diffusion { get; set; }
    [DataField] public float Gain { get; set; }
    [DataField("gainHf")] public float GainHF { get; set; }
    [DataField("gainLf")] public float GainLF { get; set; }
    [DataField] public float DecayTime { get; set; }
    [DataField("decayHfRatio")] public float DecayHFRatio { get; set; }
    [DataField("decayLfRatio")] public float DecayLFRatio { get; set; }
    [DataField] public float ReflectionsGain { get; set; }
    [DataField] public float ReflectionsDelay { get; set; }
    [DataField] public Vector3 ReflectionsPan { get; set; }
    [DataField] public float LateReverbGain { get; set; }
    [DataField] public float LateReverbDelay { get; set; }
    [DataField] public Vector3 LateReverbPan { get; set; }
    [DataField] public float EchoTime { get; set; }
    [DataField] public float EchoDepth { get; set; }
    [DataField] public float ModulationTime { get; set; }
    [DataField] public float ModulationDepth { get; set; }
    [DataField("airAbsorptionGainHf")] public float AirAbsorptionGainHF { get; set; }
    [DataField("hfReference")] public float HFReference { get; set; }
    [DataField("lfReference")] public float LFReference { get; set; }
    [DataField] public float RoomRolloffFactor { get; set; }
    [DataField("decayHfLimit")] public int DecayHFLimit { get; set; }
}
