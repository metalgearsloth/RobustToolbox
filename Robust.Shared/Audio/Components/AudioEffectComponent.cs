using System.Numerics;
using Robust.Shared.Audio.Effects;
using Robust.Shared.Audio.Systems;
using Robust.Shared.GameObjects;
using Robust.Shared.GameStates;
using Robust.Shared.Serialization.Manager.Attributes;
using Robust.Shared.ViewVariables;

namespace Robust.Shared.Audio.Components;

/// <summary>
/// Stores OpenAL audio effect data that can be bound to an <see cref="AudioAuxiliaryComponent"/>.
/// </summary>
[RegisterComponent, NetworkedComponent, Access(typeof(SharedAudioSystem)), AutoGenerateComponentState(true)]
public sealed partial class AudioEffectComponent : Component, IAudioEffect
{
    [ViewVariables]
    internal IAudioEffect Effect = new DummyAudioEffect();

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float Density { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float Diffusion { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float Gain { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float GainHF { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float GainLF { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float DecayTime { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float DecayHFRatio { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float DecayLFRatio { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float ReflectionsGain { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float ReflectionsDelay { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public Vector3 ReflectionsPan { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float LateReverbGain { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float LateReverbDelay { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public Vector3 LateReverbPan { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float EchoTime { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float EchoDepth { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float ModulationTime { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float ModulationDepth { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float AirAbsorptionGainHF { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float HFReference { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float LFReference { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public float RoomRolloffFactor { get; set; }

    /// <inheritdoc />
    [DataField, AutoNetworkedField]
    public int DecayHFLimit { get; set; }
}
