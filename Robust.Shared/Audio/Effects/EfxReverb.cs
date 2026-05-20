using System.Numerics;
using Robust.Shared.Maths;

namespace Robust.Shared.Audio.Effects;

/// <summary>
/// Runtime EFX EAX reverb data that can be created and modified in code.
/// </summary>
public sealed class EfxReverb : IAudioEffect
{
    public float Density { get; set; }
    public float Diffusion { get; set; }
    public float Gain { get; set; }
    public float GainHF { get; set; }
    public float GainLF { get; set; }
    public float DecayTime { get; set; }
    public float DecayHFRatio { get; set; }
    public float DecayLFRatio { get; set; }
    public float ReflectionsGain { get; set; }
    public float ReflectionsDelay { get; set; }
    public Vector3 ReflectionsPan { get; set; }
    public float LateReverbGain { get; set; }
    public float LateReverbDelay { get; set; }
    public Vector3 LateReverbPan { get; set; }
    public float EchoTime { get; set; }
    public float EchoDepth { get; set; }
    public float ModulationTime { get; set; }
    public float ModulationDepth { get; set; }
    public float AirAbsorptionGainHF { get; set; }
    public float HFReference { get; set; }
    public float LFReference { get; set; }
    public float RoomRolloffFactor { get; set; }
    public int DecayHFLimit { get; set; }

    public EfxReverb()
    {
    }

    public EfxReverb(IAudioEffect source)
    {
        AudioEffectUtility.Copy(source, this);
    }

    public EfxReverb(ReverbProperties source)
    {
        AudioEffectUtility.Copy(source, this);
    }
}

public static class AudioEffectUtility
{
    public static void Copy(IAudioEffect source, IAudioEffect target)
    {
        target.Density = source.Density;
        target.Diffusion = source.Diffusion;
        target.Gain = source.Gain;
        target.GainHF = source.GainHF;
        target.GainLF = source.GainLF;
        target.DecayTime = source.DecayTime;
        target.DecayHFRatio = source.DecayHFRatio;
        target.DecayLFRatio = source.DecayLFRatio;
        target.ReflectionsGain = source.ReflectionsGain;
        target.ReflectionsDelay = source.ReflectionsDelay;
        target.ReflectionsPan = source.ReflectionsPan;
        target.LateReverbGain = source.LateReverbGain;
        target.LateReverbDelay = source.LateReverbDelay;
        target.LateReverbPan = source.LateReverbPan;
        target.EchoTime = source.EchoTime;
        target.EchoDepth = source.EchoDepth;
        target.ModulationTime = source.ModulationTime;
        target.ModulationDepth = source.ModulationDepth;
        target.AirAbsorptionGainHF = source.AirAbsorptionGainHF;
        target.HFReference = source.HFReference;
        target.LFReference = source.LFReference;
        target.RoomRolloffFactor = source.RoomRolloffFactor;
        target.DecayHFLimit = source.DecayHFLimit;
    }

    public static void Copy(ReverbProperties source, IAudioEffect target)
    {
        target.Density = source.Density;
        target.Diffusion = source.Diffusion;
        target.Gain = source.Gain;
        target.GainHF = source.GainHF;
        target.GainLF = source.GainLF;
        target.DecayTime = source.DecayTime;
        target.DecayHFRatio = source.DecayHFRatio;
        target.DecayLFRatio = source.DecayLFRatio;
        target.ReflectionsGain = source.ReflectionsGain;
        target.ReflectionsDelay = source.ReflectionsDelay;
        target.ReflectionsPan = source.ReflectionsPan;
        target.LateReverbGain = source.LateReverbGain;
        target.LateReverbDelay = source.LateReverbDelay;
        target.LateReverbPan = source.LateReverbPan;
        target.EchoTime = source.EchoTime;
        target.EchoDepth = source.EchoDepth;
        target.ModulationTime = source.ModulationTime;
        target.ModulationDepth = source.ModulationDepth;
        target.AirAbsorptionGainHF = source.AirAbsorptionGainHF;
        target.HFReference = source.HFReference;
        target.LFReference = source.LFReference;
        target.RoomRolloffFactor = source.RoomRolloffFactor;
        target.DecayHFLimit = source.DecayHFLimit;
    }
}
