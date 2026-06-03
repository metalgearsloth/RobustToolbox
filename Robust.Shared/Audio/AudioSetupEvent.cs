using Robust.Shared.Audio.Components;
using Robust.Shared.GameObjects;
using Robust.Shared.Map;
using Robust.Shared.Prototypes;

namespace Robust.Shared.Audio;

/// <summary>
/// Raised while an audio entity is being set up, before it is initialized.
/// Handlers can assign prototype-backed EFX to the audio component.
/// </summary>
public sealed class AudioSetupEvent(
    Entity<AudioComponent> audio,
    ResolvedSoundSpecifier? specifier,
    AudioParams audioParams,
    EntityCoordinates? coordinates)
{
    public readonly Entity<AudioComponent> Audio = audio;
    public readonly ResolvedSoundSpecifier? Specifier = specifier;
    public readonly AudioParams AudioParams = audioParams;
    public readonly EntityCoordinates? Coordinates = coordinates;

    /// <summary>
    /// Reverb prototype to apply to this audio entity.
    /// </summary>
    public ProtoId<AudioReverbPrototype>? Reverb;
}
