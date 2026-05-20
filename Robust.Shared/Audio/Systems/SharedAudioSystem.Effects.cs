using Robust.Shared.Audio;
using Robust.Shared.Audio.Components;
using Robust.Shared.Audio.Effects;
using Robust.Shared.GameObjects;
using Robust.Shared.Map;
using Robust.Shared.Utility;

namespace Robust.Shared.Audio.Systems;

public abstract partial class SharedAudioSystem
{
    protected virtual void InitializeEffect()
    {
    }

    /// <summary>
    /// Creates an auxiliary audio slot that can have an audio effect applied to it.
    /// </summary>
    public virtual (EntityUid Entity, AudioAuxiliaryComponent Component) CreateAuxiliary()
    {
        var ent = Spawn(null, MapCoordinates.Nullspace);
        var comp = AddComp<AudioAuxiliaryComponent>(ent);
        return (ent, comp);
    }

    /// <summary>
    /// Creates a runtime audio effect that can be used with an auxiliary audio slot.
    /// </summary>
    public virtual (EntityUid Entity, AudioEffectComponent Component) CreateEffect()
    {
        var ent = Spawn(null, MapCoordinates.Nullspace);
        var comp = AddComp<AudioEffectComponent>(ent);
        return (ent, comp);
    }

    /// <summary>
    /// Sets a runtime auxiliary effect slot for a specified audio source.
    /// This clears any prototype-backed reverb on the source.
    /// </summary>
    public virtual void SetAuxiliary(EntityUid uid, AudioComponent audio, EntityUid? auxUid)
    {
        DebugTools.Assert(auxUid == null || HasComp<AudioAuxiliaryComponent>(auxUid));
        audio.Auxiliary = auxUid;
        audio.Reverb = null;
        Dirty(uid, audio);
    }

    /// <summary>
    /// Sets the audio effect for a specified auxiliary effect slot.
    /// </summary>
    public virtual void SetEffect(EntityUid auxUid, AudioAuxiliaryComponent aux, EntityUid? effectUid)
    {
        DebugTools.Assert(effectUid == null || HasComp<AudioEffectComponent>(effectUid));
        aux.Effect = effectUid;
        Dirty(auxUid, aux);
    }

    /// <summary>
    /// Sets a prototype-backed reverb on the specified audio source.
    /// This clears any runtime auxiliary effect slot on the source.
    /// </summary>
    public virtual void SetReverb(EntityUid uid, AudioComponent audio, string? reverbId)
    {
        if (!string.IsNullOrWhiteSpace(reverbId))
            DebugTools.Assert(ProtoMan.HasIndex<AudioReverbPrototype>(reverbId));

        audio.Reverb = string.IsNullOrWhiteSpace(reverbId) ? null : reverbId;
        audio.Auxiliary = null;
        Dirty(uid, audio);
    }

    /// <summary>
    /// Copies one EFX reverb definition into another.
    /// </summary>
    public virtual void SetReverb(EntityUid effectUid, AudioEffectComponent effectComp, IAudioEffect reverb)
    {
        AudioEffectUtility.Copy(reverb, effectComp);
        Dirty(effectUid, effectComp);
    }

    public virtual void SetReverb(EntityUid effectUid, AudioEffectComponent effectComp, ReverbProperties reverb)
    {
        AudioEffectUtility.Copy(reverb, effectComp);
        Dirty(effectUid, effectComp);
    }
}
