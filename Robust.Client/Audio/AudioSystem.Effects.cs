using System;
using System.Collections.Generic;
using Robust.Client;
using Robust.Client.Audio.Effects;
using Robust.Shared.Audio;
using Robust.Shared.Audio.Components;
using Robust.Shared.Audio.Effects;
using Robust.Shared.GameObjects;
using Robust.Shared.IoC;
using Robust.Shared.Prototypes;

namespace Robust.Client.Audio;

public sealed partial class AudioSystem
{
    [Dependency] private IBaseClient _baseClient = default!;

    private readonly Dictionary<ProtoId<AudioReverbPrototype>, PrototypeReverbEntry> _prototypeReverbs = new();

    protected override void InitializeEffect()
    {
        base.InitializeEffect();

        SubscribeLocalEvent<AudioEffectComponent, ComponentAdd>(OnEffectAdd);
        SubscribeLocalEvent<AudioEffectComponent, AfterAutoHandleStateEvent>(OnEffectState);
        SubscribeLocalEvent<AudioEffectComponent, ComponentShutdown>(OnEffectShutdown);

        SubscribeLocalEvent<AudioAuxiliaryComponent, ComponentAdd>(OnAuxiliaryAdd);
        SubscribeLocalEvent<AudioAuxiliaryComponent, AfterAutoHandleStateEvent>(OnAuxiliaryState);
        SubscribeLocalEvent<AudioAuxiliaryComponent, ComponentShutdown>(OnAuxiliaryShutdown);

        SubscribeLocalEvent<PrototypesReloadedEventArgs>(OnReverbPrototypesReloaded);
        _audio.AudioContextReset += OnAudioContextReset;
        _baseClient.RunLevelChanged += OnRunLevelChanged;

        if (ShouldKeepSessionReverbsLoaded(_baseClient.RunLevel))
            EnsurePreloadedReverbs();
    }

    public override void Shutdown()
    {
        _audio.AudioContextReset -= OnAudioContextReset;
        _baseClient.RunLevelChanged -= OnRunLevelChanged;
        DisposePrototypeReverbs();
        base.Shutdown();
    }

    private void OnRunLevelChanged(object? sender, RunLevelChangedEventArgs args)
    {
        if (args.NewLevel == ClientRunLevel.Initialize)
        {
            DisposePrototypeReverbs();
            return;
        }

        if (ShouldKeepSessionReverbsLoaded(args.NewLevel))
            EnsurePreloadedReverbs();
    }

    private void OnEffectAdd(EntityUid uid, AudioEffectComponent component, ComponentAdd args)
    {
        component.Effect = new AudioEffect(_audio);
    }

    private void OnEffectState(EntityUid uid, AudioEffectComponent component, ref AfterAutoHandleStateEvent args)
    {
        ApplyRuntimeEffect(component);
    }

    private void OnEffectShutdown(EntityUid uid, AudioEffectComponent component, ComponentShutdown args)
    {
        if (component.Effect is AudioEffect effect)
            effect.Dispose();
    }

    private void OnAuxiliaryAdd(EntityUid uid, AudioAuxiliaryComponent component, ComponentAdd args)
    {
        component.Auxiliary = new AuxiliaryAudio();
        ApplyRuntimeAuxiliary(component);
    }

    private void OnAuxiliaryState(EntityUid uid, AudioAuxiliaryComponent component, ref AfterAutoHandleStateEvent args)
    {
        ApplyRuntimeAuxiliary(component);
    }

    private void OnAuxiliaryShutdown(EntityUid uid, AudioAuxiliaryComponent component, ComponentShutdown args)
    {
        if (component.Auxiliary is AuxiliaryAudio auxiliary)
            auxiliary.Dispose();
    }

    private void OnReverbPrototypesReloaded(PrototypesReloadedEventArgs args)
    {
        if (!args.WasModified<AudioReverbPrototype>())
            return;

        RebuildReverbState();
    }

    private void OnAudioContextReset()
    {
        RebuildRuntimeEffects();
        RebuildReverbState();
    }

    private void RebuildRuntimeEffects()
    {
        var effectQuery = AllEntityQuery<AudioEffectComponent>();
        while (effectQuery.MoveNext(out var effectComponent))
        {
            if (effectComponent.Effect is AudioEffect oldEffect)
                oldEffect.Dispose();

            effectComponent.Effect = new AudioEffect(_audio);
            ApplyRuntimeEffect(effectComponent);
        }

        var auxiliaryQuery = AllEntityQuery<AudioAuxiliaryComponent>();
        while (auxiliaryQuery.MoveNext(out var auxiliaryComponent))
        {
            if (auxiliaryComponent.Auxiliary is AuxiliaryAudio oldAuxiliary)
                oldAuxiliary.Dispose();

            auxiliaryComponent.Auxiliary = new AuxiliaryAudio();
            ApplyRuntimeAuxiliary(auxiliaryComponent);
        }
    }

    private void RebuildReverbState()
    {
        DisposePrototypeReverbs();

        if (ShouldKeepSessionReverbsLoaded(_baseClient.RunLevel))
            EnsurePreloadedReverbs();

        var query = AllEntityQuery<AudioComponent>();
        while (query.MoveNext(out var component))
        {
            ApplySourceEffect(component);
        }
    }

    private static bool ShouldKeepSessionReverbsLoaded(ClientRunLevel runLevel)
    {
        return runLevel == ClientRunLevel.Connected ||
               runLevel == ClientRunLevel.InGame ||
               runLevel == ClientRunLevel.SinglePlayerGame;
    }

    private void EnsurePreloadedReverbs()
    {
        foreach (var prototype in ProtoMan.EnumeratePrototypes<AudioReverbPrototype>())
        {
            if (!prototype.Preload || _prototypeReverbs.ContainsKey(prototype.ID))
                continue;

            _prototypeReverbs[prototype.ID] = CreatePrototypeReverb(prototype);
        }
    }

    private void DisposePrototypeReverbs()
    {
        foreach (var reverb in _prototypeReverbs.Values)
        {
            reverb.Dispose();
        }

        _prototypeReverbs.Clear();
    }

    private PrototypeReverbEntry CreatePrototypeReverb(AudioReverbPrototype prototype)
    {
        var effect = new AudioEffect(_audio);
        AudioEffectUtility.Copy(prototype, effect);

        var auxiliary = new AuxiliaryAudio();
        auxiliary.SetEffect(effect);
        return new PrototypeReverbEntry(effect, auxiliary);
    }

    private bool TryGetPrototypeAuxiliary(ProtoId<AudioReverbPrototype>? reverbId, out IAuxiliaryAudio? auxiliary)
    {
        auxiliary = null;
        if (reverbId == null)
            return false;

        var id = reverbId.Value;

        if (!_prototypeReverbs.TryGetValue(id, out var reverb))
        {
            if (!ProtoMan.TryIndex<AudioReverbPrototype>(id, out var prototype))
                return false;

            reverb = CreatePrototypeReverb(prototype);
            _prototypeReverbs[id] = reverb;
        }

        auxiliary = reverb.Auxiliary;
        return true;
    }

    private void ApplyRuntimeEffect(AudioEffectComponent component)
    {
        AudioEffectUtility.Copy(component, component.Effect);
    }

    private void ApplyRuntimeAuxiliary(AudioAuxiliaryComponent component)
    {
        if (TryComp<AudioEffectComponent>(component.Effect, out var effectComp))
        {
            component.Auxiliary.SetEffect(effectComp.Effect);
        }
        else
        {
            component.Auxiliary.SetEffect(null);
        }
    }

    private void ApplySourceEffect(AudioComponent audio)
    {
        try
        {
            if (TryComp<AudioAuxiliaryComponent>(audio.Auxiliary, out var auxiliaryComp))
            {
                audio.Source.SetAuxiliary(auxiliaryComp.Auxiliary);
                return;
            }

            if (TryGetPrototypeAuxiliary(audio.Reverb, out var prototypeAuxiliary))
            {
                audio.Source.SetAuxiliary(prototypeAuxiliary);
                return;
            }

            audio.Source.SetAuxiliary(null);
        }
        catch (ObjectDisposedException)
        {
            // Device rebuild fallbacks dispose live sources underneath us. Reapplication happens when those
            // sources are recreated, so a disposed source can be ignored here.
        }
    }

    public override void SetAuxiliary(EntityUid uid, AudioComponent audio, EntityUid? auxUid)
    {
        base.SetAuxiliary(uid, audio, auxUid);
        ApplySourceEffect(audio);
    }

    public override void SetEffect(EntityUid auxUid, AudioAuxiliaryComponent aux, EntityUid? effectUid)
    {
        base.SetEffect(auxUid, aux, effectUid);
        ApplyRuntimeAuxiliary(aux);
    }

    public override void SetReverb(EntityUid uid, AudioComponent audio, ProtoId<AudioReverbPrototype>? reverbId)
    {
        base.SetReverb(uid, audio, reverbId);
        ApplySourceEffect(audio);
    }

    public override void SetReverb(EntityUid effectUid, AudioEffectComponent effectComp, IAudioEffect reverb)
    {
        base.SetReverb(effectUid, effectComp, reverb);
        ApplyRuntimeEffect(effectComp);
    }

    public override void SetReverb(EntityUid effectUid, AudioEffectComponent effectComp, ReverbProperties reverb)
    {
        base.SetReverb(effectUid, effectComp, reverb);
        ApplyRuntimeEffect(effectComp);
    }

    private sealed class PrototypeReverbEntry(AudioEffect effect, AuxiliaryAudio auxiliary) : IDisposable
    {
        public readonly AudioEffect Effect = effect;
        public readonly AuxiliaryAudio Auxiliary = auxiliary;

        public void Dispose()
        {
            Auxiliary.Dispose();
            Effect.Dispose();
        }
    }
}
