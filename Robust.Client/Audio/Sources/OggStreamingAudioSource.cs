using System;
using System.IO;
using System.Numerics;
using NVorbis;
using Robust.Client.ResourceManagement;
using Robust.Shared.Audio;
using Robust.Shared.Audio.Effects;
using Robust.Shared.Audio.Sources;
using Robust.Shared.ContentPack;
using Robust.Shared.Utility;

namespace Robust.Client.Audio.Sources;

internal sealed class OggStreamingAudioSource : IAudioSource, IStreamingAudioSource
{
    private const int BufferCount = 4;
    private const int BufferDurationMs = 250;

    private readonly AudioManager _manager;
    private readonly IResourceManager _resourceManager;
    private readonly ResPath _path;
    private readonly IBufferedAudioSource _source;

    private Stream? _stream;
    private VorbisReader? _reader;
    private int _channels;
    private int _framesPerBuffer;
    private float[] _decodeBuffer = Array.Empty<float>();
    private float[] _stereoBuffer = Array.Empty<float>();
    private int _queuedBuffers;
    private bool _disposed;
    private bool _looping;

    public bool Disposed => _disposed;

    public OggStreamingAudioSource(
        AudioManager manager,
        IResourceManager resourceManager,
        ResPath path,
        IBufferedAudioSource source)
    {
        _manager = manager;
        _resourceManager = resourceManager;
        _path = path;
        _source = source;

        OpenReader();
        PrimeBuffers();
        _manager.RegisterStreamingSource(this);
    }

    private void OpenReader()
    {
        _stream?.Dispose();
        _reader?.Dispose();

        _stream = _resourceManager.ContentFileRead(_path);
        _reader = new VorbisReader(_stream, false);
        _reader.Initialize();

        _channels = _reader.Channels;
        if (_channels is < 1 or > 2)
            throw new InvalidOperationException("Streaming OGG only supports mono or stereo audio.");

        _source.SampleRate = _reader.SampleRate;
        _source.Mono = false;

        _framesPerBuffer = Math.Max(1, _reader.SampleRate * BufferDurationMs / 1000);
        _decodeBuffer = new float[_framesPerBuffer * _channels];
        _stereoBuffer = new float[_framesPerBuffer * 2];
    }

    private void PrimeBuffers()
    {
        Span<int> handles = stackalloc int[BufferCount];

        for (var i = 0; i < BufferCount; i++)
        {
            if (!FillBuffer(i))
                break;

            handles[_queuedBuffers] = i;
            _queuedBuffers++;
        }

        if (_queuedBuffers > 0)
            _source.QueueBuffers(handles[.._queuedBuffers]);
    }

    private bool FillBuffer(int handle)
    {
        if (_reader == null)
            return false;

        var frames = _reader.ReadSamples(_decodeBuffer);
        if (frames == 0)
        {
            if (!_looping)
                return false;

            OpenReader();
            frames = _reader!.ReadSamples(_decodeBuffer);
            if (frames == 0)
                return false;
        }

        if (_channels == 1)
        {
            for (var i = 0; i < frames; i++)
            {
                var sample = _decodeBuffer[i];
                var stereoIndex = i * 2;
                _stereoBuffer[stereoIndex] = sample;
                _stereoBuffer[stereoIndex + 1] = sample;
            }
        }
        else
        {
            Array.Copy(_decodeBuffer, _stereoBuffer, frames * 2);
        }

        _source.WriteBuffer(handle, _stereoBuffer.AsSpan(0, frames * 2));
        return true;
    }

    public void Pump()
    {
        if (_disposed)
            return;

        var processed = _source.GetNumberOfBuffersProcessed();
        if (processed == 0)
            return;

        Span<int> handles = stackalloc int[processed];
        _source.GetBuffersProcessed(handles);
        _queuedBuffers -= processed;

        var requeue = 0;
        for (var i = 0; i < handles.Length; i++)
        {
            if (!FillBuffer(handles[i]))
                continue;

            handles[requeue] = handles[i];
            requeue++;
            _queuedBuffers++;
        }

        if (requeue > 0)
        {
            _source.QueueBuffers(handles[..requeue]);
            if (!_source.Playing)
                _source.StartPlaying();
        }
    }

    public void Pause() => _source.Pause();
    public void StartPlaying() => _source.StartPlaying();
    public void StopPlaying() => _source.StopPlaying();

    public void Restart()
    {
        _source.StopPlaying();
        OpenReader();
        PrimeBuffers();
        _source.StartPlaying();
    }

    public bool Playing
    {
        get => _source.Playing;
        set => _source.Playing = value;
    }

    public bool Looping
    {
        get => _looping;
        set => _looping = value;
    }

    public bool Global
    {
        get => _source.Global;
        set => _source.Global = value;
    }

    public Vector2 Position
    {
        get => _source.Position;
        set => _source.Position = value;
    }

    public float Pitch
    {
        get => _source.Pitch;
        set => _source.Pitch = value;
    }

    public float Volume
    {
        get => _source.Volume;
        set => _source.Volume = value;
    }

    public float Gain
    {
        get => _source.Gain;
        set => _source.Gain = value;
    }

    public float FadeGain
    {
        get => _source.FadeGain;
        set => _source.FadeGain = value;
    }

    public float MaxDistance
    {
        get => _source.MaxDistance;
        set => _source.MaxDistance = value;
    }

    public float RolloffFactor
    {
        get => _source.RolloffFactor;
        set => _source.RolloffFactor = value;
    }

    public float ReferenceDistance
    {
        get => _source.ReferenceDistance;
        set => _source.ReferenceDistance = value;
    }

    public float Occlusion
    {
        get => _source.Occlusion;
        set => _source.Occlusion = value;
    }

    public AudioFilterParameters Filter
    {
        get => _source.Filter;
        set => _source.Filter = value;
    }

    public float PlaybackPosition
    {
        get => _source.PlaybackPosition;
        set => _source.PlaybackPosition = value;
    }

    public Vector2 Velocity
    {
        get => _source.Velocity;
        set => _source.Velocity = value;
    }

    public void SetAuxiliary(IAuxiliaryAudio? audio) => _source.SetAuxiliary(audio);

    public void Dispose()
    {
        if (_disposed)
            return;

        _disposed = true;
        _manager.UnregisterStreamingSource(this);
        _source.Dispose();
        _reader?.Dispose();
        _stream?.Dispose();
    }
}
