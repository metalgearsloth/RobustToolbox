using System;

namespace Robust.Shared.Audio.Sources;

internal interface IBufferedAudioSource : IAudioSource
{
    bool Mono { get; set; }
    int SampleRate { get; set; }
    int GetNumberOfBuffersProcessed();
    void GetBuffersProcessed(Span<int> handles);
    void WriteBuffer(int handle, ReadOnlySpan<ushort> data);
    void WriteBuffer(int handle, ReadOnlySpan<float> data);
    void QueueBuffers(ReadOnlySpan<int> handles);
    void EmptyBuffers();
}
