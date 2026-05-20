using System;

namespace Robust.Client.Audio.Sources;

internal interface IStreamingAudioSource : IDisposable
{
    bool Disposed { get; }
    void Pump();
}
