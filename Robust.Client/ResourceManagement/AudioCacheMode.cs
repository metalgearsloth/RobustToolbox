namespace Robust.Client.ResourceManagement;

/// <summary>
/// Describes who owns an audio resource and when it may be reclaimed.
/// </summary>
public enum AudioCacheMode : byte
{
    /// <summary>
    /// Audio owned by the client application itself.
    /// This survives server disconnects and is intended for sounds like UI click and hover audio.
    /// </summary>
    Client,

    /// <summary>
    /// Audio owned by the current server session.
    /// This is retained for normal playback during a session, but is unloaded when the client disconnects.
    /// </summary>
    Session,

    /// <summary>
    /// Session-owned audio that is also eligible for runtime cache eviction when idle.
    /// This is intended for larger tracks such as lobby music or ambient music.
    /// </summary>
    SessionManaged
}
