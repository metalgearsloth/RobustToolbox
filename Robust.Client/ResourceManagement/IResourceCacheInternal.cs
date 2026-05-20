using Robust.LoaderApi;
using Robust.Shared.ContentPack;
using Robust.Shared.Utility;

namespace Robust.Client.ResourceManagement;

/// <inheritdoc />
internal interface IResourceCacheInternal : IResourceCache
{
    void TextureLoaded(TextureLoadedEventArgs eventArgs);
    void RsiLoaded(RsiLoadedEventArgs eventArgs);
    void PreloadTextures();
    void TrimManagedAudioResources(bool force = false);
    void UnloadDisconnectedAudioResources();
    void UnloadAllAudioResources();

    void MountLoaderApi(IResourceManager manager, IFileApi api, string apiPrefix, ResPath? prefix = null);
}
