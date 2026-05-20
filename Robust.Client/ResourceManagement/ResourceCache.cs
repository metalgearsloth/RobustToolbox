using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.IO;
using System.Linq;
using System.Runtime.CompilerServices;
using Robust.Client.Audio;
using Robust.Shared;
using Robust.Shared.ContentPack;
using Robust.Shared.IoC;
using Robust.Shared.Utility;

namespace Robust.Client.ResourceManagement;

/// <summary>
/// Handles caching of <see cref="BaseResource"/>
/// </summary>
internal sealed partial class ResourceCache : ResourceManager, IResourceCacheInternal, IDisposable
{
    private readonly Dictionary<Type, TypeData> _cachedResources = new();
    private readonly Dictionary<Type, BaseResource> _fallbacks = new();
    private readonly Dictionary<ResPath, AudioCacheMode> _audioCacheModes = new();

    public T GetResource<T>(string path, bool useFallback = true) where T : BaseResource, new()
    {
        return GetResource<T>(new ResPath(path), useFallback);
    }

    public T GetResource<T>(ResPath path, bool useFallback = true) where T : BaseResource, new()
    {
        var cache = GetTypeData<T>();
        if (cache.Resources.TryGetValue(path, out var cached))
        {
            return (T) cached;
        }

        var resource = new T();
        try
        {
            var dependencies = IoCManager.Instance!;
            resource.Load(dependencies, path);
            OnResourceLoaded(path, resource);
            cache.Resources[path] = resource;
            return resource;
        }
        catch (Exception e)
        {
            if (useFallback && resource.Fallback != null)
            {
                Sawmill.Error(
                    $"Exception while loading resource {typeof(T)} at '{path}', resorting to fallback.\n{Environment.StackTrace}\n{e}");
                return GetResource<T>(resource.Fallback.Value, false);
            }
            else
            {
                Sawmill.Error(
                    $"Exception while loading resource {typeof(T)} at '{path}', no fallback available\n{Environment.StackTrace}\n{e}");
                throw;
            }
        }
    }

    public bool TryGetResource<T>(string path, [NotNullWhen(true)] out T? resource) where T : BaseResource, new()
    {
        return TryGetResource(new ResPath(path), out resource);
    }

    public bool TryGetResource<T>(ResPath path, [NotNullWhen(true)] out T? resource) where T : BaseResource, new()
    {
        var cache = GetTypeData<T>();
        if (cache.Resources.TryGetValue(path, out var cached))
        {
            resource = (T) cached;
            return true;
        }

        if (cache.NonExistent.Contains(path))
        {
            resource = null;
            return false;
        }

        var _resource = new T();
        try
        {
            var dependencies = IoCManager.Instance!;
            _resource.Load(dependencies, path);
            resource = _resource;
            OnResourceLoaded(path, resource);
            cache.Resources[path] = resource;
            return true;
        }
        catch (FileNotFoundException)
        {
            cache.NonExistent.Add(path);
            resource = null;
            return false;
        }
        catch (Exception e)
        {
            Sawmill.Error($"Exception while loading resource {typeof(T)} at '{path}'\n{e}");
            resource = null;
            return false;
        }
    }

    public bool TryGetCachedResource<T>(string path, [NotNullWhen(true)] out T? resource) where T : BaseResource, new()
    {
        return TryGetCachedResource(new ResPath(path), out resource);
    }

    public bool TryGetCachedResource<T>(ResPath path, [NotNullWhen(true)] out T? resource) where T : BaseResource, new()
    {
        var cache = GetTypeData<T>();
        if (cache.Resources.TryGetValue(path, out var cached))
        {
            resource = (T) cached;
            return true;
        }

        resource = null;
        return false;
    }

    public bool TryGetResource(AudioStream stream, [NotNullWhen(true)] out AudioResource? resource)
    {
        resource = new AudioResource(stream);
        return true;
    }

    public void SetAudioCacheMode(string path, AudioCacheMode mode)
    {
        SetAudioCacheMode(new ResPath(path), mode);
    }

    public void SetAudioCacheMode(ResPath path, AudioCacheMode mode)
    {
        _audioCacheModes[path] = mode;

        if (TryGetCachedResource<AudioResource>(path, out var resource))
            resource.SetCacheMode(mode);
    }

    public bool TryRemoveResource<T>(string path) where T : BaseResource, IBaseResource, new()
        => TryRemoveResource<T>(new ResPath(path));

    public bool TryRemoveResource<T>(ResPath path) where T : BaseResource, IBaseResource, new()
    {
        if (!T.CanBeRemoved)
            throw new NotSupportedException($"Resource type '{typeof(T)}' does not support deterministic removal.");

        if (new T().Fallback == path)
            return false;

        var cache = GetTypeData<T>();

        if (!cache.Resources.Remove(path, out var resource))
            return false;

        cache.NonExistent.Remove(path);
        resource.Dispose();

        return true;
    }

    public void ReloadResource<T>(string path) where T : BaseResource, new()
    {
        ReloadResource<T>(new ResPath(path));
    }

    public void ReloadResource<T>(ResPath path) where T : BaseResource, new()
    {
        var cache = GetTypeData<T>();

        if (!cache.Resources.TryGetValue(path, out var res))
        {
            return;
        }

        try
        {
            var dependencies = IoCManager.Instance!;
            res.Reload(dependencies, path);
        }
        catch (Exception e)
        {
            Sawmill.Error($"Exception while reloading resource {typeof(T)} at '{path}'\n{e}");
            throw;
        }
    }

    public bool HasResource<T>(string path) where T : BaseResource, new()
    {
        return HasResource<T>(new ResPath(path));
    }

    public bool HasResource<T>(ResPath path) where T : BaseResource, new()
    {
        return TryGetResource<T>(path, out var _);
    }

    public void CacheResource<T>(string path, T resource) where T : BaseResource, new()
    {
        CacheResource(new ResPath(path), resource);
    }

    public void CacheResource<T>(ResPath path, T resource) where T : BaseResource, new()
    {
        GetTypeData<T>().Resources[path] = resource;
    }

    public T GetFallback<T>() where T : BaseResource, new()
    {
        if (_fallbacks.TryGetValue(typeof(T), out var fallback))
        {
            return (T) fallback;
        }

        var res = new T();
        if (res.Fallback == null)
        {
            throw new InvalidOperationException($"Resource of type '{typeof(T)}' has no fallback.");
        }

        fallback = GetResource<T>(res.Fallback.Value, useFallback: false);
        _fallbacks.Add(typeof(T), fallback);
        return (T) fallback;
    }

    public IEnumerable<KeyValuePair<ResPath, T>> GetAllResources<T>() where T : BaseResource, new()
    {
        return GetTypeData<T>().Resources.Select(p => new KeyValuePair<ResPath, T>(p.Key, (T) p.Value));
    }

    public event Action<TextureLoadedEventArgs>? OnRawTextureLoaded;
    public event Action<RsiLoadedEventArgs>? OnRsiLoaded;

    #region IDisposable Members

    private bool disposed = false;

    public void Dispose()
    {
        Dispose(true);
        GC.SuppressFinalize(this);
    }

    private void Dispose(bool disposing)
    {
        if (disposed)
        {
            return;
        }

        if (disposing)
        {
            foreach (var res in _cachedResources.Values.SelectMany(dict => dict.Resources.Values))
            {
                res.Dispose();
            }
        }

        disposed = true;
    }

    ~ResourceCache()
    {
        Dispose(false);
    }

    #endregion IDisposable Members

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private TypeData GetTypeData<T>()
    {
        return _cachedResources.GetOrNew(typeof(T));
    }

    public void TextureLoaded(TextureLoadedEventArgs eventArgs)
    {
        OnRawTextureLoaded?.Invoke(eventArgs);
    }

    public void RsiLoaded(RsiLoadedEventArgs eventArgs)
    {
        OnRsiLoaded?.Invoke(eventArgs);
    }

    public void TrimManagedAudioResources(bool force = false)
    {
        var lifetimeSeconds = _configurationManager.GetCVar(CVars.AudioManagedCacheLifetime);
        if (!force && lifetimeSeconds <= 0f)
            return;

        var now = DateTime.UtcNow;
        var audioResources = GetTypeData<AudioResource>().Resources;
        List<KeyValuePair<ResPath, AudioResource>>? candidates = null;

        foreach (var (path, resource) in audioResources)
        {
            if (resource is not AudioResource audio ||
                audio.CacheMode != AudioCacheMode.SessionManaged ||
                audio.ActiveUsers != 0)
            {
                continue;
            }

            if (!force && now - audio.LastUsedUtc < TimeSpan.FromSeconds(lifetimeSeconds))
                continue;

            candidates ??= new();
            candidates.Add(new(path, audio));
        }

        if (candidates == null || candidates.Count == 0)
            return;

        candidates.Sort(static (a, b) => a.Value.LastUsedUtc.CompareTo(b.Value.LastUsedUtc));

        var toRemove = force ? 1 : candidates.Count;
        for (var i = 0; i < toRemove; i++)
        {
            var (path, audio) = candidates[i];
            if (!audioResources.Remove(path))
                continue;

            audio.Dispose();
        }
    }

    public void UnloadDisconnectedAudioResources()
    {
        var audioResources = GetTypeData<AudioResource>().Resources;
        List<KeyValuePair<ResPath, AudioResource>>? toRemove = null;

        foreach (var (path, resource) in audioResources)
        {
            if (resource is not AudioResource audio ||
                audio.CacheMode == AudioCacheMode.Client)
            {
                continue;
            }

            toRemove ??= new();
            toRemove.Add(new(path, audio));
        }

        if (toRemove == null)
            return;

        foreach (var (path, audio) in toRemove)
        {
            if (!audioResources.Remove(path))
                continue;

            audio.Dispose();
        }
    }

    public void UnloadAllAudioResources()
    {
        var audioResources = GetTypeData<AudioResource>().Resources;
        if (audioResources.Count == 0)
            return;

        foreach (var audio in audioResources.Values.Cast<AudioResource>().ToArray())
        {
            audio.Dispose();
        }

        audioResources.Clear();
    }

    private void OnResourceLoaded(ResPath path, BaseResource resource)
    {
        if (resource is not AudioResource audio)
            return;

        if (_audioCacheModes.TryGetValue(path, out var mode))
            audio.SetCacheMode(mode);

        audio.AttachToPath(path);
    }

    private sealed class TypeData
    {
        public readonly Dictionary<ResPath, BaseResource> Resources = new();

        // List of resources which DON'T exist.
        // Needed to avoid innocuous TryGet calls repeatedly trying to re-load non-existent resources from disk.
        public readonly HashSet<ResPath> NonExistent = new();
    }
}
