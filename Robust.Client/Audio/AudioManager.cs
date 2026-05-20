using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;
using OpenTK.Audio.OpenAL;
using Robust.Client.Audio.Sources;
using Robust.Client.ResourceManagement;
using Robust.Shared;
using Robust.Shared.Audio;
using Robust.Shared.Configuration;
using Robust.Shared.Log;
using Robust.Shared.Utility;

namespace Robust.Client.Audio;

internal sealed partial class AudioManager : IAudioInternal
{
    public event Action? AudioContextReset;

    [Shared.IoC.Dependency] private IConfigurationManager _cfg = default!;
    [Shared.IoC.Dependency] private ILogManager _logMan = default!;
    [Shared.IoC.Dependency] private IReloadManager _reload = default!;
    [Shared.IoC.Dependency] private IResourceCacheInternal _cache = default!;

    private Thread? _gameThread;

    private ALDevice _openALDevice;
    private ALContext _openALContext;

    private readonly Dictionary<int, LoadedAudioSample> _audioSampleBuffers = new();

    private readonly Dictionary<int, WeakReference<BaseAudioSource>> _audioSources =
        new();

    private readonly Dictionary<int, WeakReference<BufferedAudioSource>> _bufferedAudioSources =
        new();
    private readonly HashSet<IStreamingAudioSource> _streamingSources = new();

    private readonly HashSet<string> _alcDeviceExtensions = new();
    private readonly HashSet<string> _alContextExtensions = new();
    private Attenuation _attenuation;
    private int _maxSourceCount = int.MaxValue;
    private bool _audioInitialized;

    public bool HasAlDeviceExtension(string extension) => _alcDeviceExtensions.Contains(extension);
    public bool HasAlContextExtension(string extension) => _alContextExtensions.Contains(extension);

    internal bool IsEfxSupported;

    internal ISawmill OpenALSawmill = default!;

    internal void RegisterStreamingSource(Sources.IStreamingAudioSource source)
    {
        _streamingSources.Add(source);
    }

    internal void UnregisterStreamingSource(Sources.IStreamingAudioSource source)
    {
        _streamingSources.Remove(source);
    }

    private void _audioCreateContext()
    {
        var useHrtf = _cfg.GetCVar(CVars.AudioHrtf);

        // Load up AL context extensions.
        var s = ALC.GetString(_openALDevice, AlcGetString.Extensions) ?? "";
        foreach (var extension in s.Split(' ', StringSplitOptions.RemoveEmptyEntries))
        {
            _alContextExtensions.Add(extension);
        }

        var supportsHrtf = HasAlContextExtension("ALC_SOFT_HRTF");
        var attributeList = new [] { 0 };
        if (useHrtf && supportsHrtf)
        {
            var hrtfCount = ALC.GetInteger(_openALDevice, (AlcGetInteger)AlcSoftGetInteger.NumHrtfSpecifiers);
            OpenALSawmill.Debug("HRTF specifier count: {0}", hrtfCount);

            if (hrtfCount > 0)
            {
                attributeList =
                [
                    (int) AlcSoftGetInteger.Hrtf, 1,
                    // default to the first specifier, im not even really sure in what contexts more than one of these
                    // exists and i dont think its super valuable to expose another cvar for changing the index
                    (int) AlcSoftGetInteger.HrtfId, 0,
                    0
                ];
            }
            else
            {
                OpenALSawmill.Warning("HRTF support enabled but no supported specifiers, HRTF will be disabled");
            }
        }

        _openALContext = ALC.CreateContext(_openALDevice, attributeList);

        ALC.MakeContextCurrent(_openALContext);
        _checkAlcError(_openALDevice);
        _checkAlError();

        var hrtfEnabled = supportsHrtf ? ALC.GetInteger(_openALDevice, (AlcGetInteger)AlcSoftGetInteger.HrtfStatus) : 0;
        OpenALSawmill.Debug("OpenAL Vendor: {0}", AL.Get(ALGetString.Vendor));
        OpenALSawmill.Debug("OpenAL Renderer: {0}", AL.Get(ALGetString.Renderer));
        OpenALSawmill.Debug("OpenAL Version: {0}", AL.Get(ALGetString.Version));
        OpenALSawmill.Debug("HRTF status: {0}", hrtfEnabled == 1 ? "Enabled" : "Disabled");
    }

    public IReadOnlyList<string> GetAudioDevices()
    {
        if (ALC.EnumerateAll.IsExtensionPresent())
            return ALC.EnumerateAll.GetStringList(GetEnumerateAllContextStringList.AllDevicesSpecifier).ToList();

        if (ALC.IsExtensionPresent(ALDevice.Null, "ALC_ENUMERATION_EXT"))
            return ALC.GetStringList(GetEnumerationStringList.DeviceSpecifier).ToList();

        return Array.Empty<string>();
    }

    public string? GetDefaultAudioDevice()
    {
        if (ALC.EnumerateAll.IsExtensionPresent())
            return ALC.EnumerateAll.GetString(ALDevice.Null, GetEnumerateAllContextString.DefaultAllDevicesSpecifier);

        if (ALC.IsExtensionPresent(ALDevice.Null, "ALC_ENUMERATION_EXT"))
            return ALC.GetString(ALDevice.Null, AlcGetString.DefaultDeviceSpecifier);

        return null;
    }

    private bool _audioOpenDevice()
    {
        var preferredDevice = NormalizeDeviceSpecifier(_cfg.GetCVar(CVars.AudioDevice));

        // Open device.
        if (!string.IsNullOrEmpty(preferredDevice))
        {
            _openALDevice = ALC.OpenDevice(preferredDevice);
            if (_openALDevice == IntPtr.Zero)
            {
                OpenALSawmill.Warning("Unable to open preferred audio device '{0}': {1}. Falling back default.",
                    preferredDevice, ALC.GetError(ALDevice.Null));

                _openALDevice = ALC.OpenDevice(null);
            }
        }
        else
        {
            _openALDevice = ALC.OpenDevice(null);
        }

        _checkAlcError(_openALDevice);

        if (_openALDevice == IntPtr.Zero)
        {
            OpenALSawmill.Error("Unable to open OpenAL device! {1}", ALC.GetError(ALDevice.Null));
            return false;
        }

        // Load up ALC extensions.
        var s = ALC.GetString(_openALDevice, AlcGetString.Extensions) ?? "";
        foreach (var extension in s.Split(' '))
        {
            _alcDeviceExtensions.Add(extension);
        }
        return true;
    }

    private void InitializeAudio()
    {
        OpenALSawmill = _logMan.GetSawmill("clyde.oal");

        if (!_audioOpenDevice())
            return;

        // Create OpenAL context.
        _audioCreateContext();
        DetectSourceBudget();

        IsEfxSupported = HasAlDeviceExtension("ALC_EXT_EFX");

        _cfg.OnValueChanged(CVars.AudioMasterVolume, SetMasterGain, true);
        _cfg.OnValueChanged(CVars.AudioDevice, OnAudioDeviceChanged);

        _reload.Register("/Audio", "*.ogg");
        _reload.Register("/Audio", "*.wav");

        _reload.OnChanged += OnReload;
        _audioInitialized = true;
    }

    private void OnAudioDeviceChanged(string deviceSpecifier)
    {
        if (!_audioInitialized)
            return;

        SwitchAudioDevice(deviceSpecifier);
    }

    private void SwitchAudioDevice(string requestedDevice)
    {
        requestedDevice = NormalizeDeviceSpecifier(requestedDevice);

        OpenALSawmill.Info("Switching OpenAL output device to {0}.",
            string.IsNullOrEmpty(requestedDevice) ? "<default>" : requestedDevice);

        if (TryReopenAudioDevice(requestedDevice))
        {
            ReloadDeviceExtensions();
            DetectSourceBudget();
            IsEfxSupported = HasAlDeviceExtension("ALC_EXT_EFX");
            SetMasterGain(_cfg.GetCVar(CVars.AudioMasterVolume));
            return;
        }

        OpenALSawmill.Warning(
            "ALC_SOFT_reopen_device is unavailable or failed. Falling back to full audio device rebuild.");

        DisposeAllAudio();
        FlushALDisposeQueues();
        _cache.UnloadAllAudioResources();
        TeardownAudioBackend();

        if (!_audioOpenDevice())
        {
            OpenALSawmill.Error("Failed to reopen OpenAL device after device switch.");
            return;
        }

        _audioCreateContext();
        DetectSourceBudget();
        IsEfxSupported = HasAlDeviceExtension("ALC_EXT_EFX");
        SetMasterGain(_cfg.GetCVar(CVars.AudioMasterVolume));
        AudioContextReset?.Invoke();
    }

    private void TeardownAudioBackend()
    {
        _maxSourceCount = int.MaxValue;
        IsEfxSupported = false;
        _alcDeviceExtensions.Clear();
        _alContextExtensions.Clear();

        if (_openALContext != ALContext.Null)
        {
            ALC.MakeContextCurrent(ALContext.Null);
            ALC.DestroyContext(_openALContext);
            _openALContext = ALContext.Null;
        }

        if (_openALDevice != IntPtr.Zero)
        {
            ALC.CloseDevice(_openALDevice);
            _openALDevice = ALDevice.Null;
        }
    }

    private static string NormalizeDeviceSpecifier(string? deviceSpecifier)
    {
        return string.IsNullOrWhiteSpace(deviceSpecifier) ? string.Empty : deviceSpecifier;
    }

    private bool TryReopenAudioDevice(string requestedDevice)
    {
        if (_openALDevice == ALDevice.Null ||
            !ALC.IsExtensionPresent(_openALDevice, "ALC_SOFT_reopen_device"))
        {
            return false;
        }

        var proc = ALC.GetProcAddress(_openALDevice, "alcReopenDeviceSOFT");
        if (proc == IntPtr.Zero)
            return false;

        var reopen = Marshal.GetDelegateForFunctionPointer<AlcReopenDeviceSoftDelegate>(proc);
        var reopenTarget = string.IsNullOrEmpty(requestedDevice) ? null : requestedDevice;
        var reopened = reopen(_openALDevice, reopenTarget, IntPtr.Zero);
        _checkAlcError(_openALDevice);
        return reopened;
    }

    private void ReloadDeviceExtensions()
    {
        _alcDeviceExtensions.Clear();

        var s = ALC.GetString(_openALDevice, AlcGetString.Extensions) ?? "";
        foreach (var extension in s.Split(' ', StringSplitOptions.RemoveEmptyEntries))
        {
            _alcDeviceExtensions.Add(extension);
        }
    }

    private void DetectSourceBudget()
    {
        if (TryGetReportedSourceBudget(out var reportedBudget))
        {
            _maxSourceCount = reportedBudget;
            OpenALSawmill.Info("Reported OpenAL source budget: {0}", _maxSourceCount);
            return;
        }

        // https://stackoverflow.com/questions/2871905/openal-determine-maximum-sources
        OpenALSawmill.Warning("OpenAL context did not report a source budget. Falling back to probing source creation.");

        const int probeLimit = 512;
        var handles = new List<int>();

        for (var i = 0; i < probeLimit; i++)
        {
            var source = AL.GenSource();
            if (!AL.IsSource(source))
            {
                AL.GetError();
                break;
            }

            handles.Add(source);
        }

        foreach (var handle in handles)
        {
            AL.DeleteSource(handle);
        }

        _checkAlError();

        if (handles.Count == 0)
        {
            OpenALSawmill.Warning("Unable to determine OpenAL source budget. Source allocations will rely on runtime failures.");
            return;
        }

        _maxSourceCount = handles.Count;
        OpenALSawmill.Info("Detected OpenAL source budget: {0}", _maxSourceCount);
    }

    private bool TryGetReportedSourceBudget(out int sourceBudget)
    {
        sourceBudget = 0;

        var attrCount = ALC.GetInteger(_openALDevice, AlcGetInteger.AttributesSize);
        if (attrCount <= 0)
            return false;

        var attrs = new int[attrCount];
        ALC.GetInteger(_openALDevice, AlcGetInteger.AllAttributes, attrs.Length, attrs);
        _checkAlcError(_openALDevice);

        var monoKey = (int) AlcContextAttributes.MonoSources;
        var stereoKey = (int) AlcContextAttributes.StereoSources;
        var monoSources = -1;
        var stereoSources = -1;

        for (var i = 0; i + 1 < attrs.Length; i += 2)
        {
            var key = attrs[i];
            if (key == 0)
                break;

            var value = attrs[i + 1];
            if (key == monoKey)
                monoSources = value;
            else if (key == stereoKey)
                stereoSources = value;
        }

        if (monoSources < 0 && stereoSources < 0)
            return false;

        sourceBudget = Math.Max(0, monoSources) + Math.Max(0, stereoSources);
        return sourceBudget > 0;
    }

    private void OnReload(ResPath args)
    {
        if (args.Extension != "ogg" &&
            args.Extension != "wav")
        {
            return;
        }

        _cache.ReloadResource<AudioResource>(args);
    }

    internal bool IsMainThread()
    {
        return Thread.CurrentThread == _gameThread;
    }

    private static void RemoveEfx((int sourceHandle, int filterHandle) handles)
    {
        if (handles.filterHandle != 0)
            ALC.EFX.DeleteFilter(handles.filterHandle);
    }

    private void _checkAlcError(ALDevice device,
        [CallerMemberName] string callerMember = "",
        [CallerLineNumber] int callerLineNumber = -1)
    {
        var error = ALC.GetError(device);
        if (error != AlcError.NoError)
        {
            OpenALSawmill.Error("[{0}:{1}] ALC error: {2}", callerMember, callerLineNumber, error);
        }
    }

    internal void LogError(string message)
    {
        OpenALSawmill.Error(message);
    }

    /// <summary>
    /// Like _checkAlError but allows custom data to be passed in as relevant.
    /// </summary>
    internal void LogALError(ALErrorInterpolatedStringHandler message, [CallerMemberName] string callerMember = "", [CallerLineNumber] int callerLineNumber = -1)
    {
        if (message.Error != ALError.NoError)
        {
            OpenALSawmill.Error("[{0}:{1}] AL error: {2}, {3}. Stacktrace is {4}", callerMember, callerLineNumber, message.Error, message.ToStringAndClear(), Environment.StackTrace);
        }
    }

    public void _checkAlError([CallerMemberName] string callerMember = "", [CallerLineNumber] int callerLineNumber = -1)
    {
        var error = AL.GetError();
        if (error != ALError.NoError)
        {
            OpenALSawmill.Error("[{0}:{1}] AL error: {2}", callerMember, callerLineNumber, error);
        }
    }

    /// <summary>
    ///     OpenAL Soft specific enum. OpenTK packages the regular OpenAL ones, but we use OpenAL Soft on most platforms,
    ///     and these are used at the moment for HRTF support specifically.
    /// </summary>
    // https://github.com/kcat/openal-soft/blob/e9c479eb4190101bc51179afae56fc6dd5d26066/include/AL/alext.h#L471
    public enum AlcSoftGetInteger
    {
        Hrtf = 0x1992,
        HrtfStatus = 0x1993,
        NumHrtfSpecifiers = 0x1994,
        HrtfId = 0x1996
    }

    private sealed class LoadedAudioSample
    {
        public readonly int BufferHandle;

        public LoadedAudioSample(int bufferHandle)
        {
            BufferHandle = bufferHandle;
        }
    }

    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    private delegate bool AlcReopenDeviceSoftDelegate(ALDevice device, string? deviceName, IntPtr attribs);

    [InterpolatedStringHandler]
    internal ref struct ALErrorInterpolatedStringHandler
    {
        private DefaultInterpolatedStringHandler _handler;
        public ALError Error;

        public ALErrorInterpolatedStringHandler(int literalLength, int formattedCount, out bool shouldAppend)
        {
            Error = AL.GetError();
            if (Error == ALError.NoError)
            {
                shouldAppend = false;
                _handler = default;
            }
            else
            {
                shouldAppend = true;
                _handler = new DefaultInterpolatedStringHandler(literalLength, formattedCount);
            }
        }

        public string ToStringAndClear() => _handler.ToStringAndClear();
        public override string ToString() => _handler.ToString();
        public void AppendLiteral(string value) => _handler.AppendLiteral(value);
        public void AppendFormatted<T>(T value) => _handler.AppendFormatted(value);
        public void AppendFormatted<T>(T value, string? format) => _handler.AppendFormatted(value, format);
    }
}
