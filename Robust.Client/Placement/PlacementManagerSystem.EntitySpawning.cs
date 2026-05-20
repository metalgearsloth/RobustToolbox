using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using Robust.Client.UserInterface;
using Robust.Client.UserInterface.Controls;
using Robust.Client.UserInterface.CustomControls;
using Robust.Shared;
using Robust.Shared.Configuration;
using Robust.Shared.IoC;
using Robust.Shared.Placement;
using Robust.Shared.Prototypes;
using Robust.Shared.Utility;
using static Robust.Client.UserInterface.Controls.BaseButton;
using static Robust.Client.UserInterface.Controls.LineEdit;

namespace Robust.Client.Placement;

public sealed partial class PlacementManagerSystem
{
    [Dependency] private IConfigurationManager _configuration = default!;
    [Dependency] private IUserInterfaceManager _userInterface = default!;

    private EntitySpawnWindow? _entitySpawnWindow;
    private readonly List<EntityPrototype> _shownEntities = new();
    private (int start, int end) _lastEntityIndices;

    private void InitializeEntitySpawningUi()
    {
        DirectionChanged += OnEntitySpawnDirectionChanged;
        PlacementChanged += ClearEntitySpawnSelection;
    }

    private void ShutdownEntitySpawningUi()
    {
        DirectionChanged -= OnEntitySpawnDirectionChanged;
        PlacementChanged -= ClearEntitySpawnSelection;
        CloseEntitySpawnWindow();
    }

    public void ToggleEntitySpawnWindow()
    {
        EnsureEntitySpawnWindow();

        if (_entitySpawnWindow!.IsOpen)
        {
            _entitySpawnWindow.Close();
        }
        else
        {
            _entitySpawnWindow.Open();
            UpdateEntityDirectionLabel();
            _entitySpawnWindow.SearchBar.GrabKeyboardFocus();
        }
    }

    public void CloseEntitySpawnWindow()
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        _entitySpawnWindow.Close();
    }

    private void EnsureEntitySpawnWindow()
    {
        if (_entitySpawnWindow is { Disposed: false })
            return;

        _entitySpawnWindow = _userInterface.CreateWindow<EntitySpawnWindow>();
        LayoutContainer.SetAnchorPreset(_entitySpawnWindow, LayoutContainer.LayoutPreset.CenterLeft);
        _entitySpawnWindow.OnClose += EntitySpawnWindowClosed;
        _entitySpawnWindow.ReplaceButton.Pressed = Replacement;
        _entitySpawnWindow.ReplaceButton.OnToggled += OnEntityReplaceToggled;
        _entitySpawnWindow.EraseButton.Pressed = Eraser;
        _entitySpawnWindow.EraseButton.OnToggled += OnEntityEraseToggled;
        _entitySpawnWindow.OverrideMenu.OnItemSelected += OnEntityOverrideSelected;
        _entitySpawnWindow.SearchBar.OnTextChanged += OnEntitySearchChanged;
        _entitySpawnWindow.ClearButton.OnPressed += OnEntityClearPressed;
        _entitySpawnWindow.PrototypeScrollContainer.OnScrolled += UpdateVisibleEntityPrototypes;
        _entitySpawnWindow.OnResized += UpdateVisibleEntityPrototypes;
        BuildEntityList();
    }

    private void EntitySpawnWindowClosed()
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        if (_entitySpawnWindow.SelectedButton != null)
        {
            _entitySpawnWindow.SelectedButton.ActualButton.Pressed = false;
            _entitySpawnWindow.SelectedButton = null;
        }

        Clear();
    }

    private void ClearEntitySpawnSelection(object? sender, EventArgs e)
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        if (_entitySpawnWindow.SelectedButton != null)
        {
            _entitySpawnWindow.SelectedButton.ActualButton.Pressed = false;
            _entitySpawnWindow.SelectedButton = null;
        }

        _entitySpawnWindow.EraseButton.Pressed = false;
        _entitySpawnWindow.OverrideMenu.Disabled = false;
    }

    private void OnEntityReplaceToggled(ButtonToggledEventArgs args)
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        if (args.Pressed)
            Replacement ^= true;

        args.Button.Pressed = args.Pressed;
    }

    private void OnEntityEraseToggled(ButtonToggledEventArgs args)
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        Clear();
        if (args.Pressed)
            ToggleEraser();

        args.Button.Pressed = args.Pressed;
        _entitySpawnWindow.OverrideMenu.Disabled = args.Pressed;
    }

    private void OnEntityOverrideSelected(OptionButton.ItemSelectedEventArgs args)
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        _entitySpawnWindow.OverrideMenu.SelectId(args.Id);

        if (CurrentMode != null &&
            CurrentPermission is EntityPlacementInformation currentInfo)
        {
            var newObjInfo = new EntityPlacementInformation
            {
                PlacementOption = AllModeNames[args.Id],
                EntityType = currentInfo.EntityType,
                Range = 2,
            };

            Clear();
            BeginPlacing(newObjInfo);
        }
    }

    private void OnEntitySearchChanged(LineEditEventArgs args)
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        Clear();
        BuildEntityList(args.Text);
        _entitySpawnWindow.ClearButton.Disabled = string.IsNullOrEmpty(args.Text);
    }

    private void OnEntityClearPressed(ButtonEventArgs args)
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        Clear();
        _entitySpawnWindow.SearchBar.Clear();
        BuildEntityList("");
    }

    private void BuildEntityList(string? searchStr = null)
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        _shownEntities.Clear();
        _entitySpawnWindow.PrototypeList.RemoveAllChildren();
        _lastEntityIndices = (0, -1);
        _entitySpawnWindow.SelectedButton = null;
        searchStr = searchStr?.ToLowerInvariant();

        var categoryFilter = _configuration.GetCVar(CVars.EntitiesCategoryFilter);
        PrototypeManager.TryIndex<EntityCategoryPrototype>(categoryFilter, out var filter);

        foreach (var prototype in PrototypeManager.EnumeratePrototypes<EntityPrototype>())
        {
            if (prototype.Abstract)
                continue;

            if (prototype.HideSpawnMenu)
                continue;

            if (filter is not null && !prototype.Categories.Contains(filter))
                continue;

            if (searchStr != null && !DoesEntityMatchSearch(prototype, searchStr))
                continue;

            _shownEntities.Add(prototype);
        }

        _shownEntities.Sort((a, b) =>
        {
            var namesComparison = string.Compare(a.Name, b.Name, StringComparison.Ordinal);
            if (namesComparison == 0)
                return string.Compare(a.EditorSuffix, b.EditorSuffix, StringComparison.Ordinal);

            return namesComparison;
        });

        _entitySpawnWindow.PrototypeList.TotalItemCount = _shownEntities.Count;
        _entitySpawnWindow.PrototypeScrollContainer.SetScrollValue(new Vector2(0, 0));
        UpdateVisibleEntityPrototypes();
    }

    private static bool DoesEntityMatchSearch(EntityPrototype prototype, string searchStr)
    {
        if (string.IsNullOrEmpty(searchStr))
            return true;

        if (prototype.ID.Contains(searchStr, StringComparison.InvariantCultureIgnoreCase))
            return true;

        if (prototype.EditorSuffix != null &&
            prototype.EditorSuffix.Contains(searchStr, StringComparison.InvariantCultureIgnoreCase))
            return true;

        if (string.IsNullOrEmpty(prototype.Name))
            return false;

        return prototype.Name.Contains(searchStr, StringComparison.InvariantCultureIgnoreCase);
    }

    private void UpdateEntityDirectionLabel()
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        _entitySpawnWindow.RotationLabel.Text = Direction.ToString();
    }

    private void OnEntitySpawnDirectionChanged(object? sender, EventArgs e)
    {
        UpdateEntityDirectionLabel();
    }

    private void UpdateVisibleEntityPrototypes()
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        var height = _entitySpawnWindow.MeasureButton.DesiredSize.Y + PrototypeListContainer.Separation;
        var offset = Math.Max(-_entitySpawnWindow.PrototypeList.Position.Y, 0);
        var startIndex = (int) Math.Floor(offset / height);
        _entitySpawnWindow.PrototypeList.ItemOffset = startIndex;

        var (prevStart, prevEnd) = _lastEntityIndices;

        var endIndex = startIndex - 1;
        var spaceUsed = -height;

        while (spaceUsed < _entitySpawnWindow.PrototypeList.Parent!.Height)
        {
            spaceUsed += height;
            endIndex += 1;
        }

        endIndex = Math.Min(endIndex, _shownEntities.Count - 1);

        if (endIndex == prevEnd && startIndex == prevStart)
            return;

        _lastEntityIndices = (startIndex, endIndex);

        for (var i = prevStart; i < startIndex && i <= prevEnd; i++)
        {
            var control = (EntitySpawnButton) _entitySpawnWindow.PrototypeList.GetChild(0);
            DebugTools.Assert(control.Index == i);
            _entitySpawnWindow.PrototypeList.RemoveChild(control);
        }

        for (var i = prevEnd; i > endIndex && i >= prevStart; i--)
        {
            var control = (EntitySpawnButton) _entitySpawnWindow.PrototypeList.GetChild(_entitySpawnWindow.PrototypeList.ChildCount - 1);
            DebugTools.Assert(control.Index == i);
            _entitySpawnWindow.PrototypeList.RemoveChild(control);
        }

        for (var i = Math.Min(prevStart - 1, endIndex); i >= startIndex; i--)
        {
            InsertEntityButton(_shownEntities[i], true, i);
        }

        for (var i = Math.Max(prevEnd + 1, startIndex); i <= endIndex; i++)
        {
            InsertEntityButton(_shownEntities[i], false, i);
        }
    }

    private void InsertEntityButton(EntityPrototype prototype, bool insertFirst, int index)
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        var button = _entitySpawnWindow.InsertEntityButton(prototype, insertFirst, index);
        button.ActualButton.OnToggled += OnEntityButtonToggled;
    }

    private void OnEntityButtonToggled(ButtonToggledEventArgs args)
    {
        if (_entitySpawnWindow == null || _entitySpawnWindow.Disposed)
            return;

        var item = (EntitySpawnButton) args.Button.Parent!;
        if (_entitySpawnWindow.SelectedButton == item)
        {
            _entitySpawnWindow.SelectedButton = null;
            _entitySpawnWindow.SelectedPrototype = null;
            Clear();
            return;
        }

        if (_entitySpawnWindow.SelectedButton != null)
            _entitySpawnWindow.SelectedButton.ActualButton.Pressed = false;

        _entitySpawnWindow.SelectedButton = null;
        _entitySpawnWindow.SelectedPrototype = null;

        var overrideMode = AllModeNames[_entitySpawnWindow.OverrideMenu.SelectedId];
        var newObjInfo = new EntityPlacementInformation
        {
            PlacementOption = overrideMode != DefaultModeName ? overrideMode : item.Prototype.PlacementMode,
            EntityType = item.PrototypeID,
            Range = 2,
        };

        BeginPlacing(newObjInfo);

        _entitySpawnWindow.SelectedButton = item;
        _entitySpawnWindow.SelectedPrototype = item.Prototype;
    }
}
