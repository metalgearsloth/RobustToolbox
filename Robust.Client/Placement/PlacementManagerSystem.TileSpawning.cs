using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using Robust.Client.Graphics;
using Robust.Client.ResourceManagement;
using Robust.Client.UserInterface;
using Robust.Client.UserInterface.Controls;
using Robust.Client.UserInterface.CustomControls;
using Robust.Shared.Localization;
using Robust.Shared.IoC;
using Robust.Shared.Map;
using Robust.Shared.Placement;
using Robust.Shared.Utility;
using static Robust.Client.UserInterface.Controls.BaseButton;

namespace Robust.Client.Placement;

public sealed partial class PlacementManagerSystem
{
    [Dependency] private IResourceCache _resourceCache = default!;
    [Dependency] private ITileDefinitionManager _tileDefinitions = default!;

    private TileSpawnWindow? _tileSpawnWindow;
    private readonly List<ITileDefinition> _shownTiles = new();
    private bool _clearingTileSelections;
    private bool _eraseTile;
    private bool _mirrorableTile;
    private bool _mirroredTile;

    private void InitializeTileSpawningUi()
    {
        PlacementChanged += ClearTileSelection;
        DirectionChanged += OnTileSpawnDirectionChanged;
        MirroredChanged += OnTileSpawnMirroredChanged;
    }

    private void ShutdownTileSpawningUi()
    {
        PlacementChanged -= ClearTileSelection;
        DirectionChanged -= OnTileSpawnDirectionChanged;
        MirroredChanged -= OnTileSpawnMirroredChanged;
        CloseTileSpawnWindow();
    }

    public void ToggleTileSpawnWindow()
    {
        EnsureTileSpawnWindow();

        if (_tileSpawnWindow!.IsOpen)
        {
            _tileSpawnWindow.Close();
        }
        else
        {
            _tileSpawnWindow.Open();
            UpdateTileDirectionLabel();
            UpdateTileMirroredButton();
            _tileSpawnWindow.SearchBar.GrabKeyboardFocus();
        }
    }

    public void CloseTileSpawnWindow()
    {
        if (_tileSpawnWindow == null || _tileSpawnWindow.Disposed)
            return;

        _tileSpawnWindow.Close();
    }

    private void EnsureTileSpawnWindow()
    {
        if (_tileSpawnWindow is { Disposed: false })
            return;

        _tileSpawnWindow = _userInterface.CreateWindow<TileSpawnWindow>();
        LayoutContainer.SetAnchorPreset(_tileSpawnWindow, LayoutContainer.LayoutPreset.CenterLeft);
        _tileSpawnWindow.ClearButton.OnPressed += OnTileClearPressed;
        _tileSpawnWindow.SearchBar.OnTextChanged += OnTileSearchChanged;
        _tileSpawnWindow.TileList.OnItemSelected += OnTileItemSelected;
        _tileSpawnWindow.TileList.OnItemDeselected += OnTileItemDeselected;
        _tileSpawnWindow.EraseButton.Pressed = _eraseTile;
        _tileSpawnWindow.EraseButton.OnToggled += OnTileEraseToggled;
        _tileSpawnWindow.MirroredButton.Disabled = !_mirrorableTile;
        _tileSpawnWindow.RotationLabel.FontColorOverride = _mirrorableTile ? Color.White : Color.Gray;
        _tileSpawnWindow.MirroredButton.Pressed = _mirroredTile;
        _tileSpawnWindow.MirroredButton.OnToggled += OnTileMirroredToggled;
        BuildTileList();
    }

    private void StartTilePlacement(int tileType)
    {
        _eraseTile = tileType == 0;

        var newObjInfo = new TilePlacementInformation
        {
            PlacementOption = "AlignTileAny",
            TileType = tileType,
            Range = 400,
        };

        BeginPlacing(newObjInfo);
    }

    private void OnTileEraseToggled(ButtonToggledEventArgs args)
    {
        if (_tileSpawnWindow == null || _tileSpawnWindow.Disposed)
            return;

        Clear();

        if (args.Pressed)
        {
            _eraseTile = true;
            StartTilePlacement(0);
        }
        else
        {
            _eraseTile = false;
        }

        args.Button.Pressed = args.Pressed;
    }

    private void OnTileMirroredToggled(ButtonToggledEventArgs args)
    {
        if (_tileSpawnWindow == null || _tileSpawnWindow.Disposed)
            return;

        Mirrored = args.Pressed;
        _mirroredTile = Mirrored;

        args.Button.Pressed = args.Pressed;
    }

    private void ClearTileSelection(object? sender, EventArgs e)
    {
        if (_tileSpawnWindow == null || _tileSpawnWindow.Disposed)
            return;

        _clearingTileSelections = true;
        _tileSpawnWindow.TileList.ClearSelected();
        _clearingTileSelections = false;
        _tileSpawnWindow.EraseButton.Pressed = _eraseTile;
        _tileSpawnWindow.MirroredButton.Pressed = Mirrored;
    }

    private void OnTileClearPressed(ButtonEventArgs args)
    {
        if (_tileSpawnWindow == null || _tileSpawnWindow.Disposed)
            return;

        _tileSpawnWindow.TileList.ClearSelected();
        Clear();
        _eraseTile = false;
        _tileSpawnWindow.SearchBar.Clear();
        BuildTileList(string.Empty);
        _tileSpawnWindow.ClearButton.Disabled = true;
    }

    private void OnTileSearchChanged(LineEdit.LineEditEventArgs args)
    {
        if (_tileSpawnWindow == null || _tileSpawnWindow.Disposed)
            return;

        _tileSpawnWindow.TileList.ClearSelected();
        Clear();
        BuildTileList(args.Text);
        _tileSpawnWindow.ClearButton.Disabled = string.IsNullOrEmpty(args.Text);
    }

    private void OnTileItemSelected(ItemList.ItemListSelectedEventArgs args)
    {
        var definition = _shownTiles[args.ItemIndex];
        StartTilePlacement(definition.TileId);
        if (_tileSpawnWindow != null && !_tileSpawnWindow.Disposed)
            _tileSpawnWindow.EraseButton.Pressed = false;

        UpdateTileMirroredButton();
    }

    private void OnTileItemDeselected(ItemList.ItemListDeselectedEventArgs args)
    {
        if (_clearingTileSelections)
            return;

        Clear();
    }

    private void OnTileSpawnDirectionChanged(object? sender, EventArgs e)
    {
        UpdateTileDirectionLabel();
    }

    private void UpdateTileDirectionLabel()
    {
        if (_tileSpawnWindow == null || _tileSpawnWindow.Disposed)
            return;

        _tileSpawnWindow.RotationLabel.Text = Direction.ToString();
    }

    private void OnTileSpawnMirroredChanged(object? sender, EventArgs e)
    {
        UpdateTileMirroredButton();
    }

    private void UpdateTileMirroredButton()
    {
        if (_tileSpawnWindow == null || _tileSpawnWindow.Disposed)
            return;

        if (CurrentPermission is TilePlacementInformation tileInfo)
        {
            var allowed = _tileDefinitions[tileInfo.TileType].AllowRotationMirror;
            _mirrorableTile = allowed;
            _tileSpawnWindow.MirroredButton.Disabled = !_mirrorableTile;
            _tileSpawnWindow.RotationLabel.FontColorOverride = _mirrorableTile ? Color.White : Color.Gray;
        }

        _mirroredTile = Mirrored;
        _tileSpawnWindow.MirroredButton.Pressed = _mirroredTile;
    }

    private void BuildTileList(string? searchStr = null)
    {
        if (_tileSpawnWindow == null || _tileSpawnWindow.Disposed)
            return;

        _tileSpawnWindow.TileList.Clear();

        IEnumerable<ITileDefinition> tileDefs = _tileDefinitions.Where(def => !def.EditorHidden);

        if (!string.IsNullOrEmpty(searchStr))
        {
            tileDefs = tileDefs.Where(s =>
                Loc.GetString(s.Name).Contains(searchStr, StringComparison.CurrentCultureIgnoreCase) ||
                s.ID.Contains(searchStr, StringComparison.OrdinalIgnoreCase));
        }

        tileDefs = tileDefs.OrderBy(d => Loc.GetString(d.Name));

        _shownTiles.Clear();
        _shownTiles.AddRange(tileDefs);

        foreach (var entry in _shownTiles)
        {
            Texture? texture = null;
            var path = entry.Sprite?.ToString();

            if (path != null)
                texture = _resourceCache.GetResource<TextureResource>(path);

            _tileSpawnWindow.TileList.AddItem(Loc.GetString(entry.Name), texture);
        }
    }
}
