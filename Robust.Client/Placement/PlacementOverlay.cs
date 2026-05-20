using Robust.Shared.Enums;
 using Robust.Client.Graphics;


 namespace Robust.Client.Placement;

 public partial class PlacementManagerSystem
 {
     internal sealed class PlacementOverlay : Overlay
     {
         private readonly PlacementManagerSystem _manager;
         public override OverlaySpace Space => OverlaySpace.WorldSpace;

         public PlacementOverlay(PlacementManagerSystem manager)
         {
             _manager = manager;
             ZIndex = 100;
         }

         protected internal override void Draw(in OverlayDrawArgs args)
         {
             _manager.Render(args);
         }
     }

     internal sealed class TilePlacementOverlay : Overlay
     {
         private readonly PlacementManagerSystem _manager;
         public override OverlaySpace Space => OverlaySpace.WorldSpace;

         public TilePlacementOverlay(PlacementManagerSystem manager)
         {
             _manager = manager;
             ZIndex = 99;
         }

         protected internal override void Draw(in OverlayDrawArgs args)
         {
             _manager.RenderTilePreview(args);
         }
     }
 }
