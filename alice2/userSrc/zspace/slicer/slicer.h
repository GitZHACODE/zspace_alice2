#pragma once
#include <zspace/zToolsets/fabrication/slicing/utils/IO.h>

// IO and headless tests share this header without pulling in Alice rendering.
#ifndef ALICE2_SLICER_IO_ONLY
#include <alice2.h>
#include <zspace/zSlicerFieldPreview.h>
#include <zspace/zSlicerPathMarkers.h>
#include <memory>
#include <vector>
#include <zspace/interface.h>
#include <zspace/slicing.h>
#include <zspace/zSlicingSettings.h>
namespace alice2::slicer {
// Slicer picked by the "Harmonic | Topology" button group. kSlicerNone (no
// button lit) = inputs loaded and displayed only, nothing computed.
constexpr int kSlicerNone = -1;
constexpr int kSlicerHarmonic = 0;
constexpr int kSlicerTopology = 1;
constexpr int kHarmonicModeCount = 10;
constexpr int kTopologyModeCount = 9;
using InspectorPath = alice2::slicing::InspectorPathSnapshot;
using InspectorPaths = std::vector<InspectorPath>;

inline int displayModeCount(int slicer)
{
    if (slicer == kSlicerNone) return 1;
    return slicer == kSlicerTopology ? kTopologyModeCount : kHarmonicModeCount;
}

inline const char* displayModeName(int slicer, int mode)
{
    static const char* harmonic[kHarmonicModeCount] = {
        "Input preview (transparent block, bracing, slot point)",
        "Input mesh (colored top/bottom)", "Tetrahedra volume mesh",
        "Method 2 (u,v) check",
        "Tracing curves (failed red, top success green)",
        "Print paths + path / width / FaceTag fields", "Print mesh (TCP-aligned beads)",
        "Sampled path per layer (up/down: layer) - 3D + 2D targets",
        "Raw SDF contour per layer (up/down: layer) - before PrintSyn",
        "FaceTag samples + ownership field (up/down: layer)"};
    static const char* topology[kTopologyModeCount] = {
        "Input preview (transparent block, bracing, slot point)",
        "Input mesh (colored top/bottom)", "V-loops + vertex value t (blue 0 -> red 1)",
        "Section meshes", "Print paths + path / width / FaceTag fields", "Print mesh (TCP-aligned beads)",
        "Sampled path per layer (up/down: layer) - 3D + 2D targets",
        "Raw SDF contour per layer (up/down: layer) - before PrintSyn",
        "FaceTag samples + ownership field (up/down: layer)"};
    if (slicer == kSlicerNone) return "Input preview (transparent block, bracing, slot point)";
    const int count = displayModeCount(slicer);
    const int m = ((mode % count) + count) % count;
    return slicer == kSlicerTopology ? topology[m] : harmonic[m];
}
struct SlicerState {
  std::string inputMeshPath;
  zSpace::zObjMesh inputMesh;
  zSpace::zObjMesh printMesh;
  // Bracing from the USD stage, in world coordinates.
  zSpace::zObjGraph bracingGraph, topBracingGraph;
  bool haveTopBracing = false;
  // Required single point read from /Slicer_slot.
  zSpace::zPoint slotAnchor;
  bool haveSlotAnchor = false;
  // Settings from /Slicer_setting, normalized to millimetres, shared by both
  // slicers.
  zSpace::SlicerSettings settings = alice2::slicing::defaultSlicerSettings();
  zSpace::PrintSynSetting printSettings =
      alice2::slicing::defaultPrintSynSettings();
  zSpace::zObjGraph tetWireGraph;
  // Only the picked slicer exists (created by runSelectedSlicer()); both
  // null until a slicer button is pressed after loading.
  std::unique_ptr<zSpace::HarmonicSlicer> slicer;
  std::unique_ptr<zSpace::TopologySlicer> topoSlicer;
  zSpace::zIntArray
      faceTags; // from USD FaceTag attributes, shared by both slicers
  zSpace::zIntArray
      faceWidthIds; // width group per face (side_<n> -> BoundaryWidth[n])
  bool haveBracing = false;
  bool inputLoaded = false; // mesh read by loadInputs()
  // Input mesh split per face group (bottom, top, side_<n>) and each group's
  // flat color - see buildInputGroups(); widthPalette is the width palette
  // shared with the width field minimap.
  std::vector<zSpace::zObjMesh> inputGroupMeshes;
  std::vector<Color> inputGroupColors;
  zSpace::zScalarArray widthPalette;
  int slicerChoice =
      kSlicerNone; // "Harmonic | Topology" button group (-1 = none lit)
  int lastSlicerChoice = kSlicerNone; // last value seen by update()
  int displayMode =
      0; // index into the active slicer's display modes - see displayModeName()
  int inspectLayer =
      0; // layer shown by the layer inspector mode (up/down arrow)

  std::unique_ptr<SimpleUI> ui;
  int importAction = -1;
  int exportAction = -1;
  // computeProcessedPrintPaths()'s cached result, replayed every frame by
  // drawFieldPrintPaths() - [layer][segment], already resolved to
  // world-space endpoints, with the segment's track (outer = pink).
  static Color faceTagColor(int tag);
  const zSpace::zTsField::FaceTagSource *faceTagSource(int layer) const;
  void drawFieldPrintPaths(Renderer& renderer);
  static void drawProcessedPathMarkers(const alice2::slicing::PrintPathMarkers& markers);
  void drawHarmonicFieldMinimap(Renderer& renderer);
  void drawTopologyFieldMinimap(Renderer& renderer);
  bool isLayerInspectorMode() const;
  zSpace::zSlicer* activeSlicer() const;
  int printSectionOffset() const;
  int inspectorLayerCount() const;
  void cacheRawContourLayer(int layer);
  void drawLayerInspector(Renderer& renderer, bool raw = false, bool faceTags = false);
  void drawFieldMinimap(Renderer& renderer, const zSpace::zObjMeshScalarField& field,
                      const zSpace::zScalarArray& pathValues, const zSpace::zScalarArray& widthValues,
                      const char* pathLabel, const InspectorPaths* paths2D = nullptr,
                      bool showFeatures = true, int layer = 0);
  alice2::slicing::SlicerFieldPreview fieldPreview;
    std::vector<InspectorPaths> processedInspector3D, processedInspector2D;
    std::vector<InspectorPaths> rawInspector3D, rawInspector2D;
  std::vector<alice2::slicing::PrintPathMarkers> processedMarkers;
  zSpace::PrintPathArray rawContours2D, rawContours3D;
  std::vector<char> rawContourReady;
  struct PathSegment {
    int faceTag = 0;
    Vec3 a;
    Vec3 b;
    bool outer = false;
  };
  std::vector<std::vector<PathSegment>> fieldPathSegments;
};
void focusCameraOnInputMesh(SlicerState &state, Scene &scene);
zDisplayMeshSetting ghostMeshDisplay(SlicerState &state, Scene &scene);
void drawVLoops(SlicerState &state, Scene &scene);
void drawSectionMeshes(SlicerState &state, Scene &scene);
void drawSlotAnchor(SlicerState &state, Scene &scene, Renderer &renderer);
void drawInputPreview(SlicerState &state, Scene &scene);
void drawBracingGraph(SlicerState &state, Scene &scene);
void drawGhostInputMesh(SlicerState &state, Scene &scene);
void buildInputGroups(SlicerState &state, Scene &scene,
                      std::string &outSummary);
void drawInputColored(SlicerState &state, Scene &scene);
void drawFailedTraces(SlicerState &state, Scene &scene, Renderer &renderer);
void drawTopSuccessTraces(SlicerState &state, Scene &scene, Renderer &renderer);
void drawTrace(SlicerState &state, Scene &scene, Renderer &renderer,
               zSpace::zObjGraph &graph, const zSpace::zPoint &start,
               const Color &color);
void drawTetWireframe(SlicerState &state, Scene &scene);
void drawHarmonicIsoUV(SlicerState &state, Scene &scene);
void rebuildTetWireGraph(SlicerState &state, Scene &scene);
void colorHarmonicIsoByUV(SlicerState &state, Scene &scene);
void drawUVGradientLegend(SlicerState &state, Scene &scene, Renderer &renderer);
} // namespace alice2::slicer

#endif // ALICE2_SLICER_IO_ONLY
