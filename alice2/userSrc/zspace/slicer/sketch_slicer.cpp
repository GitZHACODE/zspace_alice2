#define __MAIN__
#include "slicer.h"
#ifdef __MAIN__

#include <zspace/interface.h>
#include <zspace/slicing.h>
#include <zspace/zSlicingSettings.h>

// clang-format off
#include <windows.h>
#include <commdlg.h>
// clang-format on

#include <alice2.h>
#include <sketches/SketchRegistry.h>

// All three modes share USD import, PrintSyn processing and export.
#include <cctype>
#include <stdexcept>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace alice2;
using namespace alice2::slicer;

namespace {

using alice2::slicing::defaultPrintSynSettings;
using alice2::slicing::defaultSlicerSettings;

// Native Windows "Open File" dialog, same pattern as userSrc/zspace/sketch.cpp.
// Returns true and fills outPath if the user picked an existing file; false
// (outPath untouched) if they cancelled.
inline bool openFileDialog(const char *filter, const char *title,
                           std::string &outPath) {
  char fileBuffer[MAX_PATH] = {0};
  OPENFILENAMEA ofn = {};
  ofn.lStructSize = sizeof(ofn);
  ofn.hwndOwner = GetActiveWindow();
  ofn.lpstrFilter = filter;
  ofn.lpstrFile = fileBuffer;
  ofn.nMaxFile = MAX_PATH;
  ofn.lpstrTitle = title;
  ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;

  if (GetOpenFileNameA(&ofn)) {
    outPath = fileBuffer;
    return true;
  }
  return false;
}

} // namespace

class SlicerSketch : public ISketch {
public:
  std::string getName() const override {
    return "Slicer End-to-End Test (Harmonic | Topology | Heat)";
  }
  std::string getDescription() const override {
    return "Loads a tagged USD mesh and runs the Harmonic, Heat or "
           "Topology pipeline, then extracts paths and maps them "
           "directly to 3D.";
  }
  std::string getAuthor() const override { return "alice2 + zspace_toolsets"; }

  void setup() override {
    scene().setBackgroundColor(Color(1.0f, 1.0f, 1.0f, 1.0f));
    scene().setShowGrid(false);
    scene().setShowAxes(false);

    setupUI();
  }

  void cleanup() override { state.fieldPreview.clear(); }

  void update(float /*deltaTime*/) override {
    if (state.importAction == 0) {
      state.importAction = -1;
      importUSD();
    }
    if (state.slicerChoice != state.lastSlicerChoice) {
      if (state.activateChoice())
        logOk("Slicer", std::string("Restored cached ") + state.activeSlicer()->getStatus());
      else if (state.inputLoaded && state.slicerChoice != kSlicerNone)
        runSelectedSlicer();
    }
    if (state.exportAction == 0) {
      state.exportAction = -1;
      exportPrintPath();
    }
  }

  bool onKeyPress(unsigned char key, int, int) override {
    if (key == 'k') {
      state.displayMode =
          (state.displayMode + 1) % displayModeCount(state.slicerChoice);
      return true;
    }

    if (key == 'K') {
      const int count = displayModeCount(state.slicerChoice);
      state.displayMode = (state.displayMode - 1 + count) % count;
      return true;
    }

    // Layer inspector: up / down arrow (alice2 key codes 201 / 203).
    if ((key == 201 || key == 203) && state.isLayerInspectorMode()) {
      const int count = state.inspectorLayerCount();
      if (count > 0)
        state.inspectLayer =
            (std::max)(0, (std::min)(count - 1, state.inspectLayer +
                                                    (key == 201 ? 1 : -1)));
      return true;
    }

    return false;
  }

  bool onMousePress(int button, int buttonState, int x, int y) override {
    return state.ui && state.ui->onMousePress(button, buttonState, x, y);
  }

  bool onMouseMove(int x, int y) override {
    return state.ui && state.ui->onMouseMove(x, y);
  }

  void draw(Renderer &renderer, Camera &) override {
    if (state.slicerChoice == kSlicerNone ||
        (state.slicerChoice == kSlicerTopology && !state.topoSlicer) ||
        (isFieldSlicer(state.slicerChoice) && !state.slicer)) {
      drawInputPreview(state, scene());
    } else if (state.slicerChoice == kSlicerTopology) {
      switch (state.displayMode) {
      case 0:
        drawInputPreview(state, scene());
        break;
      case 1:
        drawInputColored(state, scene());
        drawBracingGraph(state, scene());
        break;
      case 2:
        drawInputColored(state, scene());
        drawVLoops(state, scene());
        break;
      case 3:
        drawGhostInputMesh(state, scene());
        drawSectionMeshes(state, scene());
        break;
      case 4:
        drawGhostInputMesh(state, scene());
        state.drawFieldPrintPaths(renderer);
        state.drawTopologyFieldMinimap(renderer);
        break;
      case 5:
        drawPrintMesh();
        break;
      case 6:
        drawGhostInputMesh(state, scene());
        state.drawLayerInspector(renderer);
        break;
      case 7:
        drawGhostInputMesh(state, scene());
        state.drawLayerInspector(renderer, true);
        break;
      case 8:
        drawGhostInputMesh(state, scene());
        state.drawLayerInspector(renderer, false, true);
        break;
      default:
        break;
      }
    } else if (state.displayMode == 2 ||
               (state.slicerChoice == kSlicerHeat && state.displayMode == 3)) {
      drawHeatSurface(renderer, state.displayMode == 3);
    } else {
      const int offset = state.displayMode < 2 ? 0 : state.slicerChoice == kSlicerHeat ? 2 : 1;
      switch (state.displayMode - offset) {
      case 0:
        drawInputPreview(state, scene());
        break;
      case 1:
        drawInputColored(state, scene());
        drawBracingGraph(state, scene());
        break;
      case 2:
        drawTetWireframe(state, scene());
        break;
      case 3:
        drawGhostInputMesh(state, scene());
        drawHarmonicIsoUV(state, scene());
        drawUVGradientLegend(state, scene(), renderer);
        break;
      case 4:
        drawGhostInputMesh(state, scene());
        drawFailedTraces(state, scene(), renderer);
        drawTopSuccessTraces(state, scene(), renderer);
        break;
      case 5:
        drawGhostInputMesh(state, scene());
        state.drawFieldPrintPaths(renderer);
        state.drawHarmonicFieldMinimap(renderer);
        break;
      case 6:
        drawPrintMesh();
        break;
      case 7:
        drawGhostInputMesh(state, scene());
        state.drawLayerInspector(renderer);
        break;
      case 8:
        drawGhostInputMesh(state, scene());
        state.drawLayerInspector(renderer, true);
        break;
      case 9:
        drawGhostInputMesh(state, scene());
        state.drawLayerInspector(renderer, false, true);
        break;
      default:
        break;
      }
    }

    drawSlotAnchor(state, scene(), renderer);

    renderer.setColor(Color(0.08f, 0.09f, 0.12f, 1.0f));
    renderer.drawString(getName(), 10, 28);
    std::ostringstream modeLine;
    modeLine << (state.slicerChoice == kSlicerNone       ? "[No slicer] "
                 : state.slicerChoice == kSlicerTopology ? "[Topology] "
                                                         : state.slicerChoice == kSlicerHeat ? "[Heat] " : "[Harmonic] ")
             << "'k'/'K' cycle display forward/back ("
             << (state.displayMode + 1) << "/"
             << displayModeCount(state.slicerChoice) << ": "
             << displayModeName(state.slicerChoice, state.displayMode) << ")";
    renderer.drawString(modeLine.str(), 10, 50);
    if (!state.inputLoaded) {
      renderer.drawString("Click Import USD to load AG_block, Slicer_bracing, "
                          "Slicer_slot, Slicer_setting and optional Slicer_bracing_top.",
                          10, 68);
    } else if (state.slicerChoice == kSlicerNone) {
      renderer.drawString(
          "Inputs loaded - pick Harmonic, Topology or Heat below to run that slicer.",
          10, 68);
    }

    // Draw controls above the display overlays.
    if (state.ui)
      state.ui->draw(renderer);
  }

private:
  void cacheHeatSurface() {
    const auto &tet = state.slicer->getTetVolume();
    using Edge = std::pair<int,int>;
    std::array<std::set<Edge>,2> edges;
    for (int side = 0; side < 2; ++side) {
      const auto &faces = side ? tet.HeatSurface.Triangles : tet.Surface.Triangles;
      for (const auto &v : faces)
        for (int i = 0; i < 3; ++i)
          edges[side].insert(std::minmax(v[i],v[(i+1)%3]));
    }
    for (int side = 0; side < 2; ++side)
      for (const auto &e : edges[side])
        state.heatEdges[side].push_back({e.first,e.second,state.slicerChoice == kSlicerHeat && !edges[1-side].count(e)});
  }

  void drawHeatSurface(Renderer &renderer, bool after) {
    const auto &tet = state.slicer->getTetVolume();
    const auto &points = tet.Surface.Positions;
    const auto &edges = state.heatEdges[after];
    const Color changed = after ? Color(0.0f,0.62f,0.34f,1) : Color(0.94f,0.31f,0.04f,1);
    const auto point = [&](int i) { return Vec3(points[i].x,points[i].y,points[i].z); };
    const auto xyz = [](const Eigen::Vector3d &v) { return Vec3(float(v.x()),float(v.y()),float(v.z())); };
    for (const auto &e : edges) {
      if (after && e.changed) {
        const auto &path = tet.HeatSurface.Paths.at({e.a,e.b});
        for (size_t i = 1; i < path.size(); ++i)
          renderer.drawLine(xyz(path[i-1]), xyz(path[i]), changed, 3.5f);
      } else {
        renderer.drawLine(point(e.a), point(e.b), e.changed ? changed : Color(0.27f,0.34f,0.45f,1),
                          e.changed ? 3.5f : 1.0f);
      }
    }
    std::ostringstream label;
    label << points.size() << " surface vertices | " << edges.size() << " edges | "
          << tet.Volumes.size() << " tets";
    if (state.slicerChoice == kSlicerHeat)
      label << " | " << tet.HeatSurface.Flips << " flips | " << tet.HeatSurface.Blocked << " unresolved";
    renderer.setColor(Color(0.08f,0.09f,0.12f,1));
    renderer.drawString(label.str(),10,88);
  }

  void drawPrintMesh() {
    zDisplayMeshSetting display;
    display.showVertices = false;
    display.showEdges = true;
    display.showFaces = true;
    display.faceColor = Color(0.65f, 0.65f, 0.65f, 1.0f);
    display.edgeColor = Color(0.1f, 0.1f, 0.1f, 1.0f);
    scene().draw(state.printMesh, display);
  }

  void setupUI() {
    state.ui = std::make_unique<SimpleUI>(input());
    state.ui->setTheme(SimpleUI::UITheme::Dark);
    state.ui->addButtonGroup({"Import USD"}, Vec2{10.0f, 440.0f}, 220.0f, 26.0f,
                             0.0f, state.importAction);
    state.ui->addButtonGroup({"Harmonic", "Topology", "Heat"}, Vec2{10.0f, 480.0f},
                             70.0f, 26.0f, 5.0f, state.slicerChoice);
    state.ui->addButtonGroup({"Export USD"}, Vec2{10.0f, 520.0f}, 220.0f, 26.0f,
                             0.0f, state.exportAction);
  }

  void importUSD() {
    std::string picked;
    const char *filter =
        "USD inputs (*.usd;*.usda;*.usdc)\0*.usd;*.usda;*.usdc\0";
    if (!openFileDialog(filter, "Select slicer input", picked))
      return;
    state.inputMeshPath = std::move(picked);
    loadInputs();
    if (state.inputLoaded)
      focusCameraOnInputMesh(state, scene());
  }

  void exportPrintPath() {
    auto *slicer = state.activeSlicer();
    if (!slicer) {
      logFail("Export USD", "Run a slicer and PrintSyn before exporting.");
      return;
    }
    const auto &path = slicer->getResultantPrintPath();
    if (zSpace::zFnGraph(const_cast<zSpace::zObjGraph &>(path.graph))
            .numVertices() < 2) {
      logFail("Export USD",
              "No combined print path is available; complete PrintSyn first.");
      return;
    }
    if (!isUSDInput()) {
      logFail(
          "Export USD",
          "Load a USD input to export input geometry and printpath together.");
      return;
    }
    char fileBuffer[MAX_PATH] = {};
    if (state.inputMeshPath.size() >= MAX_PATH) {
      logFail("Export USD", "Input path is too long for the save dialog.");
      return;
    }
    std::copy(state.inputMeshPath.begin(), state.inputMeshPath.end(),
              fileBuffer);
    OPENFILENAMEA dialog = {};
    dialog.lStructSize = sizeof(dialog);
    dialog.hwndOwner = GetActiveWindow();
    dialog.lpstrFilter =
        "USD files (*.usda;*.usdc;*.usd)\0*.usda;*.usdc;*.usd\0";
    dialog.lpstrFile = fileBuffer;
    dialog.nMaxFile = MAX_PATH;
    dialog.lpstrTitle = "Save input USD with printpath";
    dialog.lpstrDefExt = "usda";
    dialog.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (!GetSaveFileNameA(&dialog)) {
      if (CommDlgExtendedError() != 0)
        logFail("Export USD", "Could not open the save dialog.");
      return;
    }
    std::string error;
    if (!zSpace::zTsIO::exportUSD(
            path, state.inputMeshPath, fileBuffer,
            static_cast<int>(slicer->getPrintPaths3D().size()), &error, 0,
            &slicer->getPrintPaths3D()))
      logFail("Export USD", error);
    else
      logOk("Export USD", std::string("Saved ") + fileBuffer);
  }

  // Console status in the same style as the ts3dp library's own prints:
  // green = success, red = failure, "[source]" names who is reporting
  // (HarmonicSlicer / TopologySlicer / Input). Each slicer step prints
  // its own "[zXxxSlicer::step]" line, so the sketch doesn't repeat them.
  static void logOk(const std::string &source, const std::string &message) {
    zSpace::zTsUtils::printSuccess("[" + source + "] " + message);
  }
  static void logInput(const std::string &message) {
    std::cout << "\033[37m[Input] " << message << "\033[0m\n" << std::flush;
  }
  static void logFail(const std::string &source, const std::string &message) {
    zSpace::zTsUtils::printError("[" + source + "] " + message);
  }

  // Extract paths, run PrintSyn, then cache the processed 3D paths for display.
  void computeProcessedPrintPaths(zSpace::zSlicer &slicer) {
    state.fieldPathSegments.clear();
    // computePostProcess performs extraction itself; do not extract twice.
    // Retain partial outputs for inspection if a PrintSyn stage fails.
    state.complete = timedCompute([&] { return slicer.computePostProcess(state.printSettings); });
    if (!state.complete)
      logFail("PrintSyn", slicer.getStatus());

    const auto &layers = slicer.getPrintPaths3D();
        state.rawContours2D.assign(layers.size(), {}); state.rawContours3D.assign(layers.size(), {});
        state.rawContourReady.assign(layers.size(), 0);
        state.rawInspector3D.assign(layers.size(), {}); state.rawInspector2D.assign(layers.size(), {});
        state.processedInspector3D.assign(layers.size(), {}); state.processedInspector2D.assign(layers.size(), {});
    std::string meshError;
    if (!layers.empty() && !zSpace::zTsUtils::buildPrintMesh(layers, state.printMesh, &meshError))
      logFail("Print mesh", meshError);
        state.fieldPathSegments.assign(layers.size(), std::vector<SlicerState::PathSegment>());
        state.processedMarkers.resize(layers.size());
        const auto& paths2D = slicer.getPrintPaths2D();
        for (size_t k = 0; k < layers.size(); ++k) {
            if (k < paths2D.size()) for (const auto& path : paths2D[k])
                state.processedInspector2D[k].push_back(alice2::slicing::inspectorPathSnapshot(path, state.printSettings.FeatureAngleTol));
            for (const zSpace::PrintPath& path : layers[k]) {
                state.processedInspector3D[k].push_back(alice2::slicing::inspectorPathSnapshot(path, state.printSettings.FeatureAngleTol));
                const auto markers = alice2::slicing::printPathMarkers(path, state.printSettings.FeatureAngleTol);
                state.processedMarkers[k].Targets.insert(state.processedMarkers[k].Targets.end(), markers.Targets.begin(), markers.Targets.end());
                state.processedMarkers[k].Features.insert(state.processedMarkers[k].Features.end(), markers.Features.begin(), markers.Features.end());
                zSpace::zFnGraph fn(const_cast<zSpace::zObjGraph&>(path.graph));
                zSpace::zPointArray positions;
                zSpace::zIntArray edges;
                fn.getVertexPositions(positions);
                fn.getEdgeData(edges);
                // Per-vertex inner(0)/outer(1) tag; empty for a single perimeter.
                const auto trackAt = [&](int v) {
                    return (v >= 0 && v < static_cast<int>(path.trackIds.size())) ? path.trackIds[v] : 0.0f;
                };
                for (size_t e = 0; e + 1 < edges.size(); e += 2) {
                    const zSpace::zPoint& pa = positions[edges[e]];
                    const zSpace::zPoint& pb = positions[edges[e + 1]];
                    SlicerState::PathSegment seg;
                    seg.a = Vec3(static_cast<float>(pa.x), static_cast<float>(pa.y), static_cast<float>(pa.z));
                    seg.b = Vec3(static_cast<float>(pb.x), static_cast<float>(pb.y), static_cast<float>(pb.z));
                    seg.faceTag=e/2<path.edgeFaceTags.size()?path.edgeFaceTags[e/2]:0;
                    seg.outer = 0.5f * (trackAt(edges[e]) + trackAt(edges[e + 1])) >= 0.5f;
                    state.fieldPathSegments[k].push_back(seg);
                }
            }
        }
    }

  // Read named geometry and settings from the USD stage.
  bool isUSDInput() const {
    const auto dot = state.inputMeshPath.find_last_of('.');
    std::string ext =
        dot == std::string::npos ? "" : state.inputMeshPath.substr(dot);
    for (char &c : ext)
      c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return ext == ".usd" || ext == ".usda" || ext == ".usdc";
  }

#if defined(ALICE2_SLICER_USD)
  void loadUSDInputs() {
    zSpace::zTsIO::SlicerUSDInput input;
    std::string error;
    logInput("File: " + state.inputMeshPath);
    if (!zSpace::zTsIO::importUSD(state.inputMeshPath, input,
                                                     &error)) {
      logFail("Input", error);
      return;
    }
    try {
      state.settings = input.Settings;
      state.printSettings = input.PrintSettings;
      for (const auto &key : input.UnknownSettings)
        logFail("Settings", "ignoring unknown setting '" + key + "'");
      state.settings.BracingCurveWidths = input.BracingPrintWidths;
      if (!input.BracingPrintWidths.empty())
        state.settings.BracingWidth = input.BracingPrintWidths.front();
      state.faceTags = std::move(input.FaceTags);
      state.faceWidthIds = std::move(input.FaceWidthIds);
      if (state.settings.BoundaryWidth.empty())
        throw std::runtime_error("Block has no side faces.");
      state.inputMesh = std::move(input.Block);
      state.bracingGraph = std::move(input.Bracing);
      state.topBracingGraph = std::move(input.TopBracing);
      state.haveTopBracing = input.TopBracingCurveCount > 0;
      zSpace::zFnMesh source(state.inputMesh);
      zSpace::zFnGraph bracing(state.bracingGraph);
      state.haveBracing = bracing.numEdges() > 0;
      state.slotAnchor = input.StartPoint;
      state.haveSlotAnchor = true;
      std::string groups;
      buildInputGroups(state, scene(), groups);
      logInput("block Mesh: vertices=" + std::to_string(source.numVertices()) +
               " faces=" + std::to_string(source.numPolygons()) +
               " | face groups:" + groups);
      logInput(
          "bracing Curves: ribs=" + std::to_string(input.BracingCurveCount) +
          " vertices=" + std::to_string(bracing.numVertices()) +
          " edges=" + std::to_string(bracing.numEdges()));
      if (state.haveTopBracing)
        logInput("top bracing curves: " + std::to_string(input.TopBracingCurveCount));
      logInput("slotpoint Points: points=1");
      logOk("Settings", "Loaded /Slicer_setting; geometry and dimensional "
                        "settings normalized to mm (source metersPerUnit=" +
                            std::to_string(input.MetersPerUnit) + ").");
      state.inputLoaded = true;
    } catch (const std::exception &e) {
      logFail("Input", e.what());
      state.inputLoaded = false;
    }
  }

#endif

  void loadInputs() {
    state.invalidateResults();
    state.slicerChoice = state.lastSlicerChoice = kSlicerNone;
    state.displayMode = 0;
    state.inputLoaded = false;
    state.haveBracing = false;
    state.haveTopBracing = false;
    zSpace::zFnGraph(state.topBracingGraph).clear();
    state.haveSlotAnchor = false;
    state.slotAnchor = zSpace::zPoint(0, 0, 0);
    zSpace::zFnGraph(state.bracingGraph).clear();
    zSpace::zFnMesh(state.inputMesh).clear();

#if defined(ALICE2_SLICER_USD)
    if (!isUSDInput()) {
      logFail("Input", "Only USD input is supported.");
      return;
    }
    loadUSDInputs();
#else
    logFail("Input", "USD input requires OpenUSD support in this build.");
#endif
  }
  void runSelectedSlicer() {
    computeSeconds = 0.0;
    if (state.slicerChoice == kSlicerTopology) {
      state.slicer.reset();
      if (!state.topoSlicer)
        state.topoSlicer = std::make_unique<zSpace::TopologySlicer>();
      runTopologyPipeline();
    } else if (isFieldSlicer(state.slicerChoice)) {
      state.topoSlicer.reset();
      if (!state.slicer)
        state.slicer = std::make_unique<zSpace::HarmonicSlicer>();
      runHarmonicPipeline();
    }
    const zSpace::zSlicer *active = state.slicerChoice == kSlicerTopology
        ? static_cast<const zSpace::zSlicer *>(state.topoSlicer.get())
        : static_cast<const zSpace::zSlicer *>(state.slicer.get());
    if (!active) return;
    const auto &path = active->getResultantPrintPath();
    zSpace::zFnGraph graph(const_cast<zSpace::zObjGraph &>(path.graph));
    state.complete = state.complete && graph.numVertices() > 1 && !active->getPrintPaths3D().empty();
    std::ostringstream summary;
    summary << std::fixed << std::setprecision(3)
            << (state.slicerChoice == kSlicerTopology ? "Topology" : state.slicerChoice == kSlicerHeat ? "Heat" : "Harmonic")
            << " | Layers: " << active->getPrintPaths3D().size()
            << " | Printpath points: " << graph.numVertices()
            << " | Compute: " << computeSeconds << " s"
            << " | Data transfer: 0.000 s"
            << " | Total: " << computeSeconds << " s";
    std::cout << summary.str() << std::endl;
  }

  // Time algorithm calls only; scene/display preparation is outside these calls.
  double computeSeconds = 0.0;
  template <typename F> bool timedCompute(F &&call) {
    const auto start = std::chrono::steady_clock::now();
    const bool ok = call();
    computeSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
    return ok;
  }

  void runHarmonicPipeline() {
    zSpace::SlicerSettings settings = state.settings;
    const char *label = state.slicerChoice == kSlicerHeat ? "Heat" : "HarmonicSlicer";
    fitBoundaryWidths(settings, label);
    state.slicer->setUseHeatField(state.slicerChoice == kSlicerHeat);
    state.slicer->setSettings(settings);
    state.slicer->setInputMesh(state.inputMesh, state.faceTags,
                               state.faceWidthIds);
    if (state.haveBracing)
      state.slicer->setBracingGraph(state.bracingGraph);
    else
      state.slicer->clearBracingGraph();
    if (state.haveTopBracing)
      state.slicer->setTopBracingGraph(state.topBracingGraph);
    else
      state.slicer->clearTopBracingGraph();
    if (state.haveSlotAnchor)
      state.slicer->setSlotAnchor(state.slotAnchor);
    else
      state.slicer->clearSlotAnchor();

    // Every step runs only if the previous one succeeded - a failed step
    // stops the run (nothing after it has an input).
    const auto stopped = [&](bool ok, const char *step) {
      if (!ok)
        logFail(label, std::string("run stopped at ") + step + ".");
      return !ok;
    };
    if (stopped(timedCompute([&] { return state.slicer->computeBasicStructure(); }), "computeBasicStructure"))
      return; // step 1: tag and tetrahedralize
    rebuildTetWireGraph(state, scene());
    cacheHeatSurface();
    if (stopped(timedCompute([&] { return state.slicer->computeHarmonicField(); }), "computeHarmonicField"))
      return; // step 3: selected slicing field (w)
    if (stopped(timedCompute([&] { return state.slicer->computeVolumetricParameterization(); }),
                "computeVolumetricParameterization"))
      return; // step 4: tracing (u,v) values
    if (stopped(timedCompute([&] { return state.slicer->computeContours(); }), "computeContours"))
      return; // step 5: slice meshes, ARAP charts and boundaries
    colorHarmonicIsoByUV(state, scene());
    if (stopped(timedCompute([&] { return state.slicer->computeField(); }), "computeField"))
      return; // step 7: per-layer path/width fields
    computeProcessedPrintPaths(
        *state.slicer); // Process once and cache per-layer display paths.
  }

  // Topology slicer + its post-processing, with the loaded settings
  // (shared entries are read). BoundaryWidth covers the side-face width groups.
  void runTopologyPipeline() {
    zSpace::SlicerSettings settings = state.settings;
    fitBoundaryWidths(settings, "TopologySlicer");
    state.topoSlicer->setSettings(settings);
    state.topoSlicer->setInputMesh(state.inputMesh, state.faceTags,
                                   state.faceWidthIds);
    state.topoSlicer->setBracingGraph(
        state.bracingGraph); // empty graph = no bottom guide
    if (state.haveTopBracing)
      state.topoSlicer->setTopBracingGraph(state.topBracingGraph);
    else
      state.topoSlicer->clearTopBracingGraph();
    if (state.haveSlotAnchor)
      state.topoSlicer->setSlotAnchor(state.slotAnchor);
    else
      state.topoSlicer->clearSlotAnchor();

    // The settings are absolute lengths. On a model in other units than
    // the settings assume they explode into millions of layers / field
    // cells and the run never finishes - refuse instead of freezing the app.
    {
      zSpace::zPoint minBB, maxBB;
      zSpace::zFnMesh(state.inputMesh).getBounds(minBB, maxBB);
      const double layers = settings.PrintLayerCount > 0 ? settings.PrintLayerCount :
          (maxBB.z - minBB.z) / settings.LayerSpacing;
      const double cells = ((maxBB.x - minBB.x) * settings.FieldScaleUp /
                            settings.FieldCellSize) *
                           ((maxBB.y - minBB.y) * settings.FieldScaleUp /
                            settings.FieldCellSize);
      constexpr double kMaxLayers = 2000.0;
      constexpr double kMaxCells = 4.0e6;
      if (layers > kMaxLayers || cells > kMaxCells) {
        std::ostringstream out;
        out << "run skipped: ~" << static_cast<long long>(layers)
            << " layers / ~" << static_cast<long long>(cells)
            << " field cells per layer (limits " << kMaxLayers << " / "
            << kMaxCells
            << ") - check LayerSpacing / FieldCellSize against the model's "
               "size.";
        logFail("TopologySlicer", out.str());
        return;
      }
    }

    // computeSlicer builds the basic structure and stops if any step fails.
    if (!timedCompute([&] { return state.topoSlicer->computeSlicer(); })) {
      logFail("TopologySlicer", "run stopped at computeSlicer.");
      return;
    }
    computeProcessedPrintPaths(*state.topoSlicer);
  }

  // One BoundaryWidth entry per width group the side faces use (side_<n>):
  // keeps the given ones, pads with the last.
  void fitBoundaryWidths(zSpace::SlicerSettings &settings,
                         const std::string &source) {
    const int groups = std::max(1, zSpace::zTsUtils::widthGroupCount(
                                       state.faceTags, state.faceWidthIds));
    std::vector<float> &widths = settings.BoundaryWidth;
    if (int(widths.size()) < groups) {
      const float fill = widths.empty() ? 0.06f : widths.back();
      logFail(source, "BoundaryWidth has " + std::to_string(widths.size()) +
                          " entries for " + std::to_string(groups) +
                          " width groups - padded with " +
                          std::to_string(fill) + ".");
      widths.resize(groups, fill);
    }
  }

  SlicerState state;
};

ALICE2_REGISTER_SKETCH_AUTO(SlicerSketch)

#endif // __MAIN__
