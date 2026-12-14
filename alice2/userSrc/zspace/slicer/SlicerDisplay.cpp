#include "slicer.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <sstream>
namespace alice2::slicer {
void focusCameraOnInputMesh(SlicerState &state, Scene &scene) {

  zSpace::zPoint minBB;
  zSpace::zPoint maxBB;
  zSpace::zFnMesh fn(state.inputMesh);
  if (fn.numVertices() == 0)
    return;
  fn.getBounds(minBB, maxBB);
  const auto includePoint = [&](const zSpace::zPoint &p) {
    minBB.x = (std::min)(minBB.x, p.x);
    minBB.y = (std::min)(minBB.y, p.y);
    minBB.z = (std::min)(minBB.z, p.z);
    maxBB.x = (std::max)(maxBB.x, p.x);
    maxBB.y = (std::max)(maxBB.y, p.y);
    maxBB.z = (std::max)(maxBB.z, p.z);
  };
  if (state.haveBracing) {
    zSpace::zPointArray points;
    zSpace::zFnGraph(state.bracingGraph).getVertexPositions(points);
    for (const auto &p : points)
      includePoint(p);
  }
  if (state.haveSlotAnchor)
    includePoint(state.slotAnchor);

  auto *app = Application::getInstance();
  auto &camera = app->getCamera();
  auto &controller = app->getCameraController();
  const Vec3 low(static_cast<float>(minBB.x), static_cast<float>(minBB.y),
                 static_cast<float>(minBB.z));
  const Vec3 high(static_cast<float>(maxBB.x), static_cast<float>(maxBB.y),
                  static_cast<float>(maxBB.z));
  const float radius = (std::max)(0.001f, (high - low).length() * 0.5f);
  if (!std::isfinite(radius))
    return;
  const float aspect = (std::max)(0.01f, camera.getAspectRatio());
  const float halfFov =
      (std::max)(1.0f, (std::min)(170.0f, camera.getFieldOfView())) *
      0.00872664626f;
  const float limitingAngle =
      (std::min)(halfFov, std::atan(std::tan(halfFov) * aspect));
  const float distance = 1.2f * radius / std::sin(limitingAngle);
  const float nearPlane = radius * 1e-4f;
  const float farPlane = distance + radius * 100.0f;
  camera.setNearPlane(nearPlane);
  camera.setFarPlane(farPlane);
  if (camera.getProjectionType() == ProjectionType::Orthographic) {
    const float halfHeight = 1.2f * radius / (std::min)(1.0f, aspect);
    camera.setOrthographic(-halfHeight * aspect, halfHeight * aspect,
                           -halfHeight, halfHeight, nearPlane, farPlane);
  }
  controller.setOrbitCenter((low + high) * 0.5f);
  controller.setOrbitDistance(distance);
  controller.setPanSpeed(radius * 0.01f);
  controller.setZoomSpeed(radius * 0.1f);
}

zDisplayMeshSetting ghostMeshDisplay(SlicerState &state, Scene &scene) {

  zDisplayMeshSetting meshDisplay;
  meshDisplay.showVertices = false;
  meshDisplay.showEdges = true;
  meshDisplay.showFaces = true;
  meshDisplay.faceColor = Color(0.75f, 0.8f, 0.9f, 0.35f);
  meshDisplay.edgeColor = Color(0.75f, 0.8f, 0.9f, 0.45f);
  meshDisplay.edgeWidth = 1.0f;
  return meshDisplay;
}

void drawVLoops(SlicerState &state, Scene &scene) {

  for (zSpace::zObjGraph &g : state.topoSlicer->getVLoops())
    scene.draw(g, Display::lines(Color(0.05f, 0.05f, 0.05f, 1.0f), 3.0f));
}

void drawSectionMeshes(SlicerState &state, Scene &scene) {

  zDisplayMeshSetting wire;
  wire.showVertices = false;
  wire.showFaces = false;
  wire.showEdges = true;
  wire.edgeColor = Color(0.1f, 0.25f, 0.8f, 0.8f);
  wire.edgeWidth = 1.0f;
  for (zSpace::zObjMesh &m : state.topoSlicer->getIsoMeshes())
    scene.draw(m, wire);
}

void drawSlotAnchor(SlicerState &state, Scene &scene, Renderer &renderer) {

  if (!state.haveSlotAnchor)
    return;
  renderer.drawPoint(
      Vec3(static_cast<float>(state.slotAnchor.x),
           static_cast<float>(state.slotAnchor.y),
           static_cast<float>(state.slotAnchor.z)),
      Color(0.85f, 0.1f, 0.6f, 1.0f),
      (state.displayMode == 0 || state.slicerChoice == kSlicerNone) ? 20.0f
                                                                    : 12.0f);
}

void drawInputPreview(SlicerState &state, Scene &scene) {

  if (!state.inputLoaded)
    return;
  auto display = ghostMeshDisplay(state, scene);
  display.faceColor = Color(0.75f, 0.8f, 0.9f, 0.2f);
  display.edgeColor = Color(0.15f, 0.2f, 0.3f, 0.8f);
  display.edgeWidth = 1.5f;
  scene.draw(state.inputMesh, display);
  if (state.haveBracing)
    scene.draw(state.bracingGraph,
               Display::lines(Color(0.9f, 0.45f, 0.0f, 1.0f), 6.0f));
  if (state.haveTopBracing)
    scene.draw(state.topBracingGraph,
               Display::lines(Color(0.65f, 0.2f, 0.85f, 1.0f), 6.0f));
}

void drawBracingGraph(SlicerState &state, Scene &scene) {

  if (state.haveBracing)
    scene.draw(state.bracingGraph,
               Display::lines(Color(0.9f, 0.45f, 0.0f, 1.0f), 3.0f));
  if (state.haveTopBracing)
    scene.draw(state.topBracingGraph,
               Display::lines(Color(0.65f, 0.2f, 0.85f, 1.0f), 3.0f));
}

void drawGhostInputMesh(SlicerState &state, Scene &scene) {

  scene.draw(state.inputMesh, ghostMeshDisplay(state, scene));
}

void buildInputGroups(SlicerState &state, Scene &scene,
                      std::string &outSummary) {

  state.inputGroupMeshes.clear();
  state.inputGroupColors.clear();
  state.widthPalette.clear();
  zSpace::zFnMesh fn(state.inputMesh);
  zSpace::zPointArray positions;
  fn.getVertexPositions(positions);
  zSpace::zIntArray connects, counts;
  fn.getPolygonData(connects, counts);
  if (positions.empty() || counts.size() != state.faceTags.size())
    return;

  // Group key per face: -2 bottom, -1 top, n >= 0 side_<n>.
  constexpr int kBottomKey = -2, kTopKey = -1;
  zSpace::zIntArray faceOffset(counts.size(), 0);
  std::map<int, zSpace::zIntArray> groupFaces;
  int offset = 0;
  for (size_t f = 0; f < counts.size(); ++f) {
    faceOffset[f] = offset;
    offset += counts[f];
    int key = (f < state.faceWidthIds.size()) ? state.faceWidthIds[f] : 0;
    if (state.faceTags[f] == static_cast<int>(zSpace::VertexTag::Bottom))
      key = kBottomKey;
    else if (state.faceTags[f] == static_cast<int>(zSpace::VertexTag::Top))
      key = kTopKey;
    groupFaces[key].push_back(static_cast<int>(f));
  }

  // The width field palette: printed width of every side group (+ bracing).
  const auto printed = [&](int group) {
    return zSpace::zTsField::printedWidth(
        zSpace::zTsField::widthOfGroup(state.settings.BoundaryWidth, group),
        true, state.settings.DoubleBoundary, state.settings.OverlapWidth);
  };
  zSpace::zScalarArray sideValues;
  for (const auto &entry : groupFaces)
    if (entry.first >= 0)
      sideValues.push_back(printed(entry.first));
  state.widthPalette = sideValues;
  if (state.haveBracing || state.haveTopBracing)
    state.widthPalette.push_back(zSpace::zTsField::printedWidth(
        state.settings.BracingWidth, false, state.settings.DoubleBoundary,
        state.settings.OverlapWidth));
  zSpace::zColorArray sideColors;
  zSpace::zTsUtils::colorWidthField(sideValues, sideColors,
                                    &state.widthPalette);

  // One exploded mesh per group (std::map: bottom, top, then side_0,
  // side_1, ...), each created in place in the pre-sized array - a
  // zObjMesh is never moved after creation.
  state.inputGroupMeshes.assign(groupFaces.size(), zSpace::zObjMesh());
  size_t groupIndex = 0;
  size_t sideIndex = 0;
  std::ostringstream summary;
  for (const auto &entry : groupFaces) {
    std::vector<int> remap(positions.size(), -1);
    zSpace::zPointArray groupPositions;
    zSpace::zIntArray groupCounts, groupConnects;
    for (int f : entry.second) {
      groupCounts.push_back(counts[f]);
      for (int k = 0; k < counts[f]; ++k) {
        const int v = connects[faceOffset[f] + k];
        if (remap[v] < 0) {
          remap[v] = static_cast<int>(groupPositions.size());
          groupPositions.push_back(positions[v]);
        }
        groupConnects.push_back(remap[v]);
      }
    }
    zSpace::zFnMesh(state.inputGroupMeshes[groupIndex++])
        .create(groupPositions, groupCounts, groupConnects);

    Color color(1.0f, 1.0f, 1.0f, 1.0f);
    if (entry.first == kBottomKey) {
      color = Color(0.0f, 0.0f, 0.0f, 1.0f);
      summary << " bottom=" << entry.second.size();
    } else if (entry.first == kTopKey) {
      summary << " top=" << entry.second.size();
    } else {
      const zSpace::zColor &c = sideColors[sideIndex++];
      color = Color(c.r, c.g, c.b, 1.0f);
      summary << " side_" << entry.first << "=" << entry.second.size()
              << " (w=" << printed(entry.first) << ")";
    }
    state.inputGroupColors.push_back(color);
  }
  outSummary = summary.str();
}

void drawInputColored(SlicerState &state, Scene &scene) {

  zDisplayMeshSetting group;
  group.showVertices = false;
  group.showEdges = true;
  group.edgeColor = Color(0.35f, 0.35f, 0.35f, 1.0f);
  group.edgeWidth = 1.0f;
  group.showFaces = true;
  for (size_t g = 0;
       g < state.inputGroupMeshes.size() && g < state.inputGroupColors.size();
       ++g) {
    group.faceColor = state.inputGroupColors[g];
    scene.draw(state.inputGroupMeshes[g], group);
  }
}

void drawFailedTraces(SlicerState &state, Scene &scene, Renderer &renderer) {

  zSpace::zObjGraphArray &graphs = state.slicer->getTraceGraphs();
  const auto &valid = state.slicer->getVolumetricParameterizationValidity();
  const auto &vertices = state.slicer->getTetVolume().Vertices;
  const auto &markers = state.slicer->getTetVolume().vertextag;
  const Color color(0.95f, 0.15f, 0.1f, 1.0f);
  for (size_t i = 0;
       i < graphs.size() && i < valid.size() && i < vertices.size(); ++i) {
    if (valid[i] ||
        (i < markers.size() && markers[i] == zSpace::VertexTag::Bottom))
      continue;
    drawTrace(state, scene, renderer, graphs[i], vertices[i].Position, color);
  }
}

void drawTopSuccessTraces(SlicerState &state, Scene &scene,
                          Renderer &renderer) {

  zSpace::zObjGraphArray &graphs = state.slicer->getTraceGraphs();
  const auto &valid = state.slicer->getVolumetricParameterizationValidity();
  const auto &vertices = state.slicer->getTetVolume().Vertices;
  const Color color(0.1f, 0.7f, 0.2f, 1.0f);
  const auto &tags = state.slicer->getTetVolume().vertextag;
  for (size_t i = 0; i < tags.size(); ++i) {
    if (tags[i] != static_cast<int>(zSpace::VertexTag::Top))
      continue;
    if (i >= graphs.size() || i >= valid.size() || i >= vertices.size() ||
        !valid[i])
      continue;
    drawTrace(state, scene, renderer, graphs[i], vertices[i].Position, color);
  }
}

void drawTrace(SlicerState &state, Scene &scene, Renderer &renderer,
               zSpace::zObjGraph &graph, const zSpace::zPoint &start,
               const Color &color) {

  zSpace::zFnGraph fn(graph);
  zSpace::zPoint end = start;
  if (fn.numVertices() > 0) {
    scene.draw(graph, Display::lines(color, 2.0f));
    zSpace::zPointArray positions;
    fn.getVertexPositions(positions);
    end = positions.back();
  }
  renderer.drawPoint(Vec3(static_cast<float>(end.x), static_cast<float>(end.y),
                          static_cast<float>(end.z)),
                     color, 6.0f);
}

Color SlicerState::faceTagColor(int tag) {
    const auto c = alice2::slicing::slicerFaceTagColor(tag);
    return Color(c.r,c.g,c.b,c.a);
}
const zSpace::zTsField::FaceTagSource *SlicerState::faceTagSource(int layer) const {
    const std::vector<zSpace::zTsField::FaceTagSource> *sources=nullptr;
    if(this->slicerChoice==kSlicerTopology && this->topoSlicer)sources=&this->topoSlicer->getFaceTagSources();
    if(this->slicerChoice==kSlicerHarmonic && this->slicer)sources=&this->slicer->getFaceTagSources();
    return sources && layer>=0 && layer<int(sources->size())?&(*sources)[layer]:nullptr;
}
void SlicerState::drawFieldPrintPaths(Renderer& renderer)
{
    const Color innerColor(0.1f, 0.35f, 0.95f, 1.0f);
    const Color outerColor(1.0f, 0.4f, 0.75f, 1.0f);
    for (const auto& segments : this->fieldPathSegments) {
        for (const PathSegment& seg : segments) {
            renderer.drawLine(seg.a, seg.b, seg.faceTag ? faceTagColor(seg.faceTag) : seg.outer ? outerColor : innerColor, 4.0f);
        }
    }
    for (const auto& markers : this->processedMarkers) drawProcessedPathMarkers(markers);
}

// Draw cached final targets in batches. LEQUAL keeps them visible on their
// own path lines while retaining occlusion by nearer geometry.
void SlicerState::drawProcessedPathMarkers(const alice2::slicing::PrintPathMarkers& markers)
{
    glPushAttrib(GL_CURRENT_BIT | GL_POINT_BIT | GL_DEPTH_BUFFER_BIT);
    glDepthFunc(GL_LEQUAL);
    glPointSize(5.0f);
    glColor4f(0.0f, 0.0f, 0.0f, 1.0f);
    glBegin(GL_POINTS);
    for (const auto& p : markers.Targets) glVertex3f(p.x, p.y, p.z);
    glEnd();
    glPointSize(9.0f);
    glColor4f(1.0f, 0.85f, 0.0f, 1.0f);
    glBegin(GL_POINTS);
    for (const auto& p : markers.Features) glVertex3f(p.x, p.y, p.z);
    glEnd();
    glPopAttrib();
}

// Both slicers: every layer has its own fields on one shared grid (the
// harmonic layers' in their unrolled charts) - shows layer 0.
void SlicerState::drawHarmonicFieldMinimap(Renderer& renderer)
{
    if (!this->slicer) return;
    const auto& pathFields = this->slicer->getPathFields();
    const auto& widthFields = this->slicer->getWidthFields();
    if (pathFields.empty() || widthFields.empty()) return;
    const int section=this->slicer->getPrintSectionOffset();
    if(section<int(pathFields.size())&&section<int(widthFields.size()))
        drawFieldMinimap(renderer, this->slicer->getScalarField(), pathFields[section], widthFields[section], "TCP path (layer 0)",nullptr,true,section);
}

void SlicerState::drawTopologyFieldMinimap(Renderer& renderer)
{
    if (!this->topoSlicer) return;
    const auto& pathFields = this->topoSlicer->getPathFields();
    const auto& widthFields = this->topoSlicer->getWidthFields();
    if (pathFields.empty() || widthFields.empty()) return;
    const int section=this->topoSlicer->getPrintSectionOffset();
    if(section<int(pathFields.size())&&section<int(widthFields.size()))
        drawFieldMinimap(renderer, this->topoSlicer->getScalarField(), pathFields[section], widthFields[section], "TCP path (layer 0)",nullptr,true,section);
}

// Raw and sampled inspectors share the selected layer (up/down arrows).
bool SlicerState::isLayerInspectorMode() const
{
    return (this->slicerChoice == kSlicerHarmonic && this->slicer && this->displayMode >= kHarmonicModeCount - 3) ||
           (this->slicerChoice == kSlicerTopology && this->topoSlicer && this->displayMode >= kTopologyModeCount - 3);
}

zSpace::zSlicer* SlicerState::activeSlicer() const
{
    if (this->slicerChoice == kSlicerHarmonic) return this->slicer.get();
    if (this->slicerChoice == kSlicerTopology) return this->topoSlicer.get();
    return nullptr;
}

int SlicerState::printSectionOffset() const
{
    if(this->slicerChoice==kSlicerHarmonic&&this->slicer)return this->slicer->getPrintSectionOffset();
    if(this->slicerChoice==kSlicerTopology&&this->topoSlicer)return this->topoSlicer->getPrintSectionOffset();
    return 0;
}

// Layers the inspector steps through: the slicer's field layers (the
// print paths may be partial if extraction or mapping fails).
int SlicerState::inspectorLayerCount() const
{
    if(this->displayMode==displayModeCount(this->slicerChoice)-1 && activeSlicer())
        return static_cast<int>(activeSlicer()->getPrintPaths3D().size());
    if (this->slicerChoice == kSlicerHarmonic && this->slicer) return (std::max)(0,static_cast<int>(this->slicer->getPathFields().size())-printSectionOffset());
    if (this->slicerChoice == kSlicerTopology && this->topoSlicer) return (std::max)(0,static_cast<int>(this->topoSlicer->getPathFields().size())-printSectionOffset());
    return 0;
}

// One layer (up / down arrow): its 3D print paths in the view (inner
// blue, outer pink; start vertex green, open ends red, branch vertices
// orange) and its field in the HUD with the layer's 2D print paths on
// top. The slicer status line says where post-processing stopped.
// Extract only the selected layer from the final fields/sections. This
// cache does not mutate the slicer's processed paths or add work to slicing.
// It also stays correct if a surface optimizer rebuilds fields in postprocess.
void SlicerState::cacheRawContourLayer(int layer)
{
    if (layer < 0 || layer >= static_cast<int>(this->rawContourReady.size()) || this->rawContourReady[layer]) return;
    this->rawContourReady[layer] = 1;
    const int section=layer+printSectionOffset();
    const auto extract = [&](auto& op, const zSpace::zFloatArray* heights) {
        const auto& fields = op.getPathFields(); const auto& widths = op.getWidthFields(); const auto& tracks = op.getTrackFields();
        const auto& charts = op.getIsoMeshes2D(); const auto& sections = op.getIsoMeshes();
        if (static_cast<size_t>(section) >= fields.size() || widths.size() != fields.size() || tracks.size() != fields.size()
            || static_cast<size_t>(section) >= charts.size() || static_cast<size_t>(section) >= sections.size()) return false;
        std::vector<std::string> messages;
        if (!zSpace::zTsField::extractPrintPaths(op.getScalarField(), fields[section], widths[section], tracks[section], this->rawContours2D[layer], layer, &messages)) return false;
        return zSpace::zTsField::mapPrintPaths(this->rawContours2D[layer], const_cast<zSpace::zObjMesh&>(charts[section]),
            const_cast<zSpace::zObjMesh&>(sections[section]), heights, this->rawContours3D[layer], layer);
    };
    bool ok = false;
    if (this->slicerChoice == kSlicerHarmonic && this->slicer && static_cast<size_t>(section) < this->slicer->getVertexLayerHeights().size())
        ok = extract(*this->slicer, &this->slicer->getVertexLayerHeights()[section]);
    else if (this->slicerChoice == kSlicerTopology && this->topoSlicer) ok = extract(*this->topoSlicer, &this->topoSlicer->getVertexLayerHeights());
    if (!ok) {this->rawContours2D[layer].clear();this->rawContours3D[layer].clear();std::cerr << "Raw contour extraction failed on layer " << layer << std::endl;return;}
    for (const auto& path : this->rawContours3D[layer])
        this->rawInspector3D[layer].push_back(alice2::slicing::inspectorPathSnapshot(path, this->printSettings.FeatureAngleTol));
    for (const auto& path : this->rawContours2D[layer])
        this->rawInspector2D[layer].push_back(alice2::slicing::inspectorPathSnapshot(path, this->printSettings.FeatureAngleTol));
    size_t vertices = 0; for (const auto& path : this->rawContours2D[layer])
        vertices += zSpace::zFnGraph(const_cast<zSpace::zObjGraph&>(path.graph)).numVertices();
    std::cout << "[RawContourDisplay] layer=" << layer << " original vertices=" << vertices << std::endl;
}

void SlicerState::drawLayerInspector(Renderer& renderer, bool raw, bool faceTags)
{
    zSpace::zSlicer* slicer = activeSlicer();
    const int count = inspectorLayerCount();
    if (!slicer || count == 0) return;
    this->inspectLayer = (std::max)(0, (std::min)(count - 1, this->inspectLayer));
    const int l = this->inspectLayer;
    if (raw) cacheRawContourLayer(l);

    const auto& layers3D = raw ? this->rawInspector3D : this->processedInspector3D;
    const auto& layers2D = raw ? this->rawInspector2D : this->processedInspector2D;
    const Color innerColor(0.1f, 0.35f, 0.95f, 1.0f);
    const Color outerColor(1.0f, 0.4f, 0.75f, 1.0f);
    const auto toVec3 = [](const zSpace::zPoint& p) {
        return Vec3(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
    };
    std::ostringstream info;
    info << (raw ? "Raw contour layer " : "Sampled path layer ") << l << " / " << (count - 1)
         << " (up/down arrow)" << (raw ? " | before sampling" : faceTags ? " | FaceTag colours" : " | targets: black | wall and brace junctions: yellow");
    if (l < static_cast<int>(layers3D.size())) {
        info << " | paths: " << layers3D[l].size();
        for (size_t k = 0; k < layers3D[l].size(); ++k) {
            const InspectorPath& path = layers3D[l][k];
            const auto& positions = path.Points;
            const auto& edges = path.EdgeConnects;
            if (positions.empty()) continue;
            for (size_t e = 0; e + 1 < edges.size(); e += 2) {
                const int a = edges[e], b = edges[e + 1];
                const bool outer = static_cast<size_t>(a) < path.TrackIds.size() &&
                                   static_cast<size_t>(b) < path.TrackIds.size() &&
                                   0.5f * (path.TrackIds[a] + path.TrackIds[b]) >= 0.5f;
                renderer.drawLine(toVec3(positions[a]), toVec3(positions[b]), (e/2 < path.EdgeFaceTags.size() && path.EdgeFaceTags[e/2] ? faceTagColor(path.EdgeFaceTags[e/2]) : faceTags ? faceTagColor(0) : outer ? outerColor : innerColor), faceTags ? 2.0f : 4.0f);
            }
            if(faceTags) {
                GLint depthFunction;glGetIntegerv(GL_DEPTH_FUNC,&depthFunction);glDepthFunc(GL_LEQUAL);
                for(size_t v=0;v<positions.size();++v)
                    renderer.drawPoint(toVec3(positions[v]),faceTagColor(v<path.FaceTags.size()?path.FaceTags[v]:0),8.f);
                glDepthFunc(depthFunction);
            }
            if (raw || faceTags) for (size_t v = 0; v < positions.size(); ++v) {
                if (path.Degree[v] == 1) {
                    renderer.drawPoint(toVec3(positions[v]), Color(0.95f, 0.1f, 0.1f, 1.0f), 10.0f);
                } else if (path.Degree[v] > 2) {
                    renderer.drawPoint(toVec3(positions[v]), Color(1.0f, 0.55f, 0.0f, 1.0f), 10.0f);
                }
            }
            if (raw || faceTags) renderer.drawPoint(toVec3(positions[0]), Color(0.1f, 0.75f, 0.2f, 1.0f), 12.0f);
            if (k == 0)
                info << " | first path: " << positions.size() << " vertices, " << edges.size() / 2 << " edges, "
                     << path.OpenEnds << " open ends, " << path.Branches << " branch vertices";
        }
    } else {
        info << " | no print paths on this layer";
    }
    if (!raw && !faceTags && static_cast<size_t>(l) < this->processedMarkers.size())
        drawProcessedPathMarkers(this->processedMarkers[l]);

    const InspectorPaths* paths2D =
        (l < static_cast<int>(layers2D.size())) ? &layers2D[l] : nullptr;
    const std::string label = std::string(raw ? "Raw contour (layer " : "Sampled path (layer ") + std::to_string(l) + ")";
    const int section=l+printSectionOffset();
    if (this->slicerChoice == kSlicerHarmonic && this->slicer) {
        const auto& pathFields = this->slicer->getPathFields();
        const auto& widthFields = this->slicer->getWidthFields();
        if (section < static_cast<int>(pathFields.size()) && section < static_cast<int>(widthFields.size()))
            drawFieldMinimap(renderer, this->slicer->getScalarField(), pathFields[section], widthFields[section], label.c_str(), paths2D, !raw && !faceTags, section);
    } else if (this->slicerChoice == kSlicerTopology && this->topoSlicer) {
        const auto& pathFields = this->topoSlicer->getPathFields();
        const auto& widthFields = this->topoSlicer->getWidthFields();
        if (section < static_cast<int>(pathFields.size()) && section < static_cast<int>(widthFields.size()))
            drawFieldMinimap(renderer, this->topoSlicer->getScalarField(), pathFields[section], widthFields[section], label.c_str(),
                             paths2D, !raw && !faceTags, section);
    }

    renderer.setColor(Color(0.08f, 0.09f, 0.12f, 1.0f));
    renderer.drawString(info.str(), 10, 68);
    renderer.drawString("Slicer status: " + slicer->getStatus(), 10, 86);
    if(faceTags) {
        std::map<int,int> counts,pieces;
        if(l<int(layers2D.size()))for(const auto &path:layers2D[l]) {
            for(const auto& entry:path.FaceTagPointCounts)counts[entry.first]+=entry.second;
            for(const auto& entry:path.FaceTagPieceCounts)pieces[entry.first]+=entry.second;
        }
        std::ostringstream row;row<<"2D sampling: "<<this->printSettings.ResampleLength<<" mm | endpoint-inclusive totals:";
        for(auto entry:counts)row<<" tag "<<entry.first<<" = "<<entry.second<<" ("<<pieces[entry.first]<<" pieces)";
        if(counts.empty())row<<" load an input with separated side tags >= 3";
        renderer.drawString(row.str(),10,106);
        int x=10;for(const auto& item:counts){const int tag=item.first;renderer.setColor(faceTagColor(tag));renderer.drawString("FaceTag "+std::to_string(tag),float(x),126);x+=130;}
        renderer.setColor(faceTagColor(0));renderer.drawString("0 = unassigned",float(x),126);
    }
}

// Two colored-quad minimaps stacked top-over-bottom in the top-right
// corner: a path field above its width field, each tinted per-vertex via
// zTsUtils' colorPathField()/colorWidthField() and drawn as a flat quad
// mosaic in screen space - same raw-GL technique as
// drawUVGradientLegend(), over the field's own quad grid (both slicers
// build it with triMesh=false). Each panel keeps the grid's real aspect
// ratio: its longer side is kPanelSize. paths2D (optional) are drawn on
// both panels in the field's own coordinates (inner blue, outer pink,
// start vertex green).
void SlicerState::drawFieldMinimap(Renderer& renderer, const zSpace::zObjMeshScalarField& field,
                      const zSpace::zScalarArray& pathValues, const zSpace::zScalarArray& widthValues,
                      const char* pathLabel, const InspectorPaths* paths2D,
                      bool showFeatures, int layer)
{
    if (pathValues.empty() || widthValues.empty()) return;
    const auto& cached = this->fieldPreview.layer(layer, field, pathValues, widthValues,
        this->widthPalette, faceTagSource(layer));
    const auto& grid = this->fieldPreview.grid();
    const auto& minBB = grid.Min;
    const auto& maxBB = grid.Max;
    const double rangeX = (maxBB.x - minBB.x > 1e-9) ? (maxBB.x - minBB.x) : 1.0;
    const double rangeY = (maxBB.y - minBB.y > 1e-9) ? (maxBB.y - minBB.y) : 1.0;

    GLint viewport[4];
    glGetIntegerv(GL_VIEWPORT, viewport);
    const bool haveTags = cached.Tags.Id != 0;
    const int panelCount=haveTags?3:2;
    const float maxPanelHeight=(viewport[3]-200.f-panelCount*24.f)/panelCount;
    const float kPanelSize=(std::min)(440.f,(std::max)(80.f,maxPanelHeight*float((std::max)(rangeX,rangeY)/rangeY)));
    constexpr float kMargin = 100.0f; // all HUDs use a 100px margin from the window edge
    constexpr float kGap = 24.0f; // leaves room for the path label between the two panels
    // Same scale on both axes, so the field shows at its real proportions.
    const float scale = kPanelSize / static_cast<float>((std::max)(rangeX, rangeY));
    const float panelW = static_cast<float>(rangeX) * scale;
    const float panelH = static_cast<float>(rangeY) * scale;
    const float right = static_cast<float>(viewport[2]) - kMargin;
    const float left = right - panelW;
    const float pathTop = kMargin;
    const float pathBottom = pathTop + panelH;
    const float widthTop = pathBottom + kGap;
    const float widthBottom = widthTop + panelH;

    const GLboolean depthEnabled=glIsEnabled(GL_DEPTH_TEST);
    glDisable(GL_DEPTH_TEST); // HUD quads, path lines and target dots share screen depth.

    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0, viewport[2], viewport[3], 0, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();

    const auto drawPanel = [&](float top, float bottom, const alice2::slicing::FieldPreviewTexture& texture) {
        if (!texture.Id) return;
        const auto toScreen = [&](const zSpace::zPoint& p) {
            const float sx = left + static_cast<float>((p.x - minBB.x) / rangeX) * (right - left);
            const float sy = bottom - static_cast<float>((p.y - minBB.y) / rangeY) * (bottom - top);
            return std::make_pair(sx, sy);
        };

        // Vertex colours use linear texture filtering; category texels use
        // nearest filtering and the original cell's lower-left label.
        const float u0 = texture.Categorical ? 0.f : .5f/texture.Width;
        const float v0 = texture.Categorical ? 0.f : .5f/texture.Height;
        const float u1 = texture.Categorical ? 1.f : 1.f-u0;
        const float v1 = texture.Categorical ? 1.f : 1.f-v0;
        GLint activeTexture = 0; glGetIntegerv(GL_ACTIVE_TEXTURE, &activeTexture);
        glPushAttrib(GL_TEXTURE_BIT | GL_ENABLE_BIT | GL_CURRENT_BIT);
        glActiveTexture(GL_TEXTURE0);
        glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, texture.Id);
        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
        glBegin(GL_QUADS);
        glTexCoord2f(u0,v0); glVertex2f(left,bottom);
        glTexCoord2f(u1,v0); glVertex2f(right,bottom);
        glTexCoord2f(u1,v1); glVertex2f(right,top);
        glTexCoord2f(u0,v1); glVertex2f(left,top);
        glEnd(); glPopAttrib(); glActiveTexture(activeTexture);

        if (paths2D) {
            glLineWidth(2.0f);
            for (const InspectorPath& path : *paths2D) {
                const auto& pathPoints = path.Points;
                const auto& pathEdges = path.EdgeConnects;
                glBegin(GL_LINES);
                for (size_t e = 0; e + 1 < pathEdges.size(); e += 2) {
                    const int a = pathEdges[e], b = pathEdges[e + 1];
                    const bool outer = static_cast<size_t>(a) < path.TrackIds.size() &&
                                       static_cast<size_t>(b) < path.TrackIds.size() &&
                                       0.5f * (path.TrackIds[a] + path.TrackIds[b]) >= 0.5f;
                    if(e/2<path.EdgeFaceTags.size() && path.EdgeFaceTags[e/2]) {const auto c=faceTagColor(path.EdgeFaceTags[e/2]);glColor4f(c.r,c.g,c.b,1.f);}
                    else if (outer) glColor4f(1.0f, 0.4f, 0.75f, 1.0f);
                    else glColor4f(0.1f, 0.35f, 0.95f, 1.0f);
                    const auto pa = toScreen(pathPoints[a]);
                    const auto pb = toScreen(pathPoints[b]);
                    glVertex2f(pa.first, pa.second);
                    glVertex2f(pb.first, pb.second);
                }
                glEnd();
                if(!showFeatures && !path.FaceTags.empty()) {
                    glPointSize(4.f);glBegin(GL_POINTS);
                    for(size_t v=0;v<pathPoints.size();++v) {
                        const auto c=faceTagColor(path.FaceTags[v]);glColor4f(c.r,c.g,c.b,1.f);
                        const auto point=toScreen(pathPoints[v]);glVertex2f(point.first,point.second);
                    }
                    glEnd();glPointSize(1.f);
                }
                const zSpace::zIntArray emptyFeatures;
                const auto& junctions = showFeatures ? path.FeatureIds : emptyFeatures;
                if (showFeatures) {
                    glPointSize(4.0f);
                    glColor4f(0.0f, 0.0f, 0.0f, 1.0f);
                    glBegin(GL_POINTS);
                    for (const auto& p : pathPoints) {
                        const auto point = toScreen(p); glVertex2f(point.first, point.second);
                    }
                    glEnd();
                }
                glPointSize(7.0f);
                glColor4f(1.0f, 0.85f, 0.0f, 1.0f);
                glBegin(GL_POINTS);
                for (int id : junctions) {
                    if (id < 0 || static_cast<size_t>(id) >= pathPoints.size()) continue;
                    const auto point = toScreen(pathPoints[id]);
                    glVertex2f(point.first, point.second);
                }
                glEnd();
                glPointSize(1.0f);
                if (!showFeatures && !pathPoints.empty()) { // diagnostic start vertex
                    const auto p0 = toScreen(pathPoints[0]);
                    glPointSize(8.0f);
                    glColor4f(0.1f, 0.75f, 0.2f, 1.0f);
                    glBegin(GL_POINTS);
                    glVertex2f(p0.first, p0.second);
                    glEnd();
                    glPointSize(1.0f);
                }
            }
            glLineWidth(1.0f);
        }

        glColor4f(0.1f, 0.1f, 0.1f, 1.0f);
        glBegin(GL_LINE_LOOP);
        glVertex2f(left, bottom);
        glVertex2f(right, bottom);
        glVertex2f(right, top);
        glVertex2f(left, top);
        glEnd();
    };

    drawPanel(pathTop, pathBottom, cached.Path);
    drawPanel(widthTop, widthBottom, cached.Width);
    const float tagTop=widthBottom+kGap,tagBottom=tagTop+panelH;
    if(haveTags)drawPanel(tagTop,tagBottom,cached.Tags);

    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);

    if(depthEnabled)glEnable(GL_DEPTH_TEST);
    renderer.setColor(Color(0.05f, 0.05f, 0.05f, 1.0f));
    renderer.drawString(pathLabel, left, pathBottom + 16.0f);
    renderer.drawString("Width", left, widthBottom + 16.0f);
    if(haveTags)renderer.drawString("FaceTag: wall colours by ID | orange: brace | grey: unassigned",left,tagBottom+16.f);
}

void drawTetWireframe(SlicerState &state, Scene &scene) {

  const zDisplayGraphSetting tetLines =
      Display::lines(Color(0.15f, 0.35f, 0.85f, 1.0f), 1.0f);
  scene.draw(state.tetWireGraph, tetLines);
}

void drawHarmonicIsoUV(SlicerState &state, Scene &scene) {

  zDisplayMeshSetting uvCheck;
  uvCheck.showVertices = false;
  uvCheck.showEdges = false;
  uvCheck.showFaces = true;
  uvCheck.useMeshColors = true;
  for (zSpace::zObjMesh &m : state.slicer->getIsoMeshes())
    scene.draw(m, uvCheck);
}

void rebuildTetWireGraph(SlicerState &state, Scene &scene) {

  zSpace::zFnGraph clearFn(state.tetWireGraph);
  clearFn.clear();

  const zSpace::zTetrahedron &tet = state.slicer->getTetVolume();
  if (tet.Volumes.empty())
    return;

  static constexpr int tetEdges[6][2] = {{0, 1}, {0, 2}, {0, 3},
                                         {1, 2}, {1, 3}, {2, 3}};
  std::set<std::pair<int, int>> uniqueEdges;
  for (const auto &volume : tet.Volumes) {
    const auto &t = volume.VertexIds;
    for (const auto &e : tetEdges) {
      const int a = t[e[0]];
      const int b = t[e[1]];
      uniqueEdges.insert(a < b ? std::make_pair(a, b) : std::make_pair(b, a));
    }
  }

  zSpace::zIntArray edgeConnects;
  edgeConnects.reserve(uniqueEdges.size() * 2);
  for (const auto &e : uniqueEdges) {
    edgeConnects.push_back(e.first);
    edgeConnects.push_back(e.second);
  }

  zSpace::zPointArray positions;
  positions.reserve(tet.Vertices.size());
  for (const auto &vertex : tet.Vertices)
    positions.push_back(vertex.Position);
  zSpace::zFnGraph fn(state.tetWireGraph);
  fn.create(positions, edgeConnects);
}

void colorHarmonicIsoByUV(SlicerState &state, Scene &scene) {

  const std::vector<zSpace::zPointArray> &uvBySlice =
      state.slicer->getIsoMeshUV();
  zSpace::zObjMeshArray &meshes = state.slicer->getIsoMeshes();
  if (uvBySlice.empty() || meshes.empty())
    return;

  for (size_t k = 0; k < meshes.size() && k < uvBySlice.size(); ++k) {
    const zSpace::zPointArray &uv = uvBySlice[k];
    if (uv.empty())
      continue;

    zSpace::zColorArray colors;
    colors.reserve(uv.size());
    for (const zSpace::zPoint &p : uv) {
      colors.emplace_back(p.x, p.y, 1.0f - p.x * p.y, 1.0f);
    }

    zSpace::zFnMesh fn(meshes[k]);
    if (fn.numVertices() == static_cast<int>(colors.size()))
      fn.setVertexColors(colors, false);
  }
}

void drawUVGradientLegend(SlicerState &state, Scene &scene,
                          Renderer &renderer) {

  GLint viewport[4];
  glGetIntegerv(GL_VIEWPORT, viewport);

  constexpr float kSize = 200.0f; // 2x the original 100
  constexpr float kMargin =
      100.0f; // all HUDs use a 100px margin from the window edge
  const float left = static_cast<float>(viewport[2]) - kMargin - kSize;
  const float right = static_cast<float>(viewport[2]) - kMargin;
  const float top = kMargin; // smaller screen Y = top of screen
  const float bottom = kMargin + kSize;

  const auto uvColor = [](float u, float v) {
    return Color(u, v, 1.0f - u * v, 1.0f);
  };
  const Color colorU0V0 = uvColor(0.0f, 0.0f);
  const Color colorU1V0 = uvColor(1.0f, 0.0f);
  const Color colorU1V1 = uvColor(1.0f, 1.0f);
  const Color colorU0V1 = uvColor(0.0f, 1.0f);

  glMatrixMode(GL_PROJECTION);
  glPushMatrix();
  glLoadIdentity();
  glOrtho(0, viewport[2], viewport[3], 0, -1, 1);
  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  glLoadIdentity();

  glBegin(GL_QUADS);
  glColor4f(colorU0V0.r, colorU0V0.g, colorU0V0.b, colorU0V0.a);
  glVertex2f(left, bottom); // (0,0)
  glColor4f(colorU1V0.r, colorU1V0.g, colorU1V0.b, colorU1V0.a);
  glVertex2f(right, bottom); // (1,0)
  glColor4f(colorU1V1.r, colorU1V1.g, colorU1V1.b, colorU1V1.a);
  glVertex2f(right, top); // (1,1)
  glColor4f(colorU0V1.r, colorU0V1.g, colorU0V1.b, colorU0V1.a);
  glVertex2f(left, top); // (0,1)
  glEnd();

  glColor4f(0.1f, 0.1f, 0.1f, 1.0f);
  glBegin(GL_LINE_LOOP);
  glVertex2f(left, bottom);
  glVertex2f(right, bottom);
  glVertex2f(right, top);
  glVertex2f(left, top);
  glEnd();

  glPopMatrix();
  glMatrixMode(GL_PROJECTION);
  glPopMatrix();
  glMatrixMode(GL_MODELVIEW);

  renderer.setColor(Color(0.05f, 0.05f, 0.05f, 1.0f));
  renderer.drawString("(0,0)", left, bottom + 16.0f);
  renderer.drawString("(1,1)", right - 34.0f, top - 16.0f);
}
} // namespace alice2::slicer
