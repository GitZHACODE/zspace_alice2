// Offline fabrication-shape evidence. Uses the production profile loft builder;
// deliberately outside every production-pipeline timing measurement.
#include <zspace/slicing.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <fstream>
#include <iostream>

using namespace zSpace;
using J = nlohmann::json;

int main(int argc, char** argv) {
  try {
    if (argc != 4)
      throw std::runtime_error("saved-paths.json original-input.usda printmesh.json");
    J data; std::ifstream(argv[1]) >> data;
    PrintPathArray layers;
    J ringSites = J::array();
    for (const auto& layer : data.at("paths3D")) {
      std::vector<PrintPath> paths;
      for (const auto& source : layer) {
        PrintPath path;
        zPointArray points;
        zIntArray edges = source.at("edges").get<zIntArray>();
        for (const auto& p : source.at("positions"))
          points.emplace_back(p[0].get<double>(), p[1].get<double>(), p[2].get<double>());
        zFnGraph(path.graph).create(points, edges);
        for (const auto& n : source.at("normals"))
          path.normals.emplace_back(n[0].get<double>(), n[1].get<double>(), n[2].get<double>());
        path.widths = source.at("widths").get<decltype(path.widths)>();
        path.heights = source.at("heights").get<decltype(path.heights)>();
        std::vector<zTsUtils::GraphPolyline> curves;
        if (!zTsUtils::graphPolylines(path.graph, curves))
          throw std::runtime_error("Cannot order saved fabrication graph.");
        for (const auto& curve : curves) for (int id : curve.Vertices)
          ringSites.push_back({layers.size(), paths.size(), id});
        paths.push_back(std::move(path));
      }
      layers.push_back(std::move(paths));
    }
    zTsIO::SlicerUSDInput input;
    std::string error;
    if (!zTsIO::readSlicerInputUSD(argv[2], input, &error))
      throw std::runtime_error(error);
    zObjMesh mesh;
    const auto start = std::chrono::steady_clock::now();
    if (!zTsUtils::buildPrintMesh(layers, mesh, &error))
      throw std::runtime_error(error);
    const double buildMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-start).count();
    zPointArray points;
    zIntArray connects, counts;
    zFnMesh fn(mesh);
    fn.getVertexPositions(points);
    fn.getPolygonData(connects, counts);
    J positions = J::array();
    for (const auto& p : points) positions.push_back({p.x, p.y, p.z});
    J result = {{"method", "Production zTsUtils::buildPrintMesh, TCP-top rectangular loft"},
      {"profileSides", 4}, {"units", "mm"}, {"ringSites", ringSites},
      {"sourcePaths", argv[1]}, {"inputUsd", argv[2]}, {"diagnosticBuildMs", buildMs},
      {"positions", positions}, {"connects", connects}, {"counts", counts},
      {"inputSourceMesh", data.at("inputSourceMesh")}, {"inputSourceFaceTags", input.FaceTags}};
    std::ofstream(argv[3]) << result.dump();
    std::cout << "Native print mesh: vertices=" << points.size() << " faces=" << counts.size()
      << " buildMs=" << buildMs << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
