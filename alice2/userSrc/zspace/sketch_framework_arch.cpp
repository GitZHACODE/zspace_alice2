#include "framework/FrameworkPrintabilityReport.h"
#include <alice2.h>
#include <sketches/SketchRegistry.h>
#include <zspace/interface.h>
#include <zspace/zToolsets/fabrication/zTsFrameworkArch.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>

namespace {
using namespace zSpace::framework;

Graph loadGraph() {
    if (const char* path = std::getenv("ALICE2_FRAMEWORK_GRAPH"); path && *path) {
        std::ifstream input(path);
        if (!input) {
            throw std::runtime_error(std::string("Cannot open graph: ") + path);
        }
        return readGraph(input);
    }

    // Input snapshot supplied with the framework sketch.
    std::istringstream input(R"GRAPH(16 14
-2.0 -2.5 0.0
-2.0 -2.5 2.5082850456237793
2.0 -2.5 0.0
2.0 -2.5 2.5082850456237793
-0.651565670967102 -2.5 2.7017316818237305
0.651565670967102 -2.5 2.7017316818237305
-2.0 2.5 0.0
-2.0 2.5 2.5082850456237793
0.0 2.5 0.0
0.0 2.5 2.5082850456237793
2.0 2.5 0.0
2.0 2.5 2.5082850456237793
-1.3457863330841064 2.5 2.7017316818237305
-0.651565670967102 2.5 2.7017316818237305
0.651565670967102 2.5 2.7017316818237305
1.3457863330841064 2.5 2.7017316818237305
0 1 1
2 3 1
1 4 2
4 5 2
5 3 2
6 7 1
8 9 1
10 11 1
7 12 2
12 13 2
13 9 2
9 14 2
14 15 2
15 11 2
)GRAPH");
    return readGraph(input);
}

struct DoubleParameter {
    const char* name;
    double Parameters::* field;
    float low, high, step;
    int page;
};

constexpr std::array<DoubleParameter, 25> doubleParameters{{
    {"max_height", &Parameters::max_height, .01f, 20, .01f, 0},
    {"arch_rise", &Parameters::arch_rise, -10, 20, .01f, 0},
    {"arch_tangent_scale", &Parameters::arch_tangent_scale, .01f, 5, .01f, 0},
    {"column_arch_angle", &Parameters::column_arch_angle, 0, 90, .1f, 0},
    {"end_column_bevel_angle", &Parameters::end_column_bevel_angle, 0, 90, .1f, 0},
    {"column_ridge_offset", &Parameters::column_ridge_offset, -5, 5, .01f, 0},
    {"arch_offset", &Parameters::arch_offset, -5, 5, .01f, 0},
    {"arch_ext", &Parameters::arch_ext, -5, 5, .01f, 0},
    {"bevel_bottom_width", &Parameters::bevel_bottom_width, -5, 5, .01f, 1},
    {"bevel_top_width", &Parameters::bevel_top_width, -5, 5, .01f, 1},
    {"bevel_crease", &Parameters::bevel_crease, 0, 1, .01f, 1},
    {"arch_crease_offset", &Parameters::arch_crease_offset, -5, 5, .01f, 1},
    {"arch_crease_rise", &Parameters::arch_crease_rise, -10, 20, .01f, 1},
    {"arch_crease_ext", &Parameters::arch_crease_ext, -5, 5, .01f, 1},
    {"arch_crease_strength", &Parameters::arch_crease_strength, 0, 1, .01f, 1},
    {"inner_bevel_width", &Parameters::inner_bevel_width, -5, 5, .01f, 1},
    {"inner_bevel_extrusion", &Parameters::inner_bevel_extrusion, -5, 5, .01f, 1},
    {"inner_bevel_crown_height", &Parameters::inner_bevel_crown_height, -10, 20, .01f, 1},
    {"cantilever_length", &Parameters::cantilever_length, .01f, 10, .01f, 2},
    {"cantilever_center_height", &Parameters::cantilever_center_height, -10, 20, .01f, 2},
    {"cantilever_arch_height", &Parameters::cantilever_arch_height, -10, 20, .01f, 2},
    {"slab_width", &Parameters::slab_width, -5, 10, .01f, 2},
    {"slab_edge_offset", &Parameters::slab_edge_offset, -5, 5, .01f, 2},
    {"beam_thickness", &Parameters::beam_thickness, -5, 5, .01f, 2},
    {"beam_height", &Parameters::beam_height, -5, 5, .01f, 2},
}};

struct CountParameter {
    const char* name;
    int Parameters::* field;
    float low, high, step;
    int page;
};

constexpr std::array<CountParameter, 5> countParameters{{
    {"arch_segments", &Parameters::arch_segments, 3, 31, 2, 0},
    {"column_segments", &Parameters::column_segments, 1, 30, 1, 0},
    {"subdivision_count", &Parameters::subdivision_count, 0, 12, 1, 0},
    {"slab_segments", &Parameters::slab_segments, 3, 31, 2, 2},
    {"slab_count", &Parameters::slab_count, 1, 30, 1, 2},
}};

zSpace::zColor groupColor(int group) {
    double hue = group * .6180339887498949;
    hue = (hue - std::floor(hue)) * 6;
    int sector = int(hue);
    float fraction = float(hue - sector);
    float saturation = .60f + .12f * (group % 3);
    float value = .75f + .10f * ((group / 3) % 3);
    float a = value * (1 - saturation);
    float b = value * (1 - fraction * saturation);
    float c = value * (1 - (1 - fraction) * saturation);
    const std::array<std::array<float, 3>, 6> rgb{{
        {value, c, a},
        {b, value, a},
        {a, value, c},
        {a, b, value},
        {c, a, value},
        {value, a, b},
    }};
    const auto& color = rgb[sector % 6];
    return {color[0], color[1], color[2], 1};
}

class FrameworkDisplay final : public alice2::SceneObject {
  public:
    FrameworkDisplay(alice2::Scene& scene, const std::string& name, const MeshData& data, bool white)
        : SceneObject(name), m_scene(scene), m_mesh(std::make_unique<zSpace::zObjectMesh>()) {
        zSpace::zPointArray positions;
        zSpace::zIntArray counts, connects;
        zSpace::zColorArray colors;
        for (const auto& p : data.points) {
            positions.emplace_back(float(p.x()), float(p.y()), float(p.z()));
        }
        for (const auto& face : data.faces) {
            counts.push_back(int(face.size()));
            connects.insert(connects.end(), face.begin(), face.end());
        }
        for (int group : data.groups) {
            colors.push_back(white ? zSpace::zColor(1, 1, 1, 1) : groupColor(group));
        }
        zSpace::zFnMesh mesh(*m_mesh);
        mesh.create(positions, counts, connects);
        mesh.setFaceColors(colors, true);
        updateBounds(positions);
    }

    FrameworkDisplay(alice2::Scene& scene, const std::vector<FeaturePolyline>& lines)
        : SceneObject("feature curve"), m_scene(scene) {
        std::vector<alice2::Vec3> positions;
        for (const auto& line : lines) {
            auto& segments = m_featureSegments[static_cast<size_t>(line.kind)];
            const size_t first = positions.size();
            for (const auto& point : line.points) {
                positions.emplace_back(float(point.x()), float(point.y()), float(point.z()));
            }
            for (size_t i = first + 1; i < positions.size(); ++i) {
                segments.push_back(positions[i - 1]);
                segments.push_back(positions[i]);
            }
        }
        updateBounds(positions);
    }

    alice2::ObjectType getType() const override {
        return m_mesh ? alice2::ObjectType::Mesh : alice2::ObjectType::Graph;
    }

  protected:
    void renderImpl(alice2::Renderer& renderer, alice2::Camera&) override {
        if (m_mesh) {
            alice2::zDisplayMeshSetting style;
            style.showVertices = false;
            style.useMeshColors = true;
            m_scene.draw(*m_mesh, style);
        } else {
            static const std::array<alice2::Color, 3> colors{{
                {1, 1, 1, 1},
                {.1f, .75f, 1, 1},
                {1, .15f, .25f, 1},
            }};
            for (size_t i = 0; i < m_featureSegments.size(); ++i) {
                const auto& segments = m_featureSegments[i];
                if (!segments.empty()) {
                    renderer.drawLines(segments.data(), int(segments.size()), colors[i], 2.5f);
                }
            }
        }
    }

  private:
    template <typename Points> void updateBounds(const Points& points) {
        if (points.empty()) {
            return;
        }
        const auto& first = points.front();
        alice2::Vec3 lo(first.x, first.y, first.z), hi = lo;
        for (const auto& point : points) {
            lo.x = std::min(lo.x, point.x);
            lo.y = std::min(lo.y, point.y);
            lo.z = std::min(lo.z, point.z);
            hi.x = std::max(hi.x, point.x);
            hi.y = std::max(hi.y, point.y);
            hi.z = std::max(hi.z, point.z);
        }
        setBounds(lo, hi);
    }

    alice2::Scene& m_scene;
    std::unique_ptr<zSpace::zObjectMesh> m_mesh;
    std::array<std::vector<alice2::Vec3>, 3> m_featureSegments;
};

class FrameworkAnalysisDisplay final : public alice2::SceneObject {
  public:
    explicit FrameworkAnalysisDisplay(const PrintabilityStudy& study) : SceneObject("Printability analysis") {
        const Vec light = Vec(-.35, -.55, .8).normalized();
        Vec low = study.blocks.front().points.front(), high = low;
        for (const auto& block : study.blocks) {
            for (const auto& p : block.points) {
                low = low.cwiseMin(p);
                high = high.cwiseMax(p);
            }
            for (const auto& tri : block.triangles) {
                const Vec a = block.points[tri[0]], b = block.points[tri[1]], c = block.points[tri[2]];
                const Vec n = (b - a).cross(c - a);
                if (n.squaredNorm() <= 1e-20) {
                    continue;
                }
                const float tone = float(.87 + .115 * std::max(0., n.normalized().dot(light)));
                m_vertices.insert(m_vertices.end(), {point(a), point(b), point(c)});
                for (size_t mode = 0; mode < m_colors.size(); ++mode) {
                    const auto color =
                        framework_report::blockColor(study, block, framework_report::Mode(mode), tone);
                    m_colors[mode].insert(m_colors[mode].end(), 3, color);
                }
            }
            for (const auto& edge : block.edges) {
                auto& lines = edge.seam ? m_seams : m_edges;
                lines.push_back(point(block.points[edge.vertices.first]));
                lines.push_back(point(block.points[edge.vertices.second]));
            }
            for (const auto& sample : block.exceptions) {
                const bool highLayer = sample.heightMm > study.settings.maxLayerHeightMm;
                m_markers[highLayer].push_back(point(sample.position));
            }
        }
        setBounds(point(low), point(high));
    }

    void setMode(size_t mode) { m_mode = mode; }
    alice2::ObjectType getType() const override { return alice2::ObjectType::Mesh; }

  protected:
    void renderImpl(alice2::Renderer& renderer, alice2::Camera&) override {
        renderer.setColor({1, 1, 1, 1});
        renderer.drawMesh(m_vertices.data(), nullptr, m_colors[m_mode].data(), int(m_vertices.size()));
        renderer.drawLines(m_edges.data(), int(m_edges.size()), {.61f, .64f, .68f}, 1);
        renderer.drawLines(m_seams.data(), int(m_seams.size()), {.23f, .26f, .30f}, 1.4f);
        if (m_mode == size_t(framework_report::Mode::LayerHeight)) {
            for (size_t i = 0; i < m_markers.size(); ++i) {
                renderer.setColor(framework_report::layerColor(i != 0));
                renderer.setPointSize(3.f);
                renderer.drawPoints(m_markers[i].data(), int(m_markers[i].size()));
            }
            renderer.setPointSize(1.f);
        }
    }

  private:
    static alice2::Vec3 point(const Vec& p) { return {float(p.x()), float(p.y()), float(p.z())}; }

    std::vector<alice2::Vec3> m_vertices, m_edges, m_seams;
    std::array<std::vector<alice2::Color>, 4> m_colors;
    std::array<std::vector<alice2::Vec3>, 2> m_markers;
    size_t m_mode = 0;
};

class FrameworkArchSketch final : public alice2::ISketch {
  public:
    std::string getName() const override { return "Framework Arch (native C++)"; }
    std::string getDescription() const override { return "Framework arches, beam notches, slab and ribs"; }
    std::string getAuthor() const override { return "WT"; }

    void setup() override {
        scene().setBackgroundColor(alice2::Color(.12f, .12f, .14f));
        scene().setShowGrid(true);
        scene().setShowAxes(true);
        for (size_t i = 0; i < doubleParameters.size(); ++i) {
            m_values[i] = m_previous[i] = float(m_parameters.*doubleParameters[i].field);
        }
        for (size_t i = 0; i < countParameters.size(); ++i) {
            m_counts[i] = float(m_parameters.*countParameters[i].field);
        }
        buildControls();
        loadReportFonts();
        recompute();
        camera().pan(-175.f, 0.f);
        applyView();
    }

    void update(float) override {
        if (m_view != m_appliedView || m_orbit != m_appliedOrbit) {
            applyView();
        }
        if (m_exportAction >= 0) {
            saveReport(m_exportAction == 1);
            m_exportAction = -1;
        }
        if (m_page != m_builtPage) {
            buildControls();
        }
        for (size_t i = 0; i < doubleParameters.size(); ++i) {
            if (m_values[i] != m_previous[i]) {
                m_parameters.*doubleParameters[i].field = double(m_values[i]);
                m_previous[i] = m_values[i];
                m_dirty = true;
            }
        }
        for (size_t i = 0; i < countParameters.size(); ++i) {
            int& count = m_parameters.*countParameters[i].field;
            if (count != int(m_counts[i])) {
                count = int(m_counts[i]);
                m_dirty = true;
            }
        }
        if (m_dirty) {
            recompute();
        }
    }

    void draw(alice2::Renderer& renderer, alice2::Camera&) override {
        int x, y, width, height;
        renderer.getViewport(x, y, width, height);
        if (width != m_toolbarWidth || height != m_toolbarHeight) {
            buildToolbar(width, height);
        }
        if (m_view > 0 && m_report && !m_orbit) {
            float scale = std::min(float((width - 32) / framework_report::pageWidth),
                                   float((height - 72) / framework_report::pageHeight));
            if (scale > 0) {
                framework_report::drawPage(renderer, m_report->at(m_view - 1),
                                           float((width - framework_report::pageWidth * scale) * .5), 10,
                                           scale, {m_reportFonts[0].get(), m_reportFonts[1].get()});
            }
        } else if (m_view > 0 && m_report) {
            renderer.setColor({.10f, .12f, .15f});
            renderer.drawString(framework_report::modeLabels[m_view - 1], 20, 35, 1.6f);
            renderer.drawString(m_report->at(m_view - 1).summary, 20, 63);
        } else if (m_view == 0) {
            renderer.setColor(alice2::Color(1, 1, 1));
            renderer.drawString(getName() + "  |  R: reload input", 16, 25);
            if (!m_objects.empty()) {
                renderer.drawString(m_timingText, 16, 47);
            }
            if (!m_message.empty()) {
                renderer.drawString(m_message, 16, 69);
            }
            m_ui->draw(renderer);
        }
        m_toolbar->draw(renderer);
        renderer.setColor(m_view > 0 ? alice2::Color(.18f, .22f, .27f) : alice2::Color(1, 1, 1));
        const auto& message = m_status.empty() && m_view > 0 ? m_message : m_status;
        if (!message.empty()) {
            renderer.drawString(message, 16, float(height - 46), .8f);
        }
    }

    bool onMousePress(int button, int state, int x, int y) override {
        if (m_toolbar && m_toolbar->onMousePress(button, state, x, y)) {
            return true;
        }
        return m_view == 0 && m_ui && m_ui->onMousePress(button, state, x, y);
    }

    bool onMouseMove(int x, int y) override { return m_view == 0 && m_ui && m_ui->onMouseMove(x, y); }

    bool onKeyPress(unsigned char key, int, int) override {
        if (key == 'r' || key == 'R') {
            m_dirty = true;
            return true;
        }
        constexpr std::array<unsigned char, 5> viewKeys{'0', 'K', 'L', 'H', 'D'};
        const auto view = std::find(viewKeys.begin(), viewKeys.end(), std::toupper(key));
        if (view != viewKeys.end()) {
            m_view = int(view - viewKeys.begin());
            return true;
        }
        if (m_view > 0 && (key == 'o' || key == 'O')) {
            m_orbit = !m_orbit;
            return true;
        }
        if (key == 'e' || key == 'E' || key == 'p' || key == 'P') {
            m_exportAction = (key == 'p' || key == 'P') ? 1 : 0;
            return true;
        }
        return false;
    }

    void cleanup() override {
        for (const auto& object : m_objects) {
            scene().removeObject(object);
        }
        m_objects.clear();
        if (m_analysisDisplay) {
            scene().removeObject(m_analysisDisplay);
        }
        m_ui.reset();
        m_toolbar.reset();
    }

  private:
    void loadReportFonts() {
        const char* windows = std::getenv("WINDIR");
        if (!windows) {
            return;
        }
        const std::filesystem::path directory = std::filesystem::path(windows) / "Fonts";
        const std::array names{"arial.ttf", "arialbd.ttf"};
        for (size_t i = 0; i < names.size(); ++i) {
            const auto path = directory / names[i];
            if (std::filesystem::exists(path)) {
                auto font = std::make_unique<alice2::FontRenderer>();
                if (font->initialize() && font->loadFont(path.string(), framework_report::previewFontSize)) {
                    m_reportFonts[i] = std::move(font);
                }
            }
        }
    }

    void buildToolbar(int width, int height) {
        m_toolbar = std::make_unique<alice2::SimpleUI>(input());
        m_toolbar->setTheme(m_view > 0 ? alice2::SimpleUI::UITheme::Dark : alice2::SimpleUI::UITheme::Light);
        constexpr float gap = 5;
        const float button = std::clamp((float(width) - 85.f) / 8, 73.f, 123.f);
        m_toolbar->addButtonGroup({"Model", "Plane angle", "Length ratio", "Layer height", "Dimensions"},
                                  {16, float(height - 36)}, button, 26, gap, m_view);
        m_toolbar->addButtonGroup({"Export page", "Export all"},
                                  {31 + 5 * (button + gap), float(height - 36)}, button, 26, gap,
                                  m_exportAction);
        if (m_view > 0) {
            m_toolbar->addToggle("Orbit 3D", {31 + 7 * (button + gap), float(height - 36), button, 26},
                                 m_orbit);
        }
        m_toolbarWidth = width;
        m_toolbarHeight = height;
    }

    void ensureReport() {
        if (!m_report) {
            if (!m_framework) {
                throw std::runtime_error("A valid framework is required for the printability report");
            }
            const auto study = analyzePrintability(*m_framework);
            auto report = framework_report::buildPages(study);
            auto display = std::make_shared<FrameworkAnalysisDisplay>(study);
            display->setVisible(false);
            scene().addObject(display);
            m_analysisDisplay = std::move(display);
            m_report = std::move(report);
        }
    }

    void saveReport(bool all) {
        try {
            ensureReport();
            const char* output = std::getenv("ALICE2_PRINTABILITY_OUTPUT");
            const auto directory = output && *output ? std::filesystem::path(output)
                                                     : std::filesystem::current_path() / "output" / "pdf";
            const auto path = all ? framework_report::exportAll(directory, *m_report)
                                  : framework_report::exportPage(directory, *m_report,
                                                                 framework_report::Mode(m_lastStudy - 1));
            m_status =
                all ? "Exported four sheets and the combined PDF" : "Exported " + path.filename().string();
            std::cout << "Printability PDF: " << path << std::endl;
        } catch (const std::exception& error) {
            m_status = std::string("PDF export failed: ") + error.what();
            std::cerr << m_status << '\n';
        }
    }

    void applyView() {
        const bool model = m_view == 0;
        if (!model) {
            m_lastStudy = m_view;
            try {
                ensureReport();
            } catch (const std::exception& error) {
                m_status = std::string("Printability view unavailable: ") + error.what();
            }
        }
        scene().setBackgroundColor(model ? alice2::Color(.12f, .12f, .14f) : alice2::Color(.90f, .91f, .93f));
        scene().setShowGrid(model);
        scene().setShowAxes(model);
        for (const auto& object : m_objects) {
            object->setVisible(model && object->getName() != "segment mesh");
        }
        if (m_analysisDisplay) {
            m_analysisDisplay->setMode(size_t(m_lastStudy - 1));
            m_analysisDisplay->setVisible(!model && m_orbit);
        }
        m_toolbarWidth = -1;
        m_appliedView = m_view;
        m_appliedOrbit = m_orbit;
    }

    void buildControls() {
        m_ui = std::make_unique<alice2::SimpleUI>(input());
        m_ui->addButtonGroup({"Arch / column", "Bevel / crease", "Slab / cantilever"}, {16, 85}, 164, 25, 4,
                             m_page);
        float y = 140;
        auto addSliders = [&](const auto& fields, auto& values) {
            for (size_t i = 0; i < fields.size(); ++i) {
                const auto& field = fields[i];
                if (field.page == m_page) {
                    m_ui->addSlider(field.name, {24, y}, 300, field.low, field.high, values[i], field.step);
                    y += 46;
                }
            }
        };
        addSliders(doubleParameters, m_values);
        addSliders(countParameters, m_counts);
        m_builtPage = m_page;
    }

    void recompute() {
        try {
            auto result = computeFramework(loadGraph(), m_parameters);
            auto start = std::chrono::steady_clock::now();
            std::vector<std::shared_ptr<FrameworkDisplay>> prepared;
            for (const std::string name : {"segment", "continuous", "beam", "slab"}) {
                auto object = std::make_shared<FrameworkDisplay>(scene(), name + " mesh",
                                                                 result.meshes.at(name), name == "beam");
                object->setVisible(m_view == 0 && name != "segment");
                prepared.push_back(std::move(object));
            }
            prepared.push_back(std::make_shared<FrameworkDisplay>(scene(), result.featurePolylines));
            prepared.back()->setVisible(m_view == 0);
            for (const auto& object : m_objects) {
                scene().removeObject(object);
            }
            for (const auto& object : prepared) {
                scene().addObject(object);
            }
            m_objects = std::move(prepared);

            double displaySeconds =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            std::ostringstream timing;
            timing << std::fixed << std::setprecision(3) << "Solve: " << result.timings.at("total")
                   << " s  Scene preparation: " << displaySeconds << " s";
            m_timingText = timing.str();
            m_message.clear();
            m_status.clear();
            m_framework = std::move(result);
            if (m_analysisDisplay) {
                scene().removeObject(m_analysisDisplay);
                m_analysisDisplay.reset();
            }
            m_report.reset();
            if (m_view > 0) {
                applyView();
            }
        } catch (const std::exception& error) {
            m_message = std::string("Framework update failed: ") + error.what();
            std::cerr << m_message << '\n';
        }
        m_dirty = false;
    }

    Parameters m_parameters;
    std::unique_ptr<alice2::SimpleUI> m_ui;
    std::unique_ptr<alice2::SimpleUI> m_toolbar;
    std::optional<Result> m_framework;
    std::optional<framework_report::Pages> m_report;
    std::shared_ptr<FrameworkAnalysisDisplay> m_analysisDisplay;
    std::array<std::unique_ptr<alice2::FontRenderer>, 2> m_reportFonts;
    std::array<float, doubleParameters.size()> m_values{}, m_previous{};
    std::array<float, countParameters.size()> m_counts{};
    std::vector<std::shared_ptr<FrameworkDisplay>> m_objects;
    std::string m_message, m_timingText, m_status;
    int m_page = 0, m_builtPage = -1;
    int m_view = 1, m_appliedView = -1, m_lastStudy = 1, m_exportAction = -1;
    int m_toolbarWidth = -1, m_toolbarHeight = -1;
    bool m_dirty = true;
    bool m_orbit = false, m_appliedOrbit = false;
};

ALICE2_REGISTER_SKETCH_AUTO(FrameworkArchSketch)
} // namespace
