#include "FrameworkPrintabilityReport.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <sstream>

namespace framework_report {
namespace {
using zSpace::framework::PrintabilityBlock;
using zSpace::framework::PrintabilityStudy;
using zSpace::framework::Vec;
using XY = Eigen::Vector2d;
using Polygon = std::vector<XY>;
using alice2::Color;
using alice2::Vec2;

const Color ink{.10f, .12f, .15f, 1}, muted{.31f, .35f, .39f, 1}, rule{.80f, .82f, .84f, 1};
const Color angleBlue{.02f, .52f, .85f, 1}, ratioPink{.94f, .61f, .83f, 1};
const Color highRed{.78f, .08f, .17f, 1}, lowBlue{.14f, .22f, .64f, 1};
constexpr double depthEpsilon = 2e-7;

struct Rect {
    double x, y, w, h;
};

struct Bounds {
    XY lo{std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
    XY hi = -lo;
    void extend(const XY& point) {
        lo = lo.cwiseMin(point);
        hi = hi.cwiseMax(point);
    }
    bool intersects(const Bounds& other) const {
        return (lo.array() <= other.hi.array() + depthEpsilon).all() &&
               (hi.array() >= other.lo.array() - depthEpsilon).all();
    }
};

struct Affine {
    XY gradient;
    double offset;
    double operator()(const XY& p) const { return gradient.dot(p) + offset; }
    Affine operator-() const { return {-gradient, -offset}; }
};

double cross(const XY& a, const XY& b) { return a.x() * b.y() - a.y() * b.x(); }

double area(const Polygon& polygon) {
    double twiceArea = 0;
    for (size_t i = 1; i + 1 < polygon.size(); ++i) {
        twiceArea += cross(polygon[i] - polygon.front(), polygon[i + 1] - polygon.front());
    }
    return std::abs(twiceArea) * .5;
}

Polygon clip(const Polygon& polygon, const Affine& plane) {
    Polygon result;
    if (polygon.empty()) {
        return result;
    }
    XY prev = polygon.back();
    double previous = plane(prev);
    for (const auto& p : polygon) {
        const double d = plane(p);
        if ((d >= 0) != (previous >= 0)) {
            result.push_back(prev + (previous / (previous - d)) * (p - prev));
        }
        if (d >= 0) {
            result.push_back(p);
        }
        prev = p;
        previous = d;
    }
    return result;
}

struct Triangle {
    size_t block;
    Polygon outline;
    Bounds bounds;
    std::array<Affine, 3> sides;
    Affine depth;
    float brightness;
};

struct View {
    explicit View(Vec eye)
        : toward(eye.normalized()), right(Vec::UnitZ().cross(toward).normalized()), up(toward.cross(right)) {}
    Vec project(const Vec& p) const { return {right.dot(p), up.dot(p), toward.dot(p)}; }
    Vec toward, right, up;
};

struct ProjectedFace {
    size_t block;
    Polygon polygon;
    float brightness;
};

struct ProjectedEdge {
    XY a, b;
    bool seam;
};

struct Marker {
    XY position;
    bool high;
};

struct Projection {
    Bounds bounds;
    std::vector<ProjectedFace> faces;
    std::vector<ProjectedEdge> edges;
    std::vector<std::pair<double, XY>> labelAnchors;
    std::vector<Marker> markers;
};

std::vector<Triangle> projectTriangles(const PrintabilityStudy& study, const View& view,
                                       const std::vector<std::vector<Vec>>& points, size_t first,
                                       size_t last) {
    const Vec light = (view.toward + .6 * view.up - .45 * view.right).normalized();
    std::vector<Triangle> triangles;
    for (size_t block = first; block < last; ++block) {
        for (const auto& face : study.blocks[block].triangles) {
            const auto& a = points[block - first][face[0]];
            const auto& b = points[block - first][face[1]];
            const auto& c = points[block - first][face[2]];
            const XY ab = (b - a).head<2>(), ac = (c - a).head<2>();
            const double determinant = cross(ab, ac);
            if (determinant <= 1e-10) {
                continue;
            }
            Triangle tri{};
            tri.block = block;
            tri.outline = {a.head<2>(), b.head<2>(), c.head<2>()};
            for (int i = 0; i < 3; ++i) {
                const auto& p = tri.outline[i];
                tri.bounds.extend(p);
                const XY edge = tri.outline[(i + 1) % 3] - p;
                const XY inward{-edge.y(), edge.x()};
                tri.sides[i] = {inward, -inward.dot(p)};
            }
            const XY grad{((b.z() - a.z()) * ac.y() - (c.z() - a.z()) * ab.y()) / determinant,
                          (ab.x() * (c.z() - a.z()) - ac.x() * (b.z() - a.z())) / determinant};
            tri.depth = {grad, a.z() - grad.dot(a.head<2>())};
            const auto& world = study.blocks[block].points;
            const Vec normal =
                (world[face[1]] - world[face[0]]).cross(world[face[2]] - world[face[0]]).normalized();
            tri.brightness = float(.92 + .07 * std::max(0., normal.dot(light)));
            triangles.push_back(std::move(tri));
        }
    }
    return triangles;
}

void subtractCover(const Polygon& subject, const std::array<Affine, 4>& planes,
                   std::vector<Polygon>& result) {
    Polygon inside = subject;
    std::vector<Polygon> outside;
    for (const auto& plane : planes) {
        auto piece = clip(inside, -plane);
        if (area(piece) > 1e-10) {
            outside.push_back(std::move(piece));
        }
        inside = clip(inside, plane);
        if (area(inside) <= 1e-10) {
            result.push_back(subject);
            return;
        }
    }
    result.insert(result.end(), std::make_move_iterator(outside.begin()),
                  std::make_move_iterator(outside.end()));
}

void projectFaces(Projection& view, const std::vector<Triangle>& triangles) {
    for (size_t i = 0; i < triangles.size(); ++i) {
        const auto& triangle = triangles[i];
        std::vector<Polygon> pieces{triangle.outline};
        for (size_t j = 0; j < triangles.size() && !pieces.empty(); ++j) {
            const auto& cover = triangles[j];
            if (i == j || !triangle.bounds.intersects(cover.bounds)) {
                continue;
            }
            const Affine difference{cover.depth.gradient - triangle.depth.gradient,
                                    cover.depth.offset - triangle.depth.offset +
                                        (j < i ? depthEpsilon : -depthEpsilon)};
            if (std::none_of(triangle.outline.begin(), triangle.outline.end(),
                             [&](const XY& p) { return difference(p) >= 0; })) {
                continue;
            }
            std::vector<Polygon> remaining;
            for (const auto& polygon : pieces) {
                subtractCover(polygon, {cover.sides[0], cover.sides[1], cover.sides[2], difference},
                              remaining);
            }
            pieces = std::move(remaining);
        }
        for (auto& polygon : pieces) {
            const double extent = area(polygon);
            auto& label = view.labelAnchors[triangle.block];
            if (extent > label.first) {
                XY average = XY::Zero();
                for (const auto& p : polygon) {
                    average += p;
                }
                label = {extent, average / double(polygon.size())};
            }
            view.faces.push_back({triangle.block, std::move(polygon), triangle.brightness});
        }
    }
}

bool restrictInterval(double a, double b, double& lo, double& hi) {
    if (a < 0 && b < 0) {
        return false;
    }
    if (a < 0) {
        lo = std::max(lo, a / (a - b));
    } else if (b < 0) {
        hi = std::min(hi, a / (a - b));
    }
    return lo < hi;
}

void projectEdge(Projection& result, const Vec& a, const Vec& b, bool seam,
                 const std::vector<Triangle>& triangles) {
    const XY start = a.head<2>(), end = b.head<2>();
    if ((end - start).squaredNorm() <= 1e-12) {
        return;
    }
    Bounds bounds;
    bounds.extend(start);
    bounds.extend(end);
    std::vector<std::pair<double, double>> covered;
    for (const auto& tri : triangles) {
        if (!bounds.intersects(tri.bounds)) {
            continue;
        }
        double lo = 0, hi = 1;
        if (!restrictInterval(tri.depth(start) - a.z() - depthEpsilon, tri.depth(end) - b.z() - depthEpsilon,
                              lo, hi)) {
            continue;
        }
        for (const auto& side : tri.sides) {
            if (!restrictInterval(side(start), side(end), lo, hi)) {
                hi = lo;
                break;
            }
        }
        if (hi > lo) {
            covered.emplace_back(lo, hi);
        }
    }
    std::sort(covered.begin(), covered.end());
    double from = 0;
    covered.emplace_back(1, 1);
    for (auto [lo, hi] : covered) {
        if (lo - from > 1e-6) {
            result.edges.push_back({start + from * (end - start), start + lo * (end - start), seam});
        }
        from = std::max(from, hi);
    }
}

bool visible(const Vec& point, const std::vector<Triangle>& triangles) {
    const XY position = point.head<2>();
    for (const auto& tri : triangles) {
        if ((position.array() < tri.bounds.lo.array()).any() ||
            (position.array() > tri.bounds.hi.array()).any()) {
            continue;
        }
        if (tri.depth(position) > point.z() + depthEpsilon &&
            std::all_of(tri.sides.begin(), tri.sides.end(),
                        [&](const Affine& side) { return side(position) >= 0; })) {
            return false;
        }
    }
    return true;
}

Projection project(const PrintabilityStudy& study, const View& view, size_t first, size_t last,
                   bool markers) {
    Projection result;
    result.labelAnchors.resize(last, {0, XY::Zero()});
    std::vector<std::vector<Vec>> points;
    for (size_t i = first; i < last; ++i) {
        auto& vertices = points.emplace_back();
        for (const auto& p : study.blocks[i].points) {
            vertices.push_back(view.project(p));
            result.bounds.extend(vertices.back().head<2>());
        }
    }
    const auto triangles = projectTriangles(study, view, points, first, last);
    projectFaces(result, triangles);
    for (size_t i = first; i < last; ++i) {
        const auto& vertices = points[i - first];
        for (const auto& edge : study.blocks[i].edges) {
            projectEdge(result, vertices[edge.vertices.first], vertices[edge.vertices.second], edge.seam,
                        triangles);
        }
        if (markers) {
            for (const auto& sample : study.blocks[i].exceptions) {
                const Vec p = view.project(sample.position);
                if (visible(p, triangles)) {
                    result.markers.push_back(
                        {p.head<2>(), sample.heightMm > study.settings.maxLayerHeightMm});
                }
            }
        }
    }
    return result;
}

std::string fixed(double value, int digits = 2) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(digits) << value;
    return text.str();
}

void rectangle(Page& page, Rect box, Color color) {
    const float l = float(box.x), r = float(box.x + box.w), t = float(box.y), b = float(box.y + box.h);
    page.paths.push_back({{{l, t}, {r, t}, {r, b}, {l, b}}, color});
}

void line(Page& page, double x, double y, double endX, double endY, Color color, float width) {
    page.paths.push_back({{{float(x), float(y)}, {float(endX), float(endY)}}, color, width});
}

void label(Page& page, double x, double y, std::string text, float size, Color color = ink,
           bool bold = false) {
    page.labels.push_back({{float(x), float(y)}, std::move(text), size, color, bold});
}

bool flagged(const PrintabilityBlock& block, const PrintabilityStudy& study, Mode mode) {
    if (mode == Mode::PlaneAngle) {
        return block.planeAngleDegrees && *block.planeAngleDegrees > study.settings.maxPlaneAngleDegrees;
    }
    if (mode == Mode::LengthRatio) {
        return block.lengthRatio && *block.lengthRatio > study.settings.maxLengthRatio;
    }
    return false;
}

std::string blockLabel(const PrintabilityBlock& block, Mode mode, bool withId) {
    switch (mode) {
    case Mode::PlaneAngle:
        return (withId ? block.id + "  " : "") +
               (block.planeAngleDegrees ? fixed(*block.planeAngleDegrees, 1) : "n/a");
    case Mode::LengthRatio:
        return (withId ? block.id + "  " : "") + (block.lengthRatio ? fixed(*block.lengthRatio) : "n/a");
    case Mode::LayerHeight:
    case Mode::Dimensions:
        return block.id;
    }
    return {};
}

void drawProjection(Page& page, const PrintabilityStudy& study, const Projection& projection, Rect box,
                    Mode mode, float labelSize, float lineWeight) {
    if (projection.faces.empty()) {
        return;
    }
    const XY span = projection.bounds.hi - projection.bounds.lo;
    const XY centre = (projection.bounds.hi + projection.bounds.lo) * .5;
    const double scale = std::min(box.w / std::max(span.x(), 1e-8), box.h / std::max(span.y(), 1e-8));
    auto map = [&](const XY& p) -> Vec2 {
        return {float(box.x + box.w * .5 + (p.x() - centre.x()) * scale),
                float(box.y + box.h * .5 - (p.y() - centre.y()) * scale)};
    };
    for (const auto& face : projection.faces) {
        const auto color = blockColor(study, study.blocks[face.block], mode, face.brightness);
        Path path{{}, color};
        for (const auto& p : face.polygon) {
            path.points.push_back(map(p));
        }
        page.paths.push_back(std::move(path));
    }
    for (const auto& segment : projection.edges) {
        const auto a = map(segment.a), b = map(segment.b);
        const Color color = segment.seam ? Color(.24f, .27f, .31f, 1) : Color(.64f, .67f, .71f, 1);
        page.paths.push_back({{a, b}, color, (segment.seam ? .74f : .26f) * lineWeight});
    }
    if (mode == Mode::LayerHeight) {
        constexpr double marker = 1.65;
        std::map<std::pair<int, int>, bool> cells;
        for (const auto& hit : projection.markers) {
            auto p = map(hit.position);
            auto& high = cells[{int(p.x / marker), int(p.y / marker)}];
            high = high || hit.high;
        }
        for (const auto& [cell, high] : cells) {
            rectangle(page, {cell.first * marker, cell.second * marker, marker, marker}, layerColor(high));
        }
    }
    if (labelSize <= 0) {
        return;
    }
    std::vector<size_t> order(projection.labelAnchors.size());
    std::iota(order.begin(), order.end(), size_t(0));
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        return projection.labelAnchors[a].first > projection.labelAnchors[b].first;
    });
    std::vector<Bounds> occupied;
    for (size_t block : order) {
        const auto& [extent, anchor] = projection.labelAnchors[block];
        if (extent * scale * scale < labelSize * labelSize * 2) {
            break;
        }
        const auto p = map(anchor);
        auto text = blockLabel(study.blocks[block], mode, labelSize >= 7);
        const double width = text.size() * labelSize * .52;
        Bounds textBox;
        textBox.extend({p.x - width * .5 - 2, p.y - labelSize * .6});
        textBox.extend({p.x + width * .5 + 2, p.y + labelSize * .6});
        if (std::any_of(occupied.begin(), occupied.end(),
                        [&](const Bounds& other) { return textBox.intersects(other); })) {
            continue;
        }
        occupied.push_back(textBox);
        const bool highlighted = mode == Mode::PlaneAngle && flagged(study.blocks[block], study, mode);
        label(page, p.x - width * .5, p.y + labelSize * .34, std::move(text), labelSize,
              highlighted ? Color(1, 1, 1, 1) : ink, true);
    }
}

std::string dimensions(const Vec& size) {
    return fixed(size.x()) + " x " + fixed(size.y()) + " x " + fixed(size.z());
}

void footer(Page& page, int number, const std::string& note) {
    line(page, 58, 794, 1132, 794, ink, .6f);
    label(page, 58, 816, note, 10, muted);
    label(page, 1088, 816, "0" + std::to_string(number) + " / 04", 10, muted, true);
}

void title(Page& page, const char* heading) {
    label(page, 58, 53, "FRAMEWORK ARCH / STEREOTOMY STUDIES", 12, muted, true);
    label(page, 58, 95, heading, 33, ink, true);
}

void swatch(Page& page, double x, const std::string& entry, Color color) {
    rectangle(page, {x, 723, 28, 7}, color);
    label(page, x + 40, 730, entry, 11, muted);
}

void appendMetricPage(Page& page, const PrintabilityStudy& study, const std::array<Projection, 4>& views,
                      Mode mode) {
    const size_t idx = size_t(mode);
    constexpr std::array titles{"Start-end plane angle", "Length ratio", "Printability check / layer height"};
    title(page, titles[idx]);
    const auto& settings = study.settings;
    label(page, 58, 128, "ASSEMBLED FACADE AND SLAB BLOCKS", 10, muted, true);
    drawProjection(page, study, views[0], {60, 148, 704, 544}, mode, 8.0f, 1.0f);
    constexpr std::array elevations{"Back", "Side", "Front"};
    for (size_t i = 0; i < elevations.size(); ++i) {
        const double y = 131 + i * 186;
        line(page, 815, y, 1132, y, rule, .5f);
        label(page, 815, y + 19, elevations[i], 12, ink, true);
        drawProjection(page, study, views[i + 1], {820, y + 30, 305, 140}, mode, 6.0f, .70f);
    }

    std::string summary, method;
    if (mode == Mode::LayerHeight) {
        size_t samples = 0, exceptions = 0, unsampled = 0;
        for (const auto& block : study.blocks) {
            samples += block.sampledPoints;
            exceptions += block.exceptions.size();
            unsampled += block.sampledPoints == 0;
        }
        swatch(page, 58, "Above " + fixed(settings.maxLayerHeightMm, 1) + " mm", highRed);
        swatch(page, 253, "Below " + fixed(settings.minLayerHeightMm, 1) + " mm", lowBlue);
        summary = std::to_string(exceptions) + " of " + std::to_string(samples) +
                  " samples outside the height range";
        if (unsampled) {
            summary += "  /  " + std::to_string(unsampled) + " blocks without samples";
        }
        method = "Mesh contours on interpolated cut planes. " + fixed(settings.nominalLayerHeightMm, 1) +
                 " mm nominal layer spacing. Surface samples at up to " +
                 fixed(settings.contourSampleSpacingMm, 0) + " mm.";
        if (study.fanTriangulatedFaces) {
            method += " Fan triangulation on " + std::to_string(study.fanTriangulatedFaces) + " faces.";
        }
    } else {
        const bool angle = mode == Mode::PlaneAngle;
        const double limit = angle ? settings.maxPlaneAngleDegrees : settings.maxLengthRatio;
        swatch(page, 58,
               "Block " + std::string(angle ? "angle" : "ratio") + " above " + fixed(limit, 0) +
                   (angle ? " degrees" : ""),
               angle ? angleBlue : ratioPink);
        double maximum = 0;
        size_t measured = 0, flaggedCount = 0;
        for (const auto& block : study.blocks) {
            const auto value = angle ? block.planeAngleDegrees : block.lengthRatio;
            if (value) {
                ++measured;
                maximum = std::max(maximum, *value);
                flaggedCount += *value > limit;
            }
        }
        summary = measured ? "Maximum " + fixed(maximum, angle ? 1 : 2) + (angle ? " degrees" : "")
                           : "No valid measurements";
        summary += "  /  " + std::to_string(flaggedCount) + " of " + std::to_string(measured) +
                   " measured blocks above limit";
        if (measured < study.blocks.size()) {
            summary += "  /  " + std::to_string(study.blocks.size() - measured) + " n/a";
        }
        method = angle ? "Angle between the two fitted cut-plane normals, oriented in the build direction."
                       : "Longest / shortest cap-to-cap span along the mean cut normal. n/a indicates "
                         "intersecting or degenerate cut planes.";
    }
    page.summary = summary;
    label(page, 58, 770, summary, 20, ink, true);
    footer(page, int(idx + 1), method);
}

void appendDimensions(Page& page, const PrintabilityStudy& study, const Projection& front,
                      const Projection& back) {
    title(page, "Block dimensions");
    label(page, 58, 141, std::to_string(study.blocks.size()) + " facade and slab blocks", 18);
    label(page, 58, 170, "World-axis bounding boxes in metres", 12, muted);
    label(page, 58, 197, "F  Facade     S  Slab", 11, muted);
    label(page, 604, 52, "BLOCK INDICES / FRONT", 10, muted, true);
    label(page, 880, 52, "BLOCK INDICES / BACK", 10, muted, true);
    drawProjection(page, study, front, {574, 75, 265, 190}, Mode::Dimensions, 6.f, .65f);
    drawProjection(page, study, back, {859, 75, 265, 190}, Mode::Dimensions, 6.f, .65f);

    Vec minimum = study.blocks.front().dimensionsMetres, maximum = minimum;
    std::vector<size_t> catalog(study.blocks.size());
    std::iota(catalog.begin(), catalog.end(), size_t(0));
    for (const auto& block : study.blocks) {
        minimum = minimum.cwiseMin(block.dimensionsMetres);
        maximum = maximum.cwiseMax(block.dimensionsMetres);
    }
    constexpr size_t columns = 11, maxEntries = columns * 6;
    if (catalog.size() > maxEntries) {
        std::stable_sort(catalog.begin(), catalog.end(), [&](size_t a, size_t b) {
            return study.blocks[a].dimensionsMetres.maxCoeff() > study.blocks[b].dimensionsMetres.maxCoeff();
        });
        catalog.resize(maxEntries);
    }
    const std::string caption =
        catalog.size() == study.blocks.size()
            ? "BLOCK CATALOG / X BY Y BY Z (m)"
            : "BLOCK CATALOG / " + std::to_string(catalog.size()) + " LARGEST BY MAXIMUM EXTENT";
    label(page, 58, 309, caption, 11, muted, true);
    constexpr double width = 1074. / columns, top = 328, height = 61;
    const View view({1., -1.2, .9});
    for (size_t i = 0; i < catalog.size(); ++i) {
        const auto index = catalog[i];
        const auto& block = study.blocks[index];
        const double x = 58. + (i % columns) * width;
        const double y = top + (i / columns) * height;
        rectangle(page, {x + .3, y + .3, width - .6, height - .6}, Color(.97f, .975f, .98f, 1));
        drawProjection(page, study, project(study, view, index, index + 1, false),
                       {x + 9, y + 5, width - 18, 28}, Mode::Dimensions, 0, .63f);
        label(page, x + 8, y + 44, block.id, 8.6f, ink, true);
        label(page, x + 8, y + 55, dimensions(block.dimensionsMetres), 8.3f, muted);
    }
    page.summary = "Minimum  " + dimensions(minimum) + " m     Maximum  " + dimensions(maximum) + " m";
    label(page, 58, 770, page.summary, 20, ink, true);
    footer(page, 4,
           "Minimum and maximum are independent by axis. Block IDs follow the generated facade and slab "
           "groups.");
}

} // namespace

alice2::Color blockColor(const PrintabilityStudy& study, const PrintabilityBlock& block, Mode mode,
                         float tone) {
    if (flagged(block, study, mode)) {
        const Color base = mode == Mode::PlaneAngle ? angleBlue : ratioPink;
        return {base.r * tone, base.g * tone, base.b * tone, 1};
    }
    return {tone, tone + .004f, std::min(1.f, tone + .011f), 1};
}

alice2::Color layerColor(bool aboveLimit) { return aboveLimit ? highRed : lowBlue; }

Pages buildPages(const PrintabilityStudy& study) {
    if (study.blocks.empty()) {
        throw std::invalid_argument("Printability report needs facade or slab blocks");
    }
    const size_t count = study.blocks.size();
    const std::array<Projection, 4> views{
        project(study, View({1., -1.35, .94}), 0, count, true),
        project(study, View({0., 1., 0.}), 0, count, true),
        project(study, View({1., 0., 0.}), 0, count, true),
        project(study, View({0., -1., 0.}), 0, count, true),
    };
    Pages pages;
    for (size_t i = 0; i < 3; ++i) {
        appendMetricPage(pages[i], study, views, Mode(i));
    }
    const auto reverse = project(study, View({-1., 1.35, .94}), 0, count, false);
    appendDimensions(pages[3], study, views[0], reverse);
    return pages;
}

} // namespace framework_report
