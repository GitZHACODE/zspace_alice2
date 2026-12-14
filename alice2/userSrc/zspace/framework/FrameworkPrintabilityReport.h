#pragma once

#include <alice2.h>
#include <core/FontRenderer.h>
#include <zspace/zToolsets/fabrication/zTsFrameworkPrintability.h>

#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace framework_report {

enum class Mode { PlaneAngle, LengthRatio, LayerHeight, Dimensions };

inline constexpr std::array<const char*, 4> modeLabels{
    "Plane angle",
    "Length ratio",
    "Layer height",
    "Block dimensions",
};
inline constexpr double pageWidth = 1190.55;
inline constexpr double pageHeight = 841.89;
inline constexpr float previewFontSize = 48;

struct Path {
    std::vector<alice2::Vec2> points;
    alice2::Color color;
    float width = 0; // Zero fills a closed polygon.
};

struct Label {
    alice2::Vec2 position;
    std::string text;
    float size;
    alice2::Color color;
    bool bold = false;
};

struct Page {
    std::vector<Path> paths;
    std::vector<Label> labels;
    std::string summary;
};

using Pages = std::array<Page, 4>;

Pages buildPages(const zSpace::framework::PrintabilityStudy& study);
alice2::Color blockColor(const zSpace::framework::PrintabilityStudy& study,
                         const zSpace::framework::PrintabilityBlock& block, Mode mode, float brightness);
alice2::Color layerColor(bool aboveLimit);
void drawPage(alice2::Renderer& renderer, const Page& page, float x, float y, float scale,
              const std::array<alice2::FontRenderer*, 2>& fonts);

// A selected mode writes one page. Exporting all writes the four individual pages and a bound set.
std::filesystem::path exportPage(const std::filesystem::path& directory, const Pages& pages, Mode mode);
std::filesystem::path exportAll(const std::filesystem::path& directory, const Pages& pages);

} // namespace framework_report
