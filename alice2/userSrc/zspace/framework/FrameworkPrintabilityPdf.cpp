#include "FrameworkPrintabilityReport.h"

#include <GL/glew.h>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace framework_report {
namespace {

constexpr std::array<const char*, 4> pdfNames{
    "01-start-end-plane-angle.pdf",
    "02-length-ratio.pdf",
    "03-layer-height.pdf",
    "04-block-dimensions.pdf",
};

std::string pdfText(std::string_view text) {
    std::string result;
    for (char c : text) {
        if (c == '(' || c == ')' || c == '\\') {
            result.push_back('\\');
        }
        result.push_back(c);
    }
    return result;
}

void pdfColor(std::ostream& out, const alice2::Color& color, const char* operation) {
    out << color.r << ' ' << color.g << ' ' << color.b << ' ' << operation << '\n';
}

std::string pageStream(const Page& page) {
    std::ostringstream content;
    content.imbue(std::locale::classic());
    content << std::fixed << std::setprecision(3) << "1 J 1 j\n";
    for (const auto& path : page.paths) {
        if (path.points.empty()) {
            continue;
        }
        const bool fill = path.width == 0;
        if (fill) {
            pdfColor(content, path.color, "rg");
            pdfColor(content, path.color, "RG");
            content << "0.14 w\n";
        } else {
            pdfColor(content, path.color, "RG");
            content << path.width << " w\n";
        }
        const auto& first = path.points.front();
        content << first.x << ' ' << pageHeight - first.y << " m\n";
        for (size_t i = 1; i < path.points.size(); ++i) {
            const auto& p = path.points[i];
            content << p.x << ' ' << pageHeight - p.y << " l\n";
        }
        content << (fill ? "h B\n" : "S\n");
    }
    for (const auto& label : page.labels) {
        pdfColor(content, label.color, "rg");
        content << "BT /" << (label.bold ? "F2" : "F1") << ' ' << label.size << " Tf " << label.position.x
                << ' ' << pageHeight - label.position.y << " Td (" << pdfText(label.text) << ") Tj ET\n";
    }
    return content.str();
}

void writePdf(const std::filesystem::path& file, const Page* pages, size_t count) {
    std::filesystem::create_directories(file.parent_path());
    auto temporary = file;
    temporary += ".tmp";
    try {
        std::ofstream out(temporary, std::ios::binary);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out.imbue(std::locale::classic());
        out << "%PDF-1.4\n%\xE2\xE3\xCF\xD3\n";
        std::vector<std::streamoff> offsets{0};
        auto object = [&](const std::string& content) {
            offsets.push_back(out.tellp());
            out << offsets.size() - 1 << " 0 obj\n" << content << "\nendobj\n";
        };
        object("<< /Type /Catalog /Pages 2 0 R >>");
        std::string kids;
        for (size_t i = 0; i < count; ++i) {
            kids += std::to_string(5 + 2 * i) + " 0 R ";
        }
        object("<< /Type /Pages /Kids [" + kids + "] /Count " + std::to_string(count) + " >>");
        object("<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>");
        object("<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold >>");
        for (size_t i = 0; i < count; ++i) {
            object("<< /Type /Page /Parent 2 0 R /MediaBox [0 0 " + std::to_string(pageWidth) + " " +
                   std::to_string(pageHeight) +
                   "] /Resources << /Font << /F1 3 0 R /F2 4 0 R >> >> /Contents " +
                   std::to_string(6 + 2 * i) + " 0 R >>");
            const auto stream = pageStream(pages[i]);
            object("<< /Length " + std::to_string(stream.size()) + " >>\nstream\n" + stream + "endstream");
        }
        const auto xref = out.tellp();
        out << "xref\n0 " << offsets.size() << "\n0000000000 65535 f \n";
        for (size_t i = 1; i < offsets.size(); ++i) {
            out << std::setfill('0') << std::setw(10) << offsets[i] << " 00000 n \n";
        }
        out << "trailer\n<< /Size " << offsets.size() << " /Root 1 0 R >>\nstartxref\n"
            << xref << "\n%%EOF\n";
        out.close();
        std::filesystem::rename(temporary, file);
    } catch (...) {
        std::error_code ignored;
        std::filesystem::remove(temporary, ignored);
        throw;
    }
}

} // namespace

void drawPage(alice2::Renderer& renderer, const Page& page, float x, float y, float scale,
              const std::array<alice2::FontRenderer*, 2>& fonts) {
    int viewportX, viewportY, width, height;
    renderer.getViewport(viewportX, viewportY, width, height);
    glPushAttrib(GL_ENABLE_BIT | GL_CURRENT_BIT | GL_LINE_BIT);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_CULL_FACE);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0, width, height, 0, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glTranslatef(x, y, 0);
    glScalef(scale, scale, 1);

    glColor4f(1, 1, 1, 1);
    glBegin(GL_QUADS);
    glVertex2d(0, 0);
    glVertex2d(pageWidth, 0);
    glVertex2d(pageWidth, pageHeight);
    glVertex2d(0, pageHeight);
    glEnd();

    for (const auto& path : page.paths) {
        glColor4f(path.color.r, path.color.g, path.color.b, path.color.a);
        if (path.width > 0) {
            glLineWidth(std::max(1.f, path.width * scale));
        }
        glBegin(path.width == 0 ? GL_TRIANGLE_FAN : GL_LINE_STRIP);
        for (const auto& point : path.points) {
            glVertex2f(point.x, point.y);
        }
        glEnd();
    }
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPopAttrib();
    for (const auto& label : page.labels) {
        const float left = x + scale * label.position.x, top = y + scale * label.position.y;
        if (auto* font = fonts[label.bold]) {
            font->drawString(label.text, left, top, label.color,
                             1.12f * label.size * scale / previewFontSize);
        } else {
            renderer.setColor(label.color);
            renderer.drawString(label.text, left, top, label.size * scale / 14.f);
        }
    }
}

std::filesystem::path exportPage(const std::filesystem::path& directory, const Pages& pages, Mode mode) {
    const auto index = size_t(mode);
    const auto path = directory / pdfNames.at(index);
    writePdf(path, &pages.at(index), 1);
    return path;
}

std::filesystem::path exportAll(const std::filesystem::path& directory, const Pages& pages) {
    for (size_t i = 0; i < pages.size(); ++i) {
        exportPage(directory, pages, Mode(i));
    }
    const auto path = directory / "framework-printability.pdf";
    writePdf(path, pages.data(), pages.size());
    return path;
}

} // namespace framework_report
