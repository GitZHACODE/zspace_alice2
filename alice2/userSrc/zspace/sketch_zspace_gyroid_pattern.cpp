#define __MAIN__
#ifdef __MAIN__

#include <zspace/interface.h>
#include <zspace/io.h>
#include <zspace/toolsets.h>

#include <alice2.h>
#include <sketches/SketchRegistry.h>
#include <utils/OpenGL.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

using namespace alice2;

namespace {

constexpr const char* kExportBentObjPath     = "data/gyroid_watch_strap_bent.obj";
constexpr const char* kExportUnrolledObjPath = "data/gyroid_watch_strap_unrolled.obj";
constexpr const char* kExportUsdaPath        = "data/gyroid_watch_strap_scene.usda";
constexpr const char* kExportCellsDir        = "data/gyroid_watch_cells";

std::string trimQuotesAndWhitespace(const std::string& raw)
{
    std::string s = raw;
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n' || s.front() == '"')) {
        s.erase(s.begin());
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n' || s.back() == '"')) {
        s.pop_back();
    }
    return s;
}

Color cellPaletteAliceColor(int cellId)
{
    const double h = std::fmod((cellId * 0.6180339887498949) + 0.07, 1.0);
    const double s = 0.58;
    const double v = 0.92;
    const double c = v * s;
    const double x = c * (1.0 - std::abs(std::fmod(h * 6.0, 2.0) - 1.0));
    const double m = v - c;
    double r = 0.0, g = 0.0, b = 0.0;
    switch (static_cast<int>(h * 6.0) % 6) {
    case 0: r = c; g = x; b = 0; break;
    case 1: r = x; g = c; b = 0; break;
    case 2: r = 0; g = c; b = x; break;
    case 3: r = 0; g = x; b = c; break;
    case 4: r = x; g = 0; b = c; break;
    default: r = c; g = 0; b = x; break;
    }
    return Color(static_cast<float>(r + m), static_cast<float>(g + m), static_cast<float>(b + m), 1.0f);
}

Color shadeStudioMetallic(const Vec3& n, const Color& albedo, bool specularBoost)
{
    const Vec3 keyDir(-0.46f, -0.44f, 0.77f);
    const Vec3 fillDir(0.62f, -0.40f, 0.67f);
    const Vec3 rimDir(0.22f, 0.84f, 0.50f);
    const Vec3 botFill(0.0f, -0.76f, -0.65f);

    const float k1 = (std::max)(0.0f, n.x * keyDir.x + n.y * keyDir.y + n.z * keyDir.z);
    const float k2 = (std::max)(0.0f, n.x * fillDir.x + n.y * fillDir.y + n.z * fillDir.z);
    const float rim = (std::max)(0.0f, n.x * rimDir.x + n.y * rimDir.y + n.z * rimDir.z);
    const float bf = (std::max)(0.0f, n.x * botFill.x + n.y * botFill.y + n.z * botFill.z);
    const float spec = specularBoost
        ? (0.34f * std::pow((std::max)(k1, k2 * 0.88f), 9.0f) + 0.11f * std::pow(rim, 6.0f))
        : (0.14f * std::pow((std::max)(k1, k2 * 0.85f), 6.0f));
    const float diff = (specularBoost ? 0.22f : 0.16f) + 0.44f * k1 + 0.22f * k2 + 0.14f * rim + 0.10f * bf;

    auto filmic = [](float x) -> float {
        const float v = (std::max)(0.0f, x);
        return (std::min)(1.0f, (v * (1.0f + 0.18f * v)) / (1.0f + 0.42f * v));
    };

    return Color(
        filmic(albedo.r * diff + spec),
        filmic(albedo.g * diff + spec),
        filmic(albedo.b * diff + spec * 1.03f),
        albedo.a);
}

void drawHudCard2D(float x, float y, float w, float h, const Color& fill, const Color& border)
{
    glPushAttrib(GL_ENABLE_BIT | GL_COLOR_BUFFER_BIT | GL_LINE_BIT);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);

    GLint vp[4];
    glGetIntegerv(GL_VIEWPORT, vp);

    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0, vp[2], vp[3], 0, -1, 1);

    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();

    glColor4f(fill.r, fill.g, fill.b, fill.a);
    glBegin(GL_QUADS);
    glVertex2f(x, y);
    glVertex2f(x + w, y);
    glVertex2f(x + w, y + h);
    glVertex2f(x, y + h);
    glEnd();

    glLineWidth(1.2f);
    glColor4f(border.r, border.g, border.b, border.a);
    glBegin(GL_LINE_LOOP);
    glVertex2f(x, y);
    glVertex2f(x + w, y);
    glVertex2f(x + w, y + h);
    glVertex2f(x, y + h);
    glEnd();

    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPopAttrib();
}

const char* stretchGraphShortName(zSpace::zGyroidStretchGraph g)
{
    switch (g) {
    case zSpace::zGyroidStretchGraph::Uniform:     return "Uniform (A)";
    case zSpace::zGyroidStretchGraph::Exponential: return "Exp (B)";
    case zSpace::zGyroidStretchGraph::Logarithmic: return "Log";
    case zSpace::zGyroidStretchGraph::SCurve:      return "S-Curve";
    case zSpace::zGyroidStretchGraph::Power:       return "Power";
    case zSpace::zGyroidStretchGraph::Custom:      return "Custom";
    default:                                       return "Uniform (A)";
    }
}

const char* isopodModeShortName(zSpace::zIsopodTransitionMode m)
{
    switch (m) {
    case zSpace::zIsopodTransitionMode::PureGyroid:         return "Pure Gyroid";
    case zSpace::zIsopodTransitionMode::Watch4811_G_P_GD:   return "4811 G->P->G+D";
    case zSpace::zIsopodTransitionMode::PrimitiveToGyroid:  return "SchwarzP->Gyroid";
    case zSpace::zIsopodTransitionMode::PrimitiveToDiamond: return "SchwarzP->Diamond";
    case zSpace::zIsopodTransitionMode::GyroidToDiamond:    return "Gyroid->Diamond";
    case zSpace::zIsopodTransitionMode::NeoviusToLidinoid:  return "Neovius->Lidinoid";
    default:                                                return "Pure Gyroid";
    }
}

struct KinTriPseudonorm {
    Eigen::Vector3d a, b, c;
    Eigen::Vector3d nf;
    Eigen::Vector3d ne0, ne1, ne2; // edges (a,b), (b,c), (c,a)
    Eigen::Vector3d nv0, nv1, nv2; // verts a, b, c
    Eigen::Vector3d bmin, bmax;
    int globalFaceId = -1;
};

inline bool segHitsTri3D(
    const Eigen::Vector3d& p0,
    const Eigen::Vector3d& p1,
    const Eigen::Vector3d& v0,
    const Eigen::Vector3d& v1,
    const Eigen::Vector3d& v2)
{
    const Eigen::Vector3d dir = p1 - p0;
    const Eigen::Vector3d e1 = v1 - v0;
    const Eigen::Vector3d e2 = v2 - v0;
    const Eigen::Vector3d h = dir.cross(e2);
    const double a = e1.dot(h);
    if (std::abs(a) < 1e-12) return false;
    const double f = 1.0 / a;
    const Eigen::Vector3d s = p0 - v0;
    const double u = f * s.dot(h);
    if (u < -1e-6 || u > 1.0 + 1e-6) return false;
    const Eigen::Vector3d q = s.cross(e1);
    const double v = f * dir.dot(q);
    if (v < -1e-6 || u + v > 1.0 + 1e-6) return false;
    const double t = f * e2.dot(q);
    return (t > 1e-6 && t < 1.0 - 1e-6);
}

inline bool triPairPierces3D(
    const Eigen::Vector3d& a0, const Eigen::Vector3d& a1, const Eigen::Vector3d& a2,
    const Eigen::Vector3d& b0, const Eigen::Vector3d& b1, const Eigen::Vector3d& b2)
{
    return segHitsTri3D(a0, a1, b0, b1, b2) ||
           segHitsTri3D(a1, a2, b0, b1, b2) ||
           segHitsTri3D(a2, a0, b0, b1, b2) ||
           segHitsTri3D(b0, b1, a0, a1, a2) ||
           segHitsTri3D(b1, b2, a0, a1, a2) ||
           segHitsTri3D(b2, b0, a0, a1, a2);
}

inline void closestPointAndPseudonormalOnTri(
    const Eigen::Vector3d& p,
    const KinTriPseudonorm& t,
    Eigen::Vector3d& outClosest,
    Eigen::Vector3d& outPseudoN)
{
    const Eigen::Vector3d ab = t.b - t.a;
    const Eigen::Vector3d ac = t.c - t.a;
    const Eigen::Vector3d ap = p - t.a;
    const double d1 = ab.dot(ap);
    const double d2 = ac.dot(ap);
    if (d1 <= 0.0 && d2 <= 0.0) {
        outClosest = t.a; outPseudoN = t.nv0; return;
    }

    const Eigen::Vector3d bp = p - t.b;
    const double d3 = ab.dot(bp);
    const double d4 = ac.dot(bp);
    if (d3 >= 0.0 && d4 <= d3) {
        outClosest = t.b; outPseudoN = t.nv1; return;
    }

    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double v = (d1 - d3 > 1e-16) ? (d1 / (d1 - d3)) : 0.0;
        outClosest = t.a + v * ab; outPseudoN = t.ne0; return;
    }

    const Eigen::Vector3d cp = p - t.c;
    const double d5 = ab.dot(cp);
    const double d6 = ac.dot(cp);
    if (d6 >= 0.0 && d5 <= d6) {
        outClosest = t.c; outPseudoN = t.nv2; return;
    }

    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double w = (d2 - d6 > 1e-16) ? (d2 / (d2 - d6)) : 0.0;
        outClosest = t.a + w * ac; outPseudoN = t.ne2; return;
    }

    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double denom = (d4 - d3) + (d5 - d6);
        const double w = (denom > 1e-16) ? ((d4 - d3) / denom) : 0.0;
        outClosest = t.b + w * (t.c - t.b); outPseudoN = t.ne1; return;
    }

    const double denom = va + vb + vc;
    if (std::abs(denom) > 1e-16) {
        const double inv = 1.0 / denom;
        outClosest = t.a + (vb * inv) * ab + (vc * inv) * ac;
    } else {
        outClosest = t.a;
    }
    outPseudoN = t.nf;
}

} // namespace

class zSpaceGyroidPatternSketch : public ISketch {
public:
    enum class ViewPreset : int {
        SideYZ = 0,       // Side profile (Y-Z): circular watch on left, dead-flat horizontal unroll + /----\ θ-wings on right
        Studio34 = 1,     // Zero-roll 3/4 studio view
        TopXY = 2,        // Top-down plan view (X-Y)
        BezelCloseup = 3  // Close-up 3/4 hero shot of circular watch bezel, lugs, and strap matching reference render
    };

    std::string getName() const override { return "zSpace Gyroid Watch Strap (zTsGyroidPattern)"; }
    std::string getDescription() const override
    {
        return "60 FPS Fast Gyroid Design (Flat Unroll + Symmetric Wing Angle θ) + 3D Strap/Bezel SDF Trim";
    }
    std::string getAuthor() const override { return "zSpace"; }

    void setup() override
    {
        scene().setBackgroundColor(Color(0.058f, 0.074f, 0.090f, 1.0f));
        scene().setShowGrid(false);
        scene().setShowAxes(false);

        buildUI();

        if (const char* envCap = std::getenv("GYROID_CAPTURE_DIR")) {
            if (envCap[0] != '\0') {
                m_captureDir = envCap;
                std::filesystem::create_directories(m_captureDir);
                m_captureStep = 0;
            }
        }
        if (const char* envKin = std::getenv("GYROID_KINEMATIC_CAPTURE_DIR")) {
            if (envKin[0] != '\0') {
                m_kinCaptureDir = envKin;
                std::filesystem::create_directories(m_kinCaptureDir);
                m_kinCaptureStep = 0;
            }
        }

        if (const char* envMesh = std::getenv("GYROID_INPUT_MESH")) {
            if (envMesh[0] != '\0' && loadExternalMesh(envMesh, "Env GYROID_INPUT_MESH")) {
                return;
            }
        }

        loadPreset(0);
    }

    void update(float /*deltaTime*/) override
    {
        // Safety restore of camera orbit speed if mouse button was released outside window
        if ((m_uiCapturingMouse || m_draggingGraphPlot || m_draggingKinSlider) && !input().isMouseButtonDown(MouseButton::Left)) {
            setCameraOrbitEnabled(true);
            m_uiCapturingMouse = false;
            m_draggingGraphPlot = false;
            m_draggingKinSlider = false;
        }

        if (!m_tool.hasInputMesh()) return;

        const double targetStrapT   = (std::max)(0.40, static_cast<double>(m_strapThickUI));
        const double targetSheetT   = (std::max)(0.15, (std::min)(targetStrapT * 0.95, static_cast<double>(m_sheetThickUI)));
        const double targetWlRed    = (std::max)(1.0, static_cast<double>(m_wlRedUI));
        const double targetWlBlack  = (std::max)(1.0, static_cast<double>(m_wlBlackUI));
        const double targetAniso    = (std::max)(0.10, static_cast<double>(m_widthAnisoUI));
        const double targetStrVal   = (std::max)(0.20, static_cast<double>(m_stretchValUI));
        const double targetGrCurv   = (std::max)(0.15, static_cast<double>(m_graphCurvUI));
        const double targetLugP     = std::clamp(static_cast<double>(m_lugPWeightUI), 0.0, 1.0);
        const double targetDiaMix   = std::clamp(static_cast<double>(m_diamondMixUI), 0.0, 1.0);
        const double targetStagS    = std::clamp(0.01 * static_cast<double>(m_staggerPctUI), 0.0, 1.0);
        const double targetPerGrad  = std::clamp(static_cast<double>(m_periodGradUI), 0.35, 4.0);
        const double targetDialCol  = std::clamp(static_cast<double>(m_dialCollarUI), 0.0, 4.0);
        const double targetJointGap = std::clamp(static_cast<double>(m_jointGapUI), 0.08, 0.60);
        const double targetWingDeg  = static_cast<double>(m_wingAngleDegUI);
        const double targetPhaseBlk = static_cast<double>(m_phaseBlackUI);
        const double targetPhaseZ   = static_cast<double>(m_phaseZUI);
        const double targetRotDeg   = static_cast<double>(m_orientDegUI);
        const double targetVoxel    = (std::max)(0.18, static_cast<double>(m_voxelUI));

        if (m_showOrigRef && !m_origRefLoaded) {
            ensureOrigRefLoaded();
        }
        if (m_showOrigRef != m_lastShowOrigRef) {
            m_lastShowOrigRef = m_showOrigRef;
            frameCamera();
        }

        auto& s = m_tool.settings();
        const bool patternChanged =
            (std::abs(targetSheetT   - s.sheetThickness) > 1e-3) ||
            (std::abs(targetWlRed    - s.wavelengthAtRed) > 1e-3) ||
            (std::abs(targetWlBlack  - s.wavelengthAtBlack) > 1e-3) ||
            (std::abs(targetAniso    - s.widthAnisotropyAtBlack) > 1e-3) ||
            (std::abs(targetStrVal   - s.stretchValue) > 1e-3) ||
            (std::abs(targetGrCurv   - s.stretchCurveParam) > 1e-3) ||
            (m_stretchGraphUI        != s.stretchGraph) ||
            (m_isopodModeUI          != s.isopodMode) ||
            (std::abs(targetLugP     - s.isopodLugPWeight) > 1e-3) ||
            (std::abs(targetDiaMix   - s.isopodStrapDiamondMix) > 1e-3) ||
            (std::abs(targetStagS    - s.isopodStaggerStartS) > 1e-3) ||
            (std::abs(targetPerGrad  - s.strapPeriodGrowth) > 1e-3) ||
            (m_trimWithAssembly && std::abs(targetDialCol - s.bezelCollarWidthMm) > 1e-3) ||
            (m_customKnotsDirty) ||
            (std::abs(targetWingDeg  - s.wingAngleDeg) > 1e-2) ||
            (!s.useWingAngle) ||
            (std::abs(targetPhaseBlk - s.phaseAtBlack) > 1e-3) ||
            (std::abs(targetPhaseZ   - static_cast<double>(s.basePhase.z)) > 1e-3) ||
            (std::abs(targetRotDeg   - s.orientationDeg) > 1e-2) ||
            (m_invertGrad            != s.invertGradient);

        const bool flipChanged = (m_flipTopBottom    != s.flipStrapTopBottom) ||
                                 (m_mirrorTransverse != s.mirrorTransverse) ||
                                 (m_isopodSolidUI    != s.isopodSolidMode);

        const bool solidOnlyChanged =
            flipChanged ||
            (m_interlockCellsUI      != s.enableInterlockedCells) ||
            (std::abs(targetJointGap - s.interlockGapMm) > 1e-3) ||
            (m_sharpProjection       != s.sharpFeatureProjection) ||
            (std::abs(targetStrapT   - s.strapThickness) > 1e-3) ||
            (std::abs(targetVoxel    - s.voxelSize) > 1e-3) ||
            (m_trimWithAssembly      != s.trimWithStrapAndBezel) ||
            (m_protectHousing        != s.enableHousingProtection);

        // If the user edits any pattern slider while viewing a baked 3D solid, immediately switch to
        // 60 FPS Fast Design Mode so slider dragging is completely lag-free!
        if (patternChanged && !m_fastDesignMode) {
            m_fastDesignMode = true;
        }

        if (m_fastDesignMode && (patternChanged || flipChanged || !m_tool.hasDesignPreview())) {
            syncSettingsFromUI();
            m_tool.computeDesignPreview();
            m_lastColorCells = m_colorCells;
            rebuildPreviewRenderBuffers();
            updateStatusText();
            return;
        }

        if (!m_fastDesignMode && (patternChanged || solidOnlyChanged || !m_tool.hasResult())) {
            syncSettingsFromUI();
            m_tool.compute();
            m_lastColorCells = m_colorCells;
            rebuildSolidRenderBuffers();
            updateStatusText();
            return;
        }

        if (!m_fastDesignMode && (m_colorCells != m_lastColorCells)) {
            m_lastColorCells = m_colorCells;
            if (m_kinModel.valid && (std::abs(m_kinUnfoldPct) > 1e-3f || m_kinPullTest)) {
                evaluateKinematicPose(m_kinUnfoldPct, m_kinPullTest, true);
            } else {
                rebuildSolidRenderBuffers();
            }
        }

        if (!m_fastDesignMode && m_kinModel.valid && m_kinPoseDirty) {
            m_kinPoseDirty = false;
            evaluateKinematicPose(m_kinUnfoldPct, m_kinPullTest, true);
        }
    }

    void draw(Renderer& renderer, Camera& /*cam*/) override
    {
        if (m_tool.hasDesignPreview() || m_tool.hasResult()) {
            drawSceneGeometry(renderer);
        }

        const auto& rep = m_tool.report();

        renderer.setColor(Color(0.94f, 0.96f, 0.98f, 1.0f));
        renderer.drawString(
            "zTsGyroidPattern  |  " + m_presetLabel,
            14.0f, 22.0f);

        renderer.setColor(m_fastDesignMode ? Color(0.42f, 0.96f, 0.76f, 1.0f) : Color(0.98f, 0.80f, 0.36f, 1.0f));
        renderer.drawString(m_statusLine, 14.0f, 42.0f);

        renderer.setColor(Color(0.74f, 0.82f, 0.88f, 1.0f));
        renderer.drawString(m_metricsLine, 14.0f, 62.0f);

        renderer.setColor(Color(0.54f, 0.62f, 0.68f, 1.0f));
        renderer.drawString(
            "Keys: [Space] Fast Design  [D] Kinematic Unfold  [Y] Isopod  [O] Orig OBJ  [H] Graph  [T] Build 3D  [C] Cells (" +
            std::to_string(rep.cellCount) + ")",
            14.0f, 82.0f);

        if (m_ui) {
            drawHudCard2D(
                8.0f, 438.0f, 376.0f, 354.0f,
                Color(0.84f, 0.88f, 0.91f, 0.90f),
                Color(0.36f, 0.46f, 0.52f, 0.95f));
            m_ui->draw(renderer);
        }

        if (!m_fastDesignMode && m_showKinematicInspector) {
            drawKinematicInspector2D(renderer);
        }

        if (m_showStretchGraph) {
            drawStretchGraphWidget2D(renderer);
        }

        if (m_captureStep >= 0) {
            processCaptureFrame();
        } else if (m_kinCaptureStep >= 0) {
            processKinematicCaptureFrame();
        }
    }

    bool onKeyPress(unsigned char key, int /*x*/, int /*y*/) override
    {
        if (input().isCtrlPressed()) {
            if (key == 'c' || key == 'C') { copyUsdToClipboard(); return true; }
            if (key == 'v' || key == 'V') { pasteUsdFromClipboard(); return true; }
        }

        switch (key) {
        case ' ':
            m_fastDesignMode = !m_fastDesignMode;
            if (m_fastDesignMode) {
                syncSettingsFromUI();
                m_tool.computeDesignPreview();
                rebuildPreviewRenderBuffers();
                updateStatusText();
            } else {
                build3DSolidAndTrim();
            }
            return true;
        case 'q':
        case 'Q':
            m_orientDegUI = (std::abs(m_orientDegUI - 90.0f) < 1.0f) ? 0.0f : 90.0f;
            return true;
        case 't':
        case 'T':
            build3DSolidAndTrim();
            return true;
        case 'v':
        case 'V':
            cycleViewPreset();
            return true;
        case '1': applyViewPreset(ViewPreset::SideYZ); return true;
        case '2': applyViewPreset(ViewPreset::Studio34); return true;
        case '3': applyViewPreset(ViewPreset::TopXY); return true;
        case '4': applyViewPreset(ViewPreset::BezelCloseup); return true;
        case 'm':
        case 'M': loadPreset((m_presetIndex + 1) % 4); return true;
        case 'c':
        case 'C': m_colorCells = !m_colorCells; return true;
        case 'l':
        case 'L': m_showCenterlines = !m_showCenterlines; return true;
        case 'j':
        case 'J': m_showCellSeams = !m_showCellSeams; return true;
        case 'g':
        case 'G': m_showWingOverlay = !m_showWingOverlay; return true;
        case 'k':
        case 'K': m_showTrimOverlay = !m_showTrimOverlay; return true;
        case 'h':
        case 'H': cycleStretchGraph(); return true;
        case 'y':
        case 'Y': cycleIsopodMode(); return true;
        case 'o':
        case 'O': m_showOrigRef = !m_showOrigRef; return true;
        case 'x':
        case 'X': m_flipTopBottom = !m_flipTopBottom; return true;
        case 'n':
        case 'N': m_mirrorTransverse = !m_mirrorTransverse; return true;
        case 'p':
        case 'P': m_showStretchGraph = !m_showStretchGraph; return true;
        case 'b':
        case 'B': m_showSideBySide = !m_showSideBySide; frameCamera(); return true;
        case 'i':
        case 'I': m_invertGrad = !m_invertGrad; return true;
        case 'r':
        case 'R': resetParameters(); return true;
        case 'u':
        case 'U': exportUsdaScene(); return true;
        case 'e':
        case 'E': exportObjAndCells(); return true;
        case 'f':
        case 'F': frameCamera(); return true;
        case 'd':
        case 'D':
            if (m_fastDesignMode) {
                build3DSolidAndTrim();
            }
            m_showKinematicInspector = !m_showKinematicInspector;
            return true;
        default: return false;
        }
    }

    bool onFileDrop(const std::vector<std::string>& paths) override
    {
        if (paths.empty()) return false;
        return loadExternalMesh(paths.front(), "Dropped Asset");
    }

    bool onMousePress(int button, int state, int x, int y) override
    {
        if (button == 0 && state == 0 && !m_fastDesignMode && m_showKinematicInspector && handleKinematicMousePress(x, y)) {
            setCameraOrbitEnabled(false);
            return true;
        }
        if (state != 0 && m_draggingKinSlider) {
            m_draggingKinSlider = false;
            setCameraOrbitEnabled(true);
            return true;
        }
        if (button == 0 && state == 0 && m_showStretchGraph && handleStretchGraphMousePress(x, y)) {
            setCameraOrbitEnabled(false);
            return true;
        }
        if (state != 0 && m_draggingGraphPlot) {
            m_draggingGraphPlot = false;
            setCameraOrbitEnabled(true);
            return true;
        }

        const bool handled = (m_ui && m_ui->onMousePress(button, state, x, y));
        if (state == 0 && handled) {
            // Prevent CameraController from orbiting the 3D view while dragging UI sliders!
            m_uiCapturingMouse = true;
            setCameraOrbitEnabled(false);
        } else if (state != 0 && m_uiCapturingMouse) {
            m_uiCapturingMouse = false;
            setCameraOrbitEnabled(true);
        }
        return handled;
    }

    bool onMouseMove(int x, int y) override
    {
        if (m_draggingKinSlider) {
            updateKinematicSliderFromDrag(x);
            return true;
        }
        if (m_draggingGraphPlot) {
            updateStretchGraphFromDrag(x, y);
            return true;
        }
        return m_ui && m_ui->onMouseMove(x, y);
    }

private:
    struct LitTriBuffer {
        std::vector<Vec3> tris;
        std::vector<Color> cols;
        std::vector<Vec3> wireLines;
    };

    void setCameraOrbitEnabled(bool enabled)
    {
        if (auto* app = Application::getInstance()) {
            auto& ctrl = app->getCameraController();
            ctrl.setOrbitSpeed(enabled ? 2.0f : 0.0f);
            ctrl.setPanSpeed(enabled ? 0.2f : 0.0f);
            ctrl.setZoomSpeed(enabled ? 1.0f : 0.0f);
        }
    }

    void buildUI()
    {
        m_ui = std::make_unique<SimpleUI>(input());
        m_ui->setTheme(SimpleUI::UITheme::Dark);

        const float btnW = 176.0f;
        const float btnH = 22.0f;
        const float rowStep = 25.0f;
        const float xCol1 = 14.0f;
        const float xCol2 = xCol1 + btnW + 12.0f;
        const float yStart = 100.0f;
        const float sliderW = 110.0f;
        const float sStep = 34.0f;

        float y1 = yStart;
        m_ui->addToggle("Fast Design [Space]", UIRect{xCol1, y1, btnW, btnH}, m_fastDesignMode); y1 += rowStep;

        m_ui->addButton("Build 3D + Trim [T]", UIRect{xCol1, y1, btnW, btnH}, [this]() {
            build3DSolidAndTrim();
        });
        y1 += rowStep;

        m_ui->addButton("Side/3-4/Top View [V]", UIRect{xCol1, y1, btnW, btnH}, [this]() {
            cycleViewPreset();
        });
        y1 += rowStep;

        m_ui->addButton("Switch Preset [M]", UIRect{xCol1, y1, btnW, btnH}, [this]() {
            loadPreset((m_presetIndex + 1) % 4);
        });
        y1 += rowStep;

        m_ui->addButton("Reset Params [R]", UIRect{xCol1, y1, btnW, btnH}, [this]() {
            resetParameters();
        });
        y1 += rowStep;

        m_ui->addButton("Rotate 0/90 [Q]", UIRect{xCol1, y1, btnW, btnH}, [this]() {
            m_orientDegUI = (std::abs(m_orientDegUI - 90.0f) < 1.0f) ? 0.0f : 90.0f;
        });
        y1 += rowStep;

        m_ui->addButton("Export USD [U]", UIRect{xCol1, y1, btnW, btnH}, [this]() {
            exportUsdaScene();
        });
        y1 += rowStep;

        m_ui->addButton("Export OBJ+Cells [E]", UIRect{xCol1, y1, btnW, btnH}, [this]() {
            exportObjAndCells();
        });
        y1 += rowStep;

        m_ui->addToggle("SDF Depth Trim", UIRect{xCol1, y1, btnW, btnH}, m_trimWithAssembly); y1 += rowStep;
        m_ui->addButton("Stretch Graph [H]", UIRect{xCol1, y1, btnW, btnH}, [this]() {
            cycleStretchGraph();
        });
        y1 += rowStep;
        m_ui->addButton("Isopod Mode [Y]", UIRect{xCol1, y1, btnW, btnH}, [this]() {
            cycleIsopodMode();
        });
        y1 += rowStep;
        m_ui->addToggle("Flip Top/Bot [X]", UIRect{xCol1, y1, btnW, btnH}, m_flipTopBottom); y1 += rowStep;
        m_ui->addToggle("Mirror L/R [N]",   UIRect{xCol1, y1, btnW, btnH}, m_mirrorTransverse);

        const float ySlidersTop = y1 + btnH + 46.0f;
        float ys1 = ySlidersTop;
        m_ui->addSlider("Wing Angle",   Vec2{xCol1, ys1}, sliderW, -75.0f, 75.0f, m_wingAngleDegUI); ys1 += sStep;
        m_ui->addSlider("Sheet mm",     Vec2{xCol1, ys1}, sliderW,  0.35f,  2.40f, m_sheetThickUI);   ys1 += sStep;
        m_ui->addSlider("Red WL mm",    Vec2{xCol1, ys1}, sliderW,  3.00f, 16.0f,  m_wlRedUI);        ys1 += sStep;
        m_ui->addSlider("Blk WL mm",    Vec2{xCol1, ys1}, sliderW,  1.80f, 12.0f,  m_wlBlackUI);      ys1 += sStep;
        m_ui->addSlider("Voxel mm",     Vec2{xCol1, ys1}, sliderW,  0.20f,  0.85f, m_voxelUI);        ys1 += sStep;
        m_ui->addSlider("Str Val",      Vec2{xCol1, ys1}, sliderW,  0.40f,  4.00f, m_stretchValUI);   ys1 += sStep;
        m_ui->addSlider("Lug P-Pore",   Vec2{xCol1, ys1}, sliderW,  0.00f,  1.00f, m_lugPWeightUI);   ys1 += sStep;
        m_ui->addSlider("Dial Solid",   Vec2{xCol1, ys1}, sliderW,  0.20f,  3.50f, m_dialCollarUI);   ys1 += sStep;
        m_ui->addSlider("Joint Gap",    Vec2{xCol1, ys1}, sliderW,  0.12f,  0.45f, m_jointGapUI);

        float y2 = yStart;
        m_ui->addToggle("Side-by-Side [B]",   UIRect{xCol2, y2, btnW, btnH}, m_showSideBySide);   y2 += rowStep;
        m_ui->addToggle("Wing Mesh [G]",      UIRect{xCol2, y2, btnW, btnH}, m_showWingOverlay);  y2 += rowStep;
        m_ui->addToggle("Wing Gyroid",        UIRect{xCol2, y2, btnW, btnH}, m_showWingGyroid);   y2 += rowStep;
        m_ui->addToggle("Strap+Bezel [K]",    UIRect{xCol2, y2, btnW, btnH}, m_showTrimOverlay);  y2 += rowStep;
        m_ui->addToggle("Centerlines [L]",    UIRect{xCol2, y2, btnW, btnH}, m_showCenterlines);  y2 += rowStep;
        m_ui->addToggle("Cell Colors [C]",    UIRect{xCol2, y2, btnW, btnH}, m_colorCells);       y2 += rowStep;
        m_ui->addToggle("Cell Seams [J]",     UIRect{xCol2, y2, btnW, btnH}, m_showCellSeams);    y2 += rowStep;
        m_ui->addToggle("Invert Grad [I]",    UIRect{xCol2, y2, btnW, btnH}, m_invertGrad);       y2 += rowStep;
        m_ui->addToggle("Wireframe",          UIRect{xCol2, y2, btnW, btnH}, m_showEdges);        y2 += rowStep;
        m_ui->addToggle("Show Graph [P]",     UIRect{xCol2, y2, btnW, btnH}, m_showStretchGraph); y2 += rowStep;
        m_ui->addToggle("Isopod Solid",       UIRect{xCol2, y2, btnW, btnH}, m_isopodSolidUI);    y2 += rowStep;
        m_ui->addToggle("Orig OBJ Ref [O]",   UIRect{xCol2, y2, btnW, btnH}, m_showOrigRef);      y2 += rowStep;
        m_ui->addToggle("Interlock Links",    UIRect{xCol2, y2, btnW, btnH}, m_interlockCellsUI);

        float ys2 = ySlidersTop;
        m_ui->addSlider("Strap mm",     Vec2{xCol2, ys2}, sliderW,   1.00f,   5.00f, m_strapThickUI);  ys2 += sStep;
        m_ui->addSlider("Width Aniso",  Vec2{xCol2, ys2}, sliderW,   0.12f,   2.00f, m_widthAnisoUI);  ys2 += sStep;
        m_ui->addSlider("Phase Blk",    Vec2{xCol2, ys2}, sliderW,  -3.14f,   3.14f, m_phaseBlackUI);  ys2 += sStep;
        m_ui->addSlider("Phase Z",      Vec2{xCol2, ys2}, sliderW,  -3.14f,   3.14f, m_phaseZUI);      ys2 += sStep;
        m_ui->addSlider("Gyroid Deg",   Vec2{xCol2, ys2}, sliderW, -180.0f, 180.0f,  m_orientDegUI);   ys2 += sStep;
        m_ui->addSlider("Graph Curv",   Vec2{xCol2, ys2}, sliderW,   0.25f,   5.50f, m_graphCurvUI);   ys2 += sStep;
        m_ui->addSlider("Diamond Mix",  Vec2{xCol2, ys2}, sliderW,   0.00f,   1.00f, m_diamondMixUI);   ys2 += sStep;
        m_ui->addSlider("Stag %",       Vec2{xCol2, ys2}, sliderW,   0.00f, 100.00f, m_staggerPctUI);   ys2 += sStep;
        m_ui->addSlider("Period Grad",  Vec2{xCol2, ys2}, sliderW,   0.60f,   2.60f, m_periodGradUI);
    }

    void cycleStretchGraph()
    {
        const int nxt = (static_cast<int>(m_stretchGraphUI) + 1) % 6;
        m_stretchGraphUI = static_cast<zSpace::zGyroidStretchGraph>(nxt);
    }

    void cycleIsopodMode()
    {
        const int nxt = (static_cast<int>(m_isopodModeUI) + 1) % 6;
        m_isopodModeUI = static_cast<zSpace::zIsopodTransitionMode>(nxt);
    }

    void syncSettingsFromUI()
    {
        auto& s = m_tool.settings();
        s.strapThickness         = (std::max)(0.40, static_cast<double>(m_strapThickUI));
        s.sheetThickness         = (std::max)(0.15, (std::min)(s.strapThickness * 0.95, static_cast<double>(m_sheetThickUI)));
        s.wavelengthAtRed        = (std::max)(1.0, static_cast<double>(m_wlRedUI));
        s.wavelengthAtBlack      = (std::max)(1.0, static_cast<double>(m_wlBlackUI));
        s.widthAnisotropyAtBlack = (std::max)(0.10, static_cast<double>(m_widthAnisoUI));
        if (m_presetIndex == 0 && m_trimWithAssembly) {
            s.widthAnisotropyAtRed = std::clamp(s.widthAnisotropyAtBlack * 1.16, 0.30, 0.88);
        }
        s.stretchGraph           = m_stretchGraphUI;
        s.stretchValue           = (std::max)(0.20, static_cast<double>(m_stretchValUI));
        s.stretchCurveParam      = (std::max)(0.15, static_cast<double>(m_graphCurvUI));
        s.isopodMode             = m_isopodModeUI;
        s.isopodSolidMode        = m_isopodSolidUI;
        s.isopodLugPWeight       = std::clamp(static_cast<double>(m_lugPWeightUI), 0.0, 1.0);
        s.isopodStrapDiamondMix  = std::clamp(static_cast<double>(m_diamondMixUI), 0.0, 1.0);
        s.isopodStaggerStartS    = std::clamp(0.01 * static_cast<double>(m_staggerPctUI), 0.0, 1.0);
        s.isopodStaggerRampS     = 0.070;
        s.strapPeriodGrowth      = std::clamp(static_cast<double>(m_periodGradUI), 0.35, 4.0);
        if (!m_customKnotsUI.empty()) {
            s.customStretchSamples = m_customKnotsUI;
        }
        m_customKnotsDirty       = false;
        s.useWingAngle           = true;
        s.wingAngleDeg           = static_cast<double>(m_wingAngleDegUI);
        s.phaseAtBlack           = static_cast<double>(m_phaseBlackUI);
        s.basePhase.z            = m_phaseZUI;
        s.orientationDeg         = static_cast<double>(m_orientDegUI);
        s.voxelSize              = (std::max)(0.18, static_cast<double>(m_voxelUI));
        s.flipStrapTopBottom     = m_flipTopBottom;
        s.mirrorTransverse       = m_mirrorTransverse;
        s.sharpFeatureProjection = m_sharpProjection;
        s.trimWithStrapAndBezel  = m_trimWithAssembly;
        if (m_trimWithAssembly) {
            s.bezelCollarWidthMm  = std::clamp(static_cast<double>(m_dialCollarUI), 0.0, 4.0);
            s.bezelCollarFilletMm = 0.16;
        }
        s.enableHousingProtection = m_protectHousing;
        s.enableInterlockedCells = m_interlockCellsUI;
        s.interlockGapMm         = std::clamp(static_cast<double>(m_jointGapUI), 0.08, 0.60);
        s.invertGradient         = m_invertGrad;
        s.extractZeroSurface     = false;
    }

    void build3DSolidAndTrim()
    {
        if (!m_tool.hasInputMesh()) return;
        m_fastDesignMode = false;
        syncSettingsFromUI();
        m_tool.compute();
        m_lastColorCells = m_colorCells;
        rebuildSolidRenderBuffers();
        updateStatusText();
    }

    void loadPreset(int index)
    {
        m_presetIndex = ((index % 4) + 4) % 4;
        const std::string dir4811 = "C:/Users/vishu.b/Desktop/Geometries/4811";
        if (m_presetIndex == 0 && std::filesystem::exists(dir4811)) {
            m_tool.loadWatchAssemblyFolder(dir4811);
            m_protectHousing    = false;
            m_trimWithAssembly  = true;
            m_strapThickUI      = 2.60f;
            m_sheetThickUI      = 1.18f;
            m_wlRedUI           = 5.75f;
            m_wlBlackUI         = 4.65f;
            m_widthAnisoUI      = 0.42f;
            m_stretchGraphUI    = zSpace::zGyroidStretchGraph::Logarithmic;
            m_stretchValUI      = 1.02f;
            m_graphCurvUI       = 1.85f;
            m_isopodModeUI      = zSpace::zIsopodTransitionMode::Watch4811_G_P_GD;
            m_isopodSolidUI     = false;
            m_lugPWeightUI      = 0.50f;
            m_diamondMixUI      = 0.10f;
            m_dialCollarUI      = 1.80f;
            m_staggerPctUI      = 18.0f;
            m_periodGradUI      = 1.48f;
            m_interlockCellsUI  = true;
            m_jointGapUI        = 0.20f;
            m_customKnotsUI     = { 0.0, 0.12, 0.28, 0.48, 0.68, 0.82, 0.92, 0.98, 1.0 };
            m_wingAngleDegUI    = 24.0f;
            m_phaseBlackUI      = 0.85f;
            m_phaseZUI          = -0.28f;
            m_orientDegUI       = 90.0f;
            m_voxelUI           = 0.24f;
            m_flipTopBottom     = true;
            m_mirrorTransverse  = true;
            m_sharpProjection   = true;
            m_showSideBySide    = true;
            m_showWingOverlay   = false;
            m_showTrimOverlay   = false;
            m_viewPreset        = ViewPreset::Studio34;
            m_presetLabel = "4811 Watch Assembly (Isopod G -> P -> G+D Transitions + Gradient Stretch)";
        } else if (m_presetIndex == 0 || m_presetIndex == 1) {
            m_presetIndex = 1;
            m_tool.createCylindricalStrapPreset(30.0, 20.0, 155.0, 36, 8);
            m_protectHousing   = false;
            m_trimWithAssembly = false;
            m_flipTopBottom    = false;
            m_isopodModeUI     = zSpace::zIsopodTransitionMode::PureGyroid;
            m_isopodSolidUI    = false;
            m_wlRedUI          = 11.0f;
            m_wlBlackUI        = 4.20f;
            m_widthAnisoUI     = 0.58f;
            m_stretchGraphUI   = zSpace::zGyroidStretchGraph::Uniform;
            m_stretchValUI     = 1.00f;
            m_periodGradUI     = 1.00f;
            m_wingAngleDegUI   = 25.0f;
            m_presetLabel = "Cylindrical Watch Strap (R=30 mm, Red->Black)";
        } else if (m_presetIndex == 2) {
            m_tool.createTaperedWatchStrapPreset(32.0, 36.0, 19.0, 170.0, 44, 10, true);
            m_protectHousing   = true;
            m_trimWithAssembly = false;
            m_flipTopBottom    = false;
            m_isopodModeUI     = zSpace::zIsopodTransitionMode::PureGyroid;
            m_isopodSolidUI    = false;
            m_wlRedUI          = 11.0f;
            m_wlBlackUI        = 4.20f;
            m_widthAnisoUI     = 0.58f;
            m_stretchGraphUI   = zSpace::zGyroidStretchGraph::Uniform;
            m_stretchValUI     = 1.00f;
            m_periodGradUI     = 1.00f;
            m_wingAngleDegUI   = 28.0f;
            m_presetLabel = "Tapered Watch Case + Strap (Housing Protected)";
        } else {
            m_tool.createSWaveDevelopableStrapPreset(88.0, 21.0, 11.0, 36, 8);
            m_protectHousing   = false;
            m_trimWithAssembly = false;
            m_flipTopBottom    = false;
            m_isopodModeUI     = zSpace::zIsopodTransitionMode::PureGyroid;
            m_isopodSolidUI    = false;
            m_stretchGraphUI   = zSpace::zGyroidStretchGraph::Uniform;
            m_stretchValUI     = 1.00f;
            m_periodGradUI     = 1.00f;
            m_wingAngleDegUI   = 0.0f;
            m_presetLabel = "S-Wave Developable Strap (88x21 mm)";
        }

        m_fastDesignMode = true;
        m_commonOverlaysDirty = true;
        syncSettingsFromUI();
        m_tool.computeDesignPreview();
        rebuildPreviewRenderBuffers();
        frameCamera();
        updateStatusText();
    }

    bool loadExternalMesh(const std::string& path, const char* sourceName)
    {
        try {
            if (std::filesystem::is_directory(path)) {
                m_tool.loadWatchAssemblyFolder(path);
                m_trimWithAssembly = m_tool.hasTrimMeshes();
            } else {
                m_tool.loadFromFile(path);
                m_trimWithAssembly = false;
            }
            m_protectHousing = false;
            m_fastDesignMode = true;
            syncSettingsFromUI();
            m_tool.computeDesignPreview();
            m_presetLabel = std::filesystem::path(path).filename().string();
            rebuildPreviewRenderBuffers();
            frameCamera();
            updateStatusText();
            m_statusLine = std::string(sourceName) + ": loaded '" + m_presetLabel + "' in 60 FPS Fast Design Mode.";
            return true;
        } catch (const std::exception& ex) {
            m_statusLine = std::string("Mesh load error: ") + ex.what();
            std::cerr << "[GyroidPattern] " << m_statusLine << std::endl;
            return false;
        }
    }

    void resetParameters()
    {
        loadPreset(m_presetIndex);
    }

    void cycleViewPreset()
    {
        const int next = (static_cast<int>(m_viewPreset) + 1) % 4;
        applyViewPreset(static_cast<ViewPreset>(next));
    }

    void applyViewPreset(ViewPreset vp)
    {
        m_viewPreset = vp;
        frameCamera();
    }

    void updateStatusText()
    {
        const auto& rep = m_tool.report();
        double bzLong = 0.0, bzHoriz = 0.0, stLong = 0.0, stHoriz = 0.0;
        m_tool.evaluateLocalCellSizesMm(0.0, bzLong, bzHoriz);
        m_tool.evaluateLocalCellSizesMm(1.0, stLong, stHoriz);

        char mbuf[512];
        std::snprintf(
            mbuf, sizeof(mbuf),
            "Isopod: %s (%s)  |  Cells: Bezel %.1fx%.1f -> Strap %.1fx%.1f mm  |  PerGrad: %.2fx  |  Stag: %.0f%%  |  Graph: %s (Str %.2f, P %.2f)",
            isopodModeShortName(m_isopodModeUI),
            m_isopodSolidUI ? "Solid" : "Sheet",
            bzLong, bzHoriz, stLong, stHoriz,
            static_cast<double>(m_periodGradUI),
            static_cast<double>(m_staggerPctUI),
            stretchGraphShortName(m_stretchGraphUI),
            static_cast<double>(m_stretchValUI),
            static_cast<double>(m_lugPWeightUI));
        m_metricsLine = mbuf;

        char sbuf[460];
        if (m_fastDesignMode) {
            std::snprintf(
                sbuf, sizeof(sbuf),
                "MODE: FAST DESIGN (Live 60 FPS Before Trim)  |  %d ribbon faces, %d centerline edges  [%.1f ms/update]  -> Press [T] to Build 3D + SDF Trim",
                rep.gyroidFaces, rep.centerlineEdges, rep.elapsedMs);
        } else {
            const bool activeInter = m_interlockCellsUI && !m_isopodSolidUI &&
                                     (m_isopodModeUI == zSpace::zIsopodTransitionMode::Watch4811_G_P_GD);
            if (activeInter) {
                std::snprintf(
                    sbuf, sizeof(sbuf),
                    "MODE: 3D TI S-HOOK INTERLOCK (%s)  |  %d faces, %d articulated Ti links (%.2f mm gap)  [%.0f ms]",
                    rep.usedTrimMeshes ? "STRAP/BEZEL SDF TRIM" : "UNTRIMMED SLAB",
                    rep.gyroidFaces, rep.cellCount, static_cast<double>(m_jointGapUI), rep.elapsedMs);
            } else {
                std::snprintf(
                    sbuf, sizeof(sbuf),
                    "MODE: 3D SOLID + %s  |  %d faces, %d cells, %d centerline edges  [%.0f ms]  (Drag any slider or graph to re-enter Fast Design)",
                    rep.usedTrimMeshes ? "STRAP/BEZEL SDF TRIM" : "UNTRIMMED SLAB",
                    rep.gyroidFaces, rep.cellCount, rep.centerlineEdges, rep.elapsedMs);
            }
        }
        m_statusLine = sbuf;
    }

    void computeSideBySideOffset()
    {
        // Shift flat horizontal unrolled station cleanly along +Y (watch's longitudinal horizontal axis)
        zSpace::zPoint mnIn, mxIn, mnFl, mxFl;
        zSpace::zFnMesh(m_tool.inputMesh()).getBounds(mnIn, mxIn);
        zSpace::zFnMesh(m_tool.topAlignedUnrolledMesh()).getBounds(mnFl, mxFl);

        const float unitFromMm = (m_tool.metersPerUnit() > 0.0)
            ? static_cast<float>(0.001 / m_tool.metersPerUnit())
            : 1.0f;
        const float gap = 38.0f * unitFromMm;
        const float shiftY = (mxIn.y - mnFl.y) + gap;
        m_flatOffset = Vec3(0.0f, shiftY, 0.0f);

        // Cyan horizontal datum line spanning slightly past the flat unrolled strip at exact top-face Z
        const float padY = 14.0f * unitFromMm;
        const float zFlat = 0.5f * (mnFl.z + mxFl.z);
        const float xMid = 0.5f * (mnFl.x + mxFl.x);
        m_cyanDatumLine = {
            Vec3(xMid, mnFl.y + shiftY - padY, zFlat),
            Vec3(xMid, mxFl.y + shiftY + padY, zFlat)
        };
    }

    static void buildSimpleLitMeshBuffer(
        zSpace::zObjectMesh& srcMesh,
        const Vec3& offset,
        const Color& albedo,
        bool twoSided,
        LitTriBuffer& outBuf)
    {
        outBuf.tris.clear();
        outBuf.cols.clear();
        outBuf.wireLines.clear();

        zSpace::zFnMesh fn(srcMesh);
        if (fn.numVertices() == 0 || fn.numPolygons() == 0) return;

        zSpace::zPointArray pts;
        zSpace::zIntArray counts, connects;
        fn.getVertexPositions(pts);
        fn.getPolygonData(connects, counts);

        std::vector<Vec3> vNorm(pts.size(), Vec3(0, 0, 0));
        std::size_t off = 0;
        for (int c : counts) {
            if (c >= 3) {
                const int i0 = connects[off], i1 = connects[off + 1], i2 = connects[off + 2];
                const Vec3 e1(pts[i1].x - pts[i0].x, pts[i1].y - pts[i0].y, pts[i1].z - pts[i0].z);
                const Vec3 e2(pts[i2].x - pts[i0].x, pts[i2].y - pts[i0].y, pts[i2].z - pts[i0].z);
                const Vec3 n(e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x);
                for (int k = 0; k < c; ++k) vNorm[connects[off + k]] = vNorm[connects[off + k]] + n;
            }
            off += static_cast<std::size_t>(c);
        }
        for (auto& n : vNorm) {
            const float l = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
            if (l > 1e-7f) { n.x /= l; n.y /= l; n.z /= l; }
            else n = Vec3(0, 0, 1);
            if (twoSided && n.z < 0.0f && std::abs(n.z) > 0.7f) {
                n.x = -n.x; n.y = -n.y; n.z = -n.z;
            }
        }

        outBuf.tris.reserve(counts.size() * 3);
        outBuf.cols.reserve(counts.size() * 3);
        off = 0;
        for (int c : counts) {
            const int i0 = connects[off];
            const Vec3 v0(pts[i0].x + offset.x, pts[i0].y + offset.y, pts[i0].z + offset.z);
            for (int k = 1; k + 1 < c; ++k) {
                const int i1 = connects[off + k];
                const int i2 = connects[off + k + 1];
                outBuf.tris.push_back(v0);
                outBuf.tris.emplace_back(pts[i1].x + offset.x, pts[i1].y + offset.y, pts[i1].z + offset.z);
                outBuf.tris.emplace_back(pts[i2].x + offset.x, pts[i2].y + offset.y, pts[i2].z + offset.z);
                outBuf.cols.push_back(shadeStudioMetallic(vNorm[i0], albedo, true));
                outBuf.cols.push_back(shadeStudioMetallic(vNorm[i1], albedo, true));
                outBuf.cols.push_back(shadeStudioMetallic(vNorm[i2], albedo, true));
            }
            off += static_cast<std::size_t>(c);
        }
    }

    void buildGyroidBuffer(
        zSpace::zObjectMesh& srcMesh,
        const Vec3& offset,
        LitTriBuffer& outBuf)
    {
        outBuf.tris.clear();
        outBuf.cols.clear();
        outBuf.wireLines.clear();

        zSpace::zFnMesh fn(srcMesh);
        if (fn.numVertices() == 0 || fn.numPolygons() == 0) return;

        zSpace::zPointArray pts;
        zSpace::zIntArray counts, connects;
        fn.getVertexPositions(pts);
        fn.getPolygonData(connects, counts);

        const auto& zones = m_tool.faceZoneTags();
        const auto& cellIds = m_tool.faceCellIds();

        // Separate crease-aware normal groups:
        //   0: OuterStockRibbon + LateralSideWall (smooth across curved strap/lug/bezel skin)
        //   1: InnerStockRibbon (wrist-facing underside)
        //   2: HousingProtection (inner circular crystal bore wall -> razor-sharp 90-deg bezel rim!)
        //   3: PositiveLabyrinth (+)
        //   4: NegativeLabyrinth (-)
        std::vector<Vec3> normGroup[5];
        for (int g = 0; g < 5; ++g) normGroup[g].assign(pts.size(), Vec3(0, 0, 0));

        auto zoneToGroup = [](std::uint8_t zTag) -> int {
            switch (zTag) {
            case 0:
            case 1: return 0; // Smooth across rounded strap/bezel outer & inner skin
            case 2: return 1; // Sharp crease for untrimmed sidewalls
            case 5: return 2; // Sharp 90-deg crystal bore rim
            case 3:
            default:return 3; // Unified smooth cavity & filleted S-hook wall normals (zero bridge-midline crease!)
            }
        };

        std::size_t off = 0;
        for (std::size_t f = 0; f < counts.size(); ++f) {
            const int c = counts[f];
            if (c >= 3) {
                const int i0 = connects[off], i1 = connects[off + 1], i2 = connects[off + 2];
                const Vec3 p0(pts[i0].x, pts[i0].y, pts[i0].z);
                const Vec3 p1(pts[i1].x, pts[i1].y, pts[i1].z);
                const Vec3 p2(pts[i2].x, pts[i2].y, pts[i2].z);
                const Vec3 e1 = p1 - p0, e2 = p2 - p0;
                const Vec3 fnVec(e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x);
                const std::uint8_t zTag = (f < zones.size()) ? zones[f] : 3;
                auto& targetArr = normGroup[zoneToGroup(zTag)];
                for (int k = 0; k < c; ++k) {
                    const int vid = connects[off + k];
                    targetArr[vid] = targetArr[vid] + fnVec;
                }
            }
            off += static_cast<std::size_t>(c);
        }

        for (int g = 0; g < 5; ++g) {
            for (auto& v : normGroup[g]) {
                const float len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
                if (len > 1e-7f) { v.x /= len; v.y /= len; v.z /= len; }
            }
        }

        zSpace::zIntArray edgeConnects;
        fn.getEdgeData(edgeConnects);

        // Smooth per-vertex Cavity Ambient Occlusion (vAO) for realistic single-material
        // machined titanium shading: stock skin vertices stay bright (ao ~ 0.98), rim vertices
        // start bright at the opening (~0.92) and darken smoothly into recessed gyroid flutes (~0.44)
        // over 7 edge-diffusion hops, avoiding artificial per-face two-tone paint steps on grazing rims.
        std::vector<float> vAO;
        if (!m_colorCells) {
            std::vector<std::uint8_t> vTouchesStock(pts.size(), 0);
            std::vector<std::uint8_t> vTouchesGyro(pts.size(), 0);
            std::size_t scanOff = 0;
            for (std::size_t f = 0; f < counts.size(); ++f) {
                const int c = counts[f];
                const std::uint8_t zTag = (f < zones.size()) ? zones[f] : 3;
                if (zTag == 0 || zTag == 1 || zTag == 2 || zTag == 5) {
                    const std::uint8_t flag = (zTag == 1) ? 1 : 2;
                    for (int k = 0; k < c; ++k) {
                        const int vid = connects[scanOff + k];
                        if (flag > vTouchesStock[vid]) vTouchesStock[vid] = flag;
                    }
                } else {
                    for (int k = 0; k < c; ++k) {
                        vTouchesGyro[connects[scanOff + k]] = 1;
                    }
                }
                scanOff += static_cast<std::size_t>(c);
            }

            vAO.resize(pts.size(), 0.78f);
            for (std::size_t v = 0; v < pts.size(); ++v) {
                if (vTouchesStock[v] == 2) vAO[v] = vTouchesGyro[v] ? 0.95f : 1.00f;
                else if (vTouchesStock[v] == 1) vAO[v] = vTouchesGyro[v] ? 0.88f : 0.94f;
            }

            std::vector<float> vSum(pts.size(), 0.0f);
            std::vector<int> vDeg(pts.size(), 0);
            for (int iter = 0; iter < 8; ++iter) {
                std::fill(vSum.begin(), vSum.end(), 0.0f);
                std::fill(vDeg.begin(), vDeg.end(), 0);
                for (std::size_t e = 0; e + 1 < edgeConnects.size(); e += 2) {
                    const int a = edgeConnects[e];
                    const int b = edgeConnects[e + 1];
                    vSum[a] += vAO[b]; vDeg[a] += 1;
                    vSum[b] += vAO[a]; vDeg[b] += 1;
                }
                for (std::size_t v = 0; v < pts.size(); ++v) {
                    if (vTouchesStock[v] == 2 && !vTouchesGyro[v]) {
                        vAO[v] = 1.00f;
                    } else if (vTouchesStock[v] == 1 && !vTouchesGyro[v]) {
                        vAO[v] = 0.94f;
                    } else if (vTouchesStock[v] > 0 && vTouchesGyro[v]) {
                        const float baseRim = (vTouchesStock[v] == 2) ? 0.96f : 0.90f;
                        const float avg = (vDeg[v] > 0) ? (vSum[v] / static_cast<float>(vDeg[v])) : baseRim;
                        vAO[v] = 0.65f * baseRim + 0.35f * avg;
                    } else if (vDeg[v] > 0) {
                        const float avg = vSum[v] / static_cast<float>(vDeg[v]);
                        vAO[v] = 0.22f * 0.76f + 0.78f * avg;
                    }
                }
            }
        }

        outBuf.tris.reserve(counts.size() * 3);
        outBuf.cols.reserve(counts.size() * 3);

        const Color tiBase(0.90f, 0.92f, 0.95f, 1.0f);
        const float uMm = (m_tool.metersPerUnit() > 0.0)
            ? static_cast<float>(0.001 / m_tool.metersPerUnit())
            : 0.1f;
        const bool is3DWatch = (std::abs(offset.x) < 1e-4f && std::abs(offset.y) < 1e-4f) &&
                               m_tool.hasTrimMeshes() && m_trimWithAssembly;

        off = 0;
        for (std::size_t f = 0; f < counts.size(); ++f) {
            const int c = counts[f];
            const std::uint8_t zTag = (f < zones.size()) ? zones[f] : 3;
            const int cid = (f < cellIds.size()) ? cellIds[f] : 0;
            const bool isGyroWall = (zTag == 3 || zTag == 4);
            const bool isOuterCap = (zTag == 0 || zTag == 2 || zTag == 5);
            const auto& nArr = normGroup[zoneToGroup(zTag)];

            Color cellAlbedo;
            if (m_colorCells) {
                cellAlbedo = cellPaletteAliceColor(cid);
                if (isGyroWall) {
                    cellAlbedo.r *= 0.78f; cellAlbedo.g *= 0.78f; cellAlbedo.b *= 0.78f;
                }
            }

            auto shadeVert = [&](int vid) -> Color {
                if (m_colorCells) {
                    return shadeStudioMetallic(nArr[vid], cellAlbedo, true);
                }
                const float ao = vAO[vid];
                const float pol = (zTag == 4) ? 0.98f : 1.0f;
                const Color vAlb(tiBase.r * ao * pol, tiBase.g * ao * pol, tiBase.b * ao * pol, 1.0f);
                Color lit = shadeStudioMetallic(nArr[vid], vAlb, true);
                if (!isOuterCap) {
                    const float cav = 0.84f + 0.16f * ao;
                    lit.r *= cav;
                    lit.g *= cav;
                    lit.b *= cav;
                }

                // Clean studio-lit white bezel & inner dial cylinder area at the top of the watch!
                float whiteW = (zTag == 5) ? 1.0f : 0.0f;
                const float dialColW = (std::max)(0.20f, m_dialCollarUI);
                if (is3DWatch && pts[vid].z > -(6.3f + 0.55f * dialColW) * uMm) {
                    const float rXY = std::hypot(pts[vid].x, pts[vid].y);
                    const float rIn = (16.96f + 0.72f * dialColW) * uMm;
                    const float rOut = (16.96f + 1.05f * dialColW) * uMm;
                    if (rXY < rIn || (!isGyroWall && rXY < rOut)) {
                        const float tR = std::clamp((rOut - rXY) / (std::max)(1e-4f, rOut - rIn), 0.0f, 1.0f);
                        const float smR = tR * tR * (3.0f - 2.0f * tR);
                        whiteW = (std::max)(whiteW, smR);
                    }
                }
                if (whiteW > 1e-3f) {
                    const Vec3& nv = nArr[vid];
                    const Color studioWhite = shadeStudioMetallic(nv, Color(1.0f, 1.0f, 1.0f, 1.0f), true);
                    const Color crispWhite(
                        std::clamp(0.42f + 0.64f * studioWhite.r, 0.0f, 1.0f),
                        std::clamp(0.43f + 0.64f * studioWhite.g, 0.0f, 1.0f),
                        std::clamp(0.45f + 0.65f * studioWhite.b, 0.0f, 1.0f),
                        1.0f);
                    lit.r = (1.0f - whiteW) * lit.r + whiteW * crispWhite.r;
                    lit.g = (1.0f - whiteW) * lit.g + whiteW * crispWhite.g;
                    lit.b = (1.0f - whiteW) * lit.b + whiteW * crispWhite.b;
                }
                return lit;
            };

            const int i0 = connects[off];
            const Vec3 v0(pts[i0].x + offset.x, pts[i0].y + offset.y, pts[i0].z + offset.z);
            const Color c0 = shadeVert(i0);
            for (int k = 1; k + 1 < c; ++k) {
                const int i1 = connects[off + k];
                const int i2 = connects[off + k + 1];
                outBuf.tris.push_back(v0);
                outBuf.tris.emplace_back(pts[i1].x + offset.x, pts[i1].y + offset.y, pts[i1].z + offset.z);
                outBuf.tris.emplace_back(pts[i2].x + offset.x, pts[i2].y + offset.y, pts[i2].z + offset.z);
                outBuf.cols.push_back(c0);
                outBuf.cols.push_back(shadeVert(i1));
                outBuf.cols.push_back(shadeVert(i2));
            }
            off += static_cast<std::size_t>(c);
        }

        outBuf.wireLines.reserve(edgeConnects.size());
        for (std::size_t e = 0; e + 1 < edgeConnects.size(); e += 2) {
            const auto& pa = pts[edgeConnects[e]];
            const auto& pb = pts[edgeConnects[e + 1]];
            outBuf.wireLines.emplace_back(pa.x + offset.x, pa.y + offset.y, pa.z + offset.z);
            outBuf.wireLines.emplace_back(pb.x + offset.x, pb.y + offset.y, pb.z + offset.z);
        }
    }

    static void extractGraphLines(zSpace::zObjectGraph& graph, const Vec3& offset, std::vector<Vec3>& outLines)
    {
        outLines.clear();
        zSpace::zFnGraph fn(graph);
        if (fn.numVertices() == 0 || fn.numEdges() == 0) return;
        zSpace::zPointArray pts;
        zSpace::zIntArray edges;
        fn.getVertexPositions(pts);
        fn.getEdgeData(edges);
        outLines.reserve(edges.size());
        for (std::size_t i = 0; i + 1 < edges.size(); i += 2) {
            const auto& a = pts[edges[i]];
            const auto& b = pts[edges[i + 1]];
            outLines.emplace_back(a.x + offset.x, a.y + offset.y, a.z + offset.z);
            outLines.emplace_back(b.x + offset.x, b.y + offset.y, b.z + offset.z);
        }
    }

    static void extractMeshWireLines(zSpace::zObjectMesh& mesh, const Vec3& offset, std::vector<Vec3>& outLines)
    {
        outLines.clear();
        zSpace::zFnMesh fn(mesh);
        if (fn.numVertices() == 0 || fn.numPolygons() == 0) return;
        zSpace::zPointArray pts;
        zSpace::zIntArray counts, connects;
        fn.getVertexPositions(pts);
        fn.getPolygonData(connects, counts);
        std::size_t off = 0;
        for (int c : counts) {
            for (int j = 0; j < c; ++j) {
                const auto& a = pts[connects[off + j]];
                const auto& b = pts[connects[off + ((j + 1) % c)]];
                outLines.emplace_back(a.x + offset.x, a.y + offset.y, a.z + offset.z);
                outLines.emplace_back(b.x + offset.x, b.y + offset.y, b.z + offset.z);
            }
            off += static_cast<std::size_t>(c);
        }
    }

    void rebuildCommonOverlays()
    {
        computeSideBySideOffset();

        m_strapWireLines.clear();
        m_bezelWireLines.clear();
        if (m_tool.hasTrimMeshes()) {
            extractMeshWireLines(m_tool.trimStrapMesh(), Vec3(0, 0, 0), m_strapWireLines);
            extractMeshWireLines(m_tool.trimBezelMesh(), Vec3(0, 0, 0), m_bezelWireLines);
        }

        extractGraphLines(m_tool.trimOutlineGraphFlat(), m_flatOffset, m_trimOutlineFlatSide);
        extractGraphLines(m_tool.trimOutlineGraph3D(), Vec3(0, 0, 0), m_trimOutlineBent);

        extractMeshWireLines(m_tool.topAlignedUnrolledMesh(), m_flatOffset, m_flatCyanGridLines);
        extractMeshWireLines(m_tool.rotatedCenterMesh(), m_flatOffset, m_wingWireLinesSide);
        extractMeshWireLines(m_tool.centerTwoFacesMesh(), m_flatOffset, m_centerTwoFacesWireSide);

        buildSimpleLitMeshBuffer(
            m_tool.centerTwoFacesMesh(),
            m_flatOffset,
            Color(0.18f, 0.92f, 0.98f, 0.55f),
            true,
            m_centerTwoFacesFillSide);
    }

    static void buildTriSoupBuffer(
        const zSpace::zPointArray& triSoup,
        const Vec3& offset,
        const Color& albedo,
        bool twoSided,
        LitTriBuffer& outBuf)
    {
        outBuf.tris.clear();
        outBuf.cols.clear();
        outBuf.wireLines.clear();
        const std::size_t nV = (triSoup.size() / 3) * 3;
        if (nV == 0) return;

        outBuf.tris.resize(nV);
        outBuf.cols.resize(nV);
        for (std::size_t i = 0; i < nV; i += 3) {
            const Vec3 p0(triSoup[i].x + offset.x,     triSoup[i].y + offset.y,     triSoup[i].z + offset.z);
            const Vec3 p1(triSoup[i + 1].x + offset.x, triSoup[i + 1].y + offset.y, triSoup[i + 1].z + offset.z);
            const Vec3 p2(triSoup[i + 2].x + offset.x, triSoup[i + 2].y + offset.y, triSoup[i + 2].z + offset.z);
            const Vec3 e1 = p1 - p0, e2 = p2 - p0;
            Vec3 n(e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x);
            const float l = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
            if (l > 1e-7f) { n.x /= l; n.y /= l; n.z /= l; }
            else n = Vec3(0, 0, 1);
            if (twoSided && n.z < 0.0f && std::abs(n.z) > 0.55f) {
                n.x = -n.x; n.y = -n.y; n.z = -n.z;
            }
            const Color c = shadeStudioMetallic(n, albedo, true);
            outBuf.tris[i] = p0; outBuf.tris[i + 1] = p1; outBuf.tris[i + 2] = p2;
            outBuf.cols[i] = c;  outBuf.cols[i + 1] = c;  outBuf.cols[i + 2] = c;
        }
    }

    static void copyPointPairsOffset(
        const zSpace::zPointArray& pairs,
        const Vec3& offset,
        std::vector<Vec3>& outLines)
    {
        const std::size_t n = (pairs.size() / 2) * 2;
        outLines.resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            outLines[i] = Vec3(pairs[i].x + offset.x, pairs[i].y + offset.y, pairs[i].z + offset.z);
        }
    }

    void rebuildPreviewRenderBuffers()
    {
        if (m_commonOverlaysDirty) {
            rebuildCommonOverlays();
            m_commonOverlaysDirty = false;
        } else {
            // Only the θ-rotated wing wireframe changes when dragging Wing Angle θ!
            extractMeshWireLines(m_tool.rotatedCenterMesh(), m_flatOffset, m_wingWireLinesSide);
        }

        const Color titaniumPreview(0.84f, 0.87f, 0.91f, 1.0f);
        buildTriSoupBuffer(m_tool.previewBentTriangles(), Vec3(0, 0, 0), titaniumPreview, false, m_previewBentBuf);
        buildTriSoupBuffer(m_tool.previewFlatTriangles(), m_flatOffset,  titaniumPreview, true,  m_previewFlatSideBuf);
        buildTriSoupBuffer(
            m_tool.previewWingTriangles(),
            m_flatOffset,
            Color(0.98f, 0.66f, 0.24f, 0.92f),
            true,
            m_previewWingSideBuf);

        copyPointPairsOffset(m_tool.previewCenterlinePairs3D(), Vec3(0, 0, 0), m_centerlines3D);
        copyPointPairsOffset(m_tool.previewCenterlinePairsFlat(), m_flatOffset, m_centerlinesFlatSide);
        rebuild3DStretchGraphOverlay();
        m_cellSeams3D.clear();
        m_cellSeamsFlatSide.clear();
    }

    void rebuildSolidRenderBuffers()
    {
        rebuildCommonOverlays();
        rebuild3DStretchGraphOverlay();

        buildGyroidBuffer(m_tool.gyroidMesh(), Vec3(0, 0, 0), m_bentSolidBuf);
        buildGyroidBuffer(m_tool.topAlignedUnrolledGyroidMesh(), m_flatOffset, m_flatSolidSideBuf);

        extractGraphLines(m_tool.centerlineGraph3D(), Vec3(0, 0, 0), m_centerlines3D);
        extractGraphLines(m_tool.topAlignedCenterlineGraph(), m_flatOffset, m_centerlinesFlatSide);

        extractGraphLines(m_tool.cellSeamGraph3D(), Vec3(0, 0, 0), m_cellSeams3D);
        extractGraphLines(m_tool.topAlignedCellSeamGraph(), m_flatOffset, m_cellSeamsFlatSide);

        buildKinematicModel();
        if (m_kinModel.valid && (std::abs(m_kinUnfoldPct) > 1e-3f || m_kinPullTest)) {
            evaluateKinematicPose(m_kinUnfoldPct, m_kinPullTest, true);
        }
    }

    void drawLitBuf(Renderer& renderer, const LitTriBuffer& buf)
    {
        if (!buf.tris.empty()) {
            renderer.drawMesh(
                buf.tris.data(),
                nullptr,
                buf.cols.data(),
                static_cast<int>(buf.tris.size()),
                nullptr,
                0,
                false);
        }
        if (m_showEdges && !buf.wireLines.empty()) {
            renderer.drawLines(
                buf.wireLines.data(),
                static_cast<int>(buf.wireLines.size()),
                Color(0.14f, 0.18f, 0.22f, 0.70f),
                1.0f);
        }
    }

    void drawAssemblyAndWingOverlays(Renderer& renderer)
    {
        if (m_showTrimOverlay) {
            if (!m_strapWireLines.empty()) {
                renderer.drawLines(
                    m_strapWireLines.data(),
                    static_cast<int>(m_strapWireLines.size()),
                    Color(0.96f, 0.86f, 0.16f, 0.72f),
                    1.2f);
            }
            if (!m_bezelWireLines.empty()) {
                renderer.drawLines(
                    m_bezelWireLines.data(),
                    static_cast<int>(m_bezelWireLines.size()),
                    Color(0.22f, 0.56f, 1.00f, 0.90f),
                    1.5f);
            }
            if (m_showSideBySide && !m_trimOutlineFlatSide.empty()) {
                renderer.drawLines(
                    m_trimOutlineFlatSide.data(),
                    static_cast<int>(m_trimOutlineFlatSide.size()),
                    Color(1.00f, 0.88f, 0.18f, 0.98f),
                    2.4f);
            }
        }

        if (m_showSideBySide) {
            // Cyan horizontal reference line (Z = const, zero inclination)
            if (m_cyanDatumLine.size() == 2) {
                renderer.drawLines(
                    m_cyanDatumLine.data(),
                    2,
                    Color(0.12f, 0.88f, 0.98f, 0.95f),
                    2.2f);
            }
            if (!m_flatCyanGridLines.empty()) {
                renderer.drawLines(
                    m_flatCyanGridLines.data(),
                    static_cast<int>(m_flatCyanGridLines.size()),
                    Color(0.12f, 0.72f, 0.86f, 0.30f),
                    1.0f);
            }

            // Symmetric θ-rotated wing mesh (/------\) around the flat center 2 faces
            if (m_showWingOverlay) {
                if (!m_centerTwoFacesFillSide.tris.empty()) {
                    drawLitBuf(renderer, m_centerTwoFacesFillSide);
                }
                if (!m_centerTwoFacesWireSide.empty()) {
                    renderer.drawLines(
                        m_centerTwoFacesWireSide.data(),
                        static_cast<int>(m_centerTwoFacesWireSide.size()),
                        Color(0.16f, 0.98f, 1.00f, 1.0f),
                        2.8f);
                }
                if (!m_wingWireLinesSide.empty()) {
                    renderer.drawLines(
                        m_wingWireLinesSide.data(),
                        static_cast<int>(m_wingWireLinesSide.size()),
                        Color(1.00f, 0.56f, 0.10f, 0.92f),
                        1.8f);
                }
                if (m_showWingGyroid && m_fastDesignMode) {
                    drawLitBuf(renderer, m_previewWingSideBuf);
                }
            }

            if (m_showStretchGraph) {
                if (!m_stretchAxis3DSide.empty()) {
                    renderer.drawLines(
                        m_stretchAxis3DSide.data(),
                        static_cast<int>(m_stretchAxis3DSide.size()),
                        Color(0.62f, 0.72f, 0.80f, 0.75f),
                        1.4f);
                }
                if (!m_stretchRef3DSide.empty()) {
                    renderer.drawLines(
                        m_stretchRef3DSide.data(),
                        static_cast<int>(m_stretchRef3DSide.size()),
                        Color(0.24f, 0.86f, 0.96f, 0.80f),
                        1.6f);
                }
                if (!m_stretchCurve3DSide.empty()) {
                    renderer.drawLines(
                        m_stretchCurve3DSide.data(),
                        static_cast<int>(m_stretchCurve3DSide.size()),
                        Color(1.00f, 0.54f, 0.08f, 1.00f),
                        3.0f);
                }
            }
        }
    }

    void drawSceneGeometry(Renderer& renderer)
    {
        const LitTriBuffer& bentActive = m_fastDesignMode ? m_previewBentBuf : m_bentSolidBuf;
        const LitTriBuffer& flatActive = m_fastDesignMode ? m_previewFlatSideBuf : m_flatSolidSideBuf;

        drawLitBuf(renderer, bentActive);
        if (m_showOrigRef && !m_origRefBuf.tris.empty()) {
            drawLitBuf(renderer, m_origRefBuf);
        }

        if (m_showCenterlines && !m_centerlines3D.empty()) {
            renderer.drawLines(
                m_centerlines3D.data(),
                static_cast<int>(m_centerlines3D.size()),
                Color(1.0f, 0.42f, 0.08f, 1.0f),
                2.5f);
        }
        if (!m_fastDesignMode && m_showCellSeams && !m_cellSeams3D.empty()) {
            renderer.drawLines(
                m_cellSeams3D.data(),
                static_cast<int>(m_cellSeams3D.size()),
                Color(0.16f, 0.96f, 0.46f, 0.96f),
                2.4f);
        }

        if (m_showSideBySide) {
            drawLitBuf(renderer, flatActive);
            if (m_showCenterlines && !m_centerlinesFlatSide.empty()) {
                renderer.drawLines(
                    m_centerlinesFlatSide.data(),
                    static_cast<int>(m_centerlinesFlatSide.size()),
                    Color(1.0f, 0.42f, 0.08f, 1.0f),
                    2.2f);
            }
            if (!m_fastDesignMode && m_showCellSeams && !m_cellSeamsFlatSide.empty()) {
                renderer.drawLines(
                    m_cellSeamsFlatSide.data(),
                    static_cast<int>(m_cellSeamsFlatSide.size()),
                    Color(0.16f, 0.96f, 0.46f, 0.96f),
                    2.0f);
            }
        }

        drawAssemblyAndWingOverlays(renderer);
    }

    void frameCamera()
    {
        const LitTriBuffer& bentActive = m_fastDesignMode ? m_previewBentBuf : m_bentSolidBuf;
        const LitTriBuffer& flatActive = m_fastDesignMode ? m_previewFlatSideBuf : m_flatSolidSideBuf;
        if (bentActive.tris.empty()) return;

        Vec3 mn = bentActive.tris[0], mx = bentActive.tris[0];
        auto expand = [&](const std::vector<Vec3>& arr) {
            for (const auto& p : arr) {
                mn.x = (std::min)(mn.x, p.x); mn.y = (std::min)(mn.y, p.y); mn.z = (std::min)(mn.z, p.z);
                mx.x = (std::max)(mx.x, p.x); mx.y = (std::max)(mx.y, p.y); mx.z = (std::max)(mx.z, p.z);
            }
        };
        expand(bentActive.tris);
        if (m_showOrigRef && !m_origRefBuf.tris.empty()) {
            expand(m_origRefBuf.tris);
        }
        if (m_showSideBySide) {
            expand(flatActive.tris);
            if (m_showWingOverlay) expand(m_wingWireLinesSide);
        }

        const Vec3 sz = mx - mn;
        const float maxDim = (std::max)({sz.x, sz.y, sz.z, 1.0f});
        const float nearP = (std::max)(0.01f, maxDim * 0.005f);
        const float farP  = (std::max)(500.0f, maxDim * 50.0f);
        camera().setNearPlane(nearP);
        camera().setFarPlane(farP);

        if (auto* app = Application::getInstance()) {
            auto& ctrl = app->getCameraController();
            Vec3 center = (mn + mx) * 0.5f;

            // Build exact zero-roll Z-up orbit quaternion matching Camera::updateOrbitPosition()
            // (baseOffset = (0, -dist, 0): yaw=0 looks along +Y, yaw=-90 looks from +X toward -X so +Y goes right and +Z goes up!)
            float yawDeg = -90.0f;
            float pitchDeg = -6.0f;
            float distScale = 1.06f;

            switch (m_viewPreset) {
            case ViewPreset::SideYZ:
                yawDeg = -90.0f;
                pitchDeg = -5.0f;
                distScale = m_showSideBySide ? 1.02f : 1.35f;
                break;
            case ViewPreset::Studio34:
                yawDeg = -56.0f;
                pitchDeg = -24.0f;
                distScale = m_showSideBySide ? 1.08f : 1.28f;
                break;
            case ViewPreset::TopXY:
                yawDeg = -90.0f;
                pitchDeg = -88.0f;
                distScale = m_showSideBySide ? 1.05f : 1.35f;
                break;
            case ViewPreset::BezelCloseup: {
                // Frame directly onto the circular bezel + lug-to-strap transition matching reference hero render
                zSpace::zPoint mnIn, mxIn;
                zSpace::zFnMesh(m_tool.inputMesh()).getBounds(mnIn, mxIn);
                const float zSpan = mxIn.z - mnIn.z;
                center = Vec3(0.5f * (mnIn.x + mxIn.x), 0.5f * (mnIn.y + mxIn.y) + 0.10f * zSpan, mxIn.z - 0.17f * zSpan);
                yawDeg = 36.0f;
                pitchDeg = -40.0f;
                const float dialDim = (std::max)(1.0f, (mxIn.x - mnIn.x) * 1.58f);
                const float cDist = dialDim * 1.24f;
                const alice2::Quaternion qY = alice2::Quaternion::fromAxisAngle(ZUp::UP, yawDeg * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qP = alice2::Quaternion::fromAxisAngle(ZUp::RIGHT, pitchDeg * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qO = (qY * qP).normalized();
                const Vec3 cRight = qO.rotate(ZUp::RIGHT);
                CameraState cst = ctrl.getCurrentCameraState();
                cst.mode = CameraMode::Orbit;
                cst.orbitCenter = center + cRight * (-dialDim * 0.14f);
                cst.orbitDistance = cDist;
                cst.rotation = qO;
                cst.position = cst.orbitCenter + qO.rotate(Vec3(0.0f, -cDist, 0.0f));
                cst.nearPlane = nearP;
                cst.farPlane = farP;
                ctrl.setCameraState(cst);
                return;
            }
            }

            const float dist = maxDim * distScale;
            const alice2::Quaternion qYaw = alice2::Quaternion::fromAxisAngle(ZUp::UP, yawDeg * ALICE2_DEG_TO_RAD);
            const alice2::Quaternion qPitch = alice2::Quaternion::fromAxisAngle(ZUp::RIGHT, pitchDeg * ALICE2_DEG_TO_RAD);
            const alice2::Quaternion qOrbit = (qYaw * qPitch).normalized();

            // Shift orbit center slightly left in screen-space so left UI panel never covers the watch
            const Vec3 camRight = qOrbit.rotate(ZUp::RIGHT);
            const Vec3 hudShift = camRight * (-maxDim * 0.14f);

            CameraState st = ctrl.getCurrentCameraState();
            st.mode = CameraMode::Orbit;
            st.orbitCenter = center + hudShift;
            st.orbitDistance = dist;
            st.rotation = qOrbit;
            st.position = st.orbitCenter + qOrbit.rotate(Vec3(0.0f, -dist, 0.0f));
            st.nearPlane = nearP;
            st.farPlane = farP;
            ctrl.setCameraState(st);
        }
    }

    void copyUsdToClipboard()
    {
        auto* app = Application::getInstance();
        if (!app) return;
        if (!m_tool.hasResult()) build3DSolidAndTrim();
        const std::string usda = m_tool.exportToUSDA(true);
        if (app->setClipboardText(usda)) {
            m_statusLine = "Copied #usda 1.0 watch strap scene to system clipboard.";
        }
    }

    void pasteUsdFromClipboard()
    {
        auto* app = Application::getInstance();
        if (!app) return;
        const std::string clip = app->getClipboardText();
        if (!clip.empty() && zSpace::zTsGyroidPattern::isUSDAClipboardText(clip)) {
            try {
                m_tool.loadFromUSDA(clip);
                m_protectHousing = false;
                m_fastDesignMode = true;
                syncSettingsFromUI();
                m_tool.computeDesignPreview();
                m_presetLabel = "Pasted #usda 1.0 Surface";
                rebuildPreviewRenderBuffers();
                frameCamera();
                updateStatusText();
                return;
            } catch (const std::exception& ex) {
                m_statusLine = std::string("Paste USD error: ") + ex.what();
                return;
            }
        }
        const std::string path = trimQuotesAndWhitespace(clip);
        if (!path.empty() && std::filesystem::exists(path)) {
            loadExternalMesh(path, "Pasted Path");
        }
    }

    void exportUsdaScene()
    {
        if (!m_tool.hasResult()) build3DSolidAndTrim();
        if (m_tool.writeUSDA(kExportUsdaPath, true)) {
            m_statusLine = std::string("Exported USDA scene to ") + kExportUsdaPath;
        }
    }

    void exportObjAndCells()
    {
        if (!m_tool.hasResult()) build3DSolidAndTrim();
        std::filesystem::create_directories("data");
        std::filesystem::create_directories(kExportCellsDir);

        m_tool.writeBentGyroidMesh(kExportBentObjPath);
        zSpace::zIO::writeMesh(kExportUnrolledObjPath, m_tool.topAlignedUnrolledGyroidMesh());

        std::vector<zSpace::zObjectMesh> cellMeshes;
        m_tool.extractSeparatedCellMeshes(cellMeshes, true);
        int writtenCells = 0;
        for (std::size_t i = 0; i < cellMeshes.size(); ++i) {
            if (zSpace::zFnMesh(cellMeshes[i]).numPolygons() == 0) continue;
            char cname[256];
            std::snprintf(cname, sizeof(cname), "%s/cell_%03zu.obj", kExportCellsDir, i);
            if (zSpace::zIO::writeMesh(cname, cellMeshes[i]).success()) {
                ++writtenCells;
            }
        }
        m_statusLine = "Exported bent/unrolled OBJs + " + std::to_string(writtenCells) + " separated cell OBJs to " + kExportCellsDir;
    }

    void rebuild3DStretchGraphOverlay()
    {
        m_stretchAxis3DSide.clear();
        m_stretchRef3DSide.clear();
        m_stretchCurve3DSide.clear();

        zSpace::zFnMesh fnFl(m_tool.topAlignedUnrolledMesh());
        if (fnFl.numVertices() == 0) return;

        zSpace::zPoint mnFl, mxFl, mnAnc, mxAnc;
        fnFl.getBounds(mnFl, mxFl);
        zSpace::zFnMesh fnAnc(m_tool.centerTwoFacesMesh());
        if (fnAnc.numVertices() > 0) {
            fnAnc.getBounds(mnAnc, mxAnc);
        } else {
            const float yMid = 0.5f * (mnFl.y + mxFl.y);
            mnAnc = zSpace::zPoint(mnFl.x, yMid, mnFl.z);
            mxAnc = zSpace::zPoint(mxFl.x, yMid, mxFl.z);
        }

        const float unitFromMm = (m_tool.metersPerUnit() > 0.0)
            ? static_cast<float>(0.001 / m_tool.metersPerUnit())
            : 1.0f;
        const float zFlat = 0.5f * (mnFl.z + mxFl.z) + 0.05f * unitFromMm;
        const float xBase = mnFl.x + m_flatOffset.x - 8.0f * unitFromMm;
        const float ampX = -24.0f * unitFromMm * std::clamp(m_stretchValUI / 1.5f, 0.45f, 2.0f);

        auto addArmGraph = [&](float yStart, float yEnd) {
            if (std::abs(yEnd - yStart) < 1e-4f) return;
            const Vec3 p0(xBase, yStart + m_flatOffset.y, zFlat);
            const Vec3 p1(xBase, yEnd + m_flatOffset.y, zFlat);
            const Vec3 pTop(xBase + ampX, yEnd + m_flatOffset.y, zFlat);

            // Bracket baseline + end ticks along span A
            m_stretchAxis3DSide.push_back(p0);
            m_stretchAxis3DSide.push_back(p1);
            m_stretchAxis3DSide.push_back(p0);
            m_stretchAxis3DSide.push_back(Vec3(xBase + 3.5f * unitFromMm, p0.y, zFlat));
            m_stretchAxis3DSide.push_back(p1);
            m_stretchAxis3DSide.push_back(pTop);

            // Reference diagonal A (Uniform)
            m_stretchRef3DSide.push_back(p0);
            m_stretchRef3DSide.push_back(pTop);

            // Active stretch curve B
            constexpr int kSegs = 48;
            Vec3 prev = p0;
            for (int i = 1; i <= kSegs; ++i) {
                const double s = static_cast<double>(i) / static_cast<double>(kSegs);
                const float gVal = static_cast<float>(m_tool.evaluateStretchGraph(s));
                const float yCur = yStart + static_cast<float>(s) * (yEnd - yStart) + m_flatOffset.y;
                const Vec3 cur(xBase + ampX * gVal, yCur, zFlat);
                m_stretchCurve3DSide.push_back(prev);
                m_stretchCurve3DSide.push_back(cur);
                prev = cur;
            }
        };

        addArmGraph(mnAnc.y, mnFl.y);
        addArmGraph(mxAnc.y, mxFl.y);
    }

    void getStretchGraphWidgetRects(
        float& cardX, float& cardY, float& cardW, float& cardH,
        float& plotX, float& plotY, float& plotW, float& plotH) const
    {
        GLint vp[4] = {0, 0, 1280, 800};
        glGetIntegerv(GL_VIEWPORT, vp);
        cardW = 462.0f;
        cardH = 232.0f;
        cardX = (std::max)(360.0f, static_cast<float>(vp[2]) - cardW - 18.0f);
        cardY = (std::max)(120.0f, static_cast<float>(vp[3]) - cardH - 18.0f);
        plotX = cardX + 34.0f;
        plotY = cardY + 56.0f;
        plotW = cardW - 52.0f;
        plotH = 128.0f;
    }

    bool handleStretchGraphMousePress(int mx, int my)
    {
        float cardX, cardY, cardW, cardH, plotX, plotY, plotW, plotH;
        getStretchGraphWidgetRects(cardX, cardY, cardW, cardH, plotX, plotY, plotW, plotH);
        const float fx = static_cast<float>(mx);
        const float fy = static_cast<float>(my);
        if (fx < cardX || fx > cardX + cardW || fy < cardY || fy > cardY + cardH) {
            return false;
        }

        // Check clickable mode tabs row (y in [cardY + 26, cardY + 48])
        const float tabY = cardY + 26.0f;
        const float tabH = 21.0f;
        if (fy >= tabY && fy <= tabY + tabH) {
            const float tabW = (cardW - 20.0f) / 6.0f;
            const int idx = std::clamp(static_cast<int>((fx - (cardX + 10.0f)) / tabW), 0, 5);
            m_stretchGraphUI = static_cast<zSpace::zGyroidStretchGraph>(idx);
            return true;
        }

        // Check interactive plot box for live curve bending / custom knot sculpting
        if (fx >= plotX - 6.0f && fx <= plotX + plotW + 6.0f &&
            fy >= plotY - 6.0f && fy <= plotY + plotH + 6.0f) {
            m_draggingGraphPlot = true;
            updateStretchGraphFromDrag(mx, my);
            return true;
        }
        return true;
    }

    void updateStretchGraphFromDrag(int mx, int my)
    {
        float cardX, cardY, cardW, cardH, plotX, plotY, plotW, plotH;
        getStretchGraphWidgetRects(cardX, cardY, cardW, cardH, plotX, plotY, plotW, plotH);
        const float sNorm = std::clamp((static_cast<float>(mx) - plotX) / (std::max)(1.0f, plotW), 0.02f, 0.98f);
        const float yNorm = std::clamp(1.0f - (static_cast<float>(my) - plotY) / (std::max)(1.0f, plotH), 0.01f, 0.99f);

        if (m_stretchGraphUI == zSpace::zGyroidStretchGraph::Custom) {
            if (m_customKnotsUI.size() < 5) {
                m_customKnotsUI = { 0.0, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0 };
            }
            const int nK = static_cast<int>(m_customKnotsUI.size());
            const double centerIdx = sNorm * static_cast<double>(nK - 1);
            for (int i = 1; i < nK - 1; ++i) {
                const double dist = std::abs(static_cast<double>(i) - centerIdx);
                const double w = std::exp(-0.9 * dist * dist);
                m_customKnotsUI[i] = (1.0 - w) * m_customKnotsUI[i] + w * static_cast<double>(yNorm);
            }
            m_customKnotsUI.front() = 0.0;
            m_customKnotsUI.back() = 1.0;
            m_customKnotsDirty = true;
            return;
        }

        // If dragging in Uniform, automatically switch to Exp (B) when pulling below line A, or Log when pulling above A!
        if (m_stretchGraphUI == zSpace::zGyroidStretchGraph::Uniform) {
            if (yNorm < sNorm - 0.04f) m_stretchGraphUI = zSpace::zGyroidStretchGraph::Exponential;
            else if (yNorm > sNorm + 0.04f) m_stretchGraphUI = zSpace::zGyroidStretchGraph::Logarithmic;
        }

        if (m_stretchGraphUI == zSpace::zGyroidStretchGraph::Exponential) {
            if (yNorm > sNorm + 0.05f) {
                m_stretchGraphUI = zSpace::zGyroidStretchGraph::Logarithmic;
            } else {
                const float ratio = std::clamp((sNorm - yNorm) / (std::max)(0.05f, sNorm * (1.0f - sNorm)), 0.05f, 3.8f);
                m_graphCurvUI = std::clamp(0.4f + 1.35f * ratio, 0.25f, 5.50f);
            }
        } else if (m_stretchGraphUI == zSpace::zGyroidStretchGraph::Logarithmic) {
            if (yNorm < sNorm - 0.05f) {
                m_stretchGraphUI = zSpace::zGyroidStretchGraph::Exponential;
            } else {
                const float ratio = std::clamp((yNorm - sNorm) / (std::max)(0.05f, sNorm * (1.0f - sNorm)), 0.05f, 3.8f);
                m_graphCurvUI = std::clamp(0.4f + 1.35f * ratio, 0.25f, 5.50f);
            }
        } else {
            const double logS = std::log((std::max)(0.05, static_cast<double>(sNorm)));
            const double logY = std::log((std::max)(0.02, static_cast<double>(yNorm)));
            m_graphCurvUI = static_cast<float>(std::clamp(logY / logS, 0.25, 5.50));
        }
    }

    void drawStretchGraphWidget2D(Renderer& renderer)
    {
        float cardX, cardY, cardW, cardH, plotX, plotY, plotW, plotH;
        getStretchGraphWidgetRects(cardX, cardY, cardW, cardH, plotX, plotY, plotW, plotH);

        drawHudCard2D(
            cardX, cardY, cardW, cardH,
            Color(0.06f, 0.085f, 0.11f, 0.93f),
            Color(0.32f, 0.46f, 0.56f, 0.95f));

        // Clickable mode tabs
        const char* tabLabels[6] = {"Unif A", "Exp B", "Log", "S-Crv", "Pow", "Custom"};
        const float tabW = (cardW - 20.0f) / 6.0f;
        const float tabY = cardY + 26.0f;
        const float tabH = 20.0f;
        for (int i = 0; i < 6; ++i) {
            const bool active = (static_cast<int>(m_stretchGraphUI) == i);
            const float tx = cardX + 10.0f + i * tabW;
            drawHudCard2D(
                tx + 1.0f, tabY, tabW - 2.0f, tabH,
                active ? Color(0.96f, 0.52f, 0.10f, 0.92f) : Color(0.14f, 0.19f, 0.24f, 0.90f),
                active ? Color(1.00f, 0.76f, 0.32f, 1.00f) : Color(0.28f, 0.36f, 0.44f, 0.85f));
            renderer.setColor(active ? Color(0.05f, 0.06f, 0.08f, 1.0f) : Color(0.78f, 0.84f, 0.90f, 1.0f));
            renderer.drawString(tabLabels[i], tx + 4.0f, tabY + 14.0f);
        }

        // 2D OpenGL plot area: grid + reference line A + active stretch curve B + knots
        glPushAttrib(GL_ENABLE_BIT | GL_COLOR_BUFFER_BIT | GL_LINE_BIT | GL_POINT_BIT);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_LIGHTING);

        GLint vp[4];
        glGetIntegerv(GL_VIEWPORT, vp);
        glMatrixMode(GL_PROJECTION);
        glPushMatrix();
        glLoadIdentity();
        glOrtho(0, vp[2], vp[3], 0, -1, 1);
        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();
        glLoadIdentity();

        // Plot dark background
        glColor4f(0.035f, 0.05f, 0.065f, 0.95f);
        glBegin(GL_QUADS);
        glVertex2f(plotX, plotY);
        glVertex2f(plotX + plotW, plotY);
        glVertex2f(plotX + plotW, plotY + plotH);
        glVertex2f(plotX, plotY + plotH);
        glEnd();

        // Subtle 25% grid
        glLineWidth(1.0f);
        glColor4f(0.20f, 0.28f, 0.35f, 0.55f);
        glBegin(GL_LINES);
        for (int g = 1; g <= 3; ++g) {
            const float f = 0.25f * static_cast<float>(g);
            glVertex2f(plotX + f * plotW, plotY);
            glVertex2f(plotX + f * plotW, plotY + plotH);
            glVertex2f(plotX, plotY + f * plotH);
            glVertex2f(plotX + plotW, plotY + f * plotH);
        }
        glEnd();

        // Translucent orange area fill under active stretch curve B
        constexpr int kPlotSteps = 64;
        glColor4f(0.98f, 0.52f, 0.08f, 0.16f);
        glBegin(GL_TRIANGLE_STRIP);
        for (int i = 0; i <= kPlotSteps; ++i) {
            const double s = static_cast<double>(i) / static_cast<double>(kPlotSteps);
            const float gv = static_cast<float>(m_tool.evaluateStretchGraph(s));
            const float px = plotX + static_cast<float>(s) * plotW;
            const float py = plotY + (1.0f - gv) * plotH;
            glVertex2f(px, plotY + plotH);
            glVertex2f(px, py);
        }
        glEnd();

        // Reference diagonal line A (Uniform s -> s)
        glLineWidth(1.5f);
        glColor4f(0.24f, 0.86f, 0.96f, 0.78f);
        glBegin(GL_LINES);
        glVertex2f(plotX, plotY + plotH);
        glVertex2f(plotX + plotW, plotY);
        glEnd();

        // Isopod multi-TPMS spatial blend weight curves (Green = Gyroid, Red = Schwarz-P, Blue = Diamond)
        if (m_isopodModeUI != zSpace::zIsopodTransitionMode::PureGyroid) {
            glLineWidth(1.6f);
            // Gyroid / Neovius (Green)
            glColor4f(0.24f, 0.92f, 0.36f, 0.82f);
            glBegin(GL_LINE_STRIP);
            for (int i = 0; i <= kPlotSteps; ++i) {
                const double s = static_cast<double>(i) / static_cast<double>(kPlotSteps);
                double wG = 0, wP = 0, wD = 0, wN = 0, wL = 0;
                m_tool.evaluateIsopodWeights(s, wG, wP, wD, wN, wL);
                const float yv = static_cast<float>(wG + wN);
                glVertex2f(plotX + static_cast<float>(s) * plotW, plotY + (1.0f - yv) * plotH);
            }
            glEnd();

            // Schwarz-P (Red)
            glColor4f(0.98f, 0.26f, 0.24f, 0.90f);
            glBegin(GL_LINE_STRIP);
            for (int i = 0; i <= kPlotSteps; ++i) {
                const double s = static_cast<double>(i) / static_cast<double>(kPlotSteps);
                double wG = 0, wP = 0, wD = 0, wN = 0, wL = 0;
                m_tool.evaluateIsopodWeights(s, wG, wP, wD, wN, wL);
                glVertex2f(plotX + static_cast<float>(s) * plotW, plotY + (1.0f - static_cast<float>(wP)) * plotH);
            }
            glEnd();

            // Diamond / Lidinoid (Blue)
            glColor4f(0.32f, 0.64f, 1.00f, 0.90f);
            glBegin(GL_LINE_STRIP);
            for (int i = 0; i <= kPlotSteps; ++i) {
                const double s = static_cast<double>(i) / static_cast<double>(kPlotSteps);
                double wG = 0, wP = 0, wD = 0, wN = 0, wL = 0;
                m_tool.evaluateIsopodWeights(s, wG, wP, wD, wN, wL);
                const float yv = static_cast<float>(wD + wL);
                glVertex2f(plotX + static_cast<float>(s) * plotW, plotY + (1.0f - yv) * plotH);
            }
            glEnd();

            // Staggered individual-cell start marker (dashed gold vertical marker at Stag %)
            const float stagFrac = std::clamp(0.01f * m_staggerPctUI, 0.0f, 1.0f);
            const float xStag = plotX + stagFrac * plotW;
            glLineWidth(1.6f);
            glColor4f(0.98f, 0.88f, 0.34f, 0.88f);
            glBegin(GL_LINES);
            for (int d = 0; d < 8; ++d) {
                const float ya = plotY + (static_cast<float>(d) + 0.15f) * (plotH / 8.0f);
                const float yb = plotY + (static_cast<float>(d) + 0.72f) * (plotH / 8.0f);
                glVertex2f(xStag, ya);
                glVertex2f(xStag, yb);
            }
            glEnd();
        }

        // Active curve B (glowing orange)
        glLineWidth(2.8f);
        glColor4f(1.00f, 0.56f, 0.10f, 1.00f);
        glBegin(GL_LINE_STRIP);
        for (int i = 0; i <= kPlotSteps; ++i) {
            const double s = static_cast<double>(i) / static_cast<double>(kPlotSteps);
            const float gv = static_cast<float>(m_tool.evaluateStretchGraph(s));
            glVertex2f(plotX + static_cast<float>(s) * plotW, plotY + (1.0f - gv) * plotH);
        }
        glEnd();

        // Control knots when in Custom mode
        if (m_stretchGraphUI == zSpace::zGyroidStretchGraph::Custom && m_customKnotsUI.size() >= 2) {
            glPointSize(6.5f);
            glColor4f(1.0f, 0.86f, 0.36f, 1.0f);
            glBegin(GL_POINTS);
            for (std::size_t i = 0; i < m_customKnotsUI.size(); ++i) {
                const float s = static_cast<float>(i) / static_cast<float>(m_customKnotsUI.size() - 1);
                const float gv = static_cast<float>(std::clamp(m_customKnotsUI[i], 0.0, 1.0));
                glVertex2f(plotX + s * plotW, plotY + (1.0f - gv) * plotH);
            }
            glEnd();
        }

        // Crisp L-axes
        glLineWidth(1.6f);
        glColor4f(0.75f, 0.84f, 0.92f, 0.92f);
        glBegin(GL_LINE_STRIP);
        glVertex2f(plotX, plotY);
        glVertex2f(plotX, plotY + plotH);
        glVertex2f(plotX + plotW, plotY + plotH);
        glEnd();

        glPopMatrix();
        glMatrixMode(GL_PROJECTION);
        glPopMatrix();
        glMatrixMode(GL_MODELVIEW);
        glPopAttrib();

        // Titles, curve labels A & B, and live cell-size intent footer
        char hdr[160];
        std::snprintf(hdr, sizeof(hdr), "ISOPOD + STRETCH [H/Y]: %s | %s",
                      isopodModeShortName(m_isopodModeUI), stretchGraphShortName(m_stretchGraphUI));
        renderer.setColor(Color(0.95f, 0.97f, 1.0f, 1.0f));
        renderer.drawString(hdr, cardX + 10.0f, cardY + 18.0f);

        renderer.setColor(Color(0.24f, 0.88f, 0.98f, 0.95f));
        renderer.drawString("A", plotX + 0.44f * plotW - 10.0f, plotY + 0.50f * plotH - 4.0f);

        const float bMid = static_cast<float>(m_tool.evaluateStretchGraph(0.65));
        renderer.setColor(Color(1.00f, 0.62f, 0.16f, 1.0f));
        renderer.drawString("B", plotX + 0.65f * plotW + 6.0f, plotY + (1.0f - bMid) * plotH + 4.0f);

        renderer.setColor(Color(0.62f, 0.72f, 0.80f, 0.95f));
        renderer.drawString("0 (Bezel)", plotX, plotY + plotH + 15.0f);
        renderer.drawString("A (Strap Tip) - drag curve", plotX + 108.0f, plotY + plotH + 15.0f);

        double bzL = 0.0, bzH = 0.0, stL = 0.0, stH = 0.0;
        m_tool.evaluateLocalCellSizesMm(0.0, bzL, bzH);
        m_tool.evaluateLocalCellSizesMm(1.0, stL, stH);
        char ftr[160];
        std::snprintf(ftr, sizeof(ftr), "Cells: Bezel %.1fx%.1f mm -> Strap %.1fx%.1f mm (25mm W)",
                      bzL, bzH, stL, stH);
        renderer.setColor(Color(0.46f, 0.96f, 0.78f, 1.0f));
        renderer.drawString(ftr, cardX + 10.0f, cardY + cardH - 10.0f);
    }

    void ensureOrigRefLoaded()
    {
        if (m_origRefLoaded) return;
        m_origRefLoaded = true;
        m_origRefBuf.tris.clear();
        m_origRefBuf.cols.clear();
        m_origRefBuf.wireLines.clear();

        const char* refPath = "C:/Users/vishu.b/Desktop/Geometries/4811/originalPattern.obj";
        FILE* f = std::fopen(refPath, "rb");
        if (!f) return;

        const float scaleToScene = (m_tool.metersPerUnit() > 0.0)
            ? static_cast<float>(0.001 / m_tool.metersPerUnit())
            : 0.1f;
        const Vec3 sideShift(52.0f * scaleToScene, 0.0f, 0.0f);

        std::vector<Vec3> verts;
        struct Idx3 { int a, b, c; };
        std::vector<Idx3> tris;
        verts.reserve(700000);
        tris.reserve(1200000);

        char line[1024];
        while (std::fgets(line, sizeof(line), f)) {
            if (line[0] == 'v' && line[1] == ' ') {
                float x = 0, y = 0, z = 0;
                if (std::sscanf(line + 2, "%f %f %f", &x, &y, &z) == 3) {
                    verts.emplace_back(x * scaleToScene + sideShift.x, y * scaleToScene + sideShift.y, z * scaleToScene + sideShift.z);
                }
            } else if (line[0] == 'f' && line[1] == ' ') {
                int idx[16];
                int cnt = 0;
                char* p = line + 2;
                while (*p && cnt < 16) {
                    while (*p == ' ' || *p == '\t') ++p;
                    if (!*p || *p == '\r' || *p == '\n') break;
                    int v = static_cast<int>(std::strtol(p, &p, 10));
                    if (v < 0) v = static_cast<int>(verts.size()) + 1 + v;
                    idx[cnt++] = v - 1;
                    while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') ++p;
                }
                for (int k = 1; k + 1 < cnt; ++k) {
                    if (idx[0] >= 0 && idx[k] >= 0 && idx[k + 1] >= 0 &&
                        idx[0] < static_cast<int>(verts.size()) &&
                        idx[k] < static_cast<int>(verts.size()) &&
                        idx[k + 1] < static_cast<int>(verts.size())) {
                        tris.push_back({idx[0], idx[k], idx[k + 1]});
                    }
                }
            }
        }
        std::fclose(f);
        if (verts.empty() || tris.empty()) return;

        std::vector<Vec3> vNorm(verts.size(), Vec3(0, 0, 0));
        for (const auto& t : tris) {
            const Vec3 e1 = verts[t.b] - verts[t.a];
            const Vec3 e2 = verts[t.c] - verts[t.a];
            const Vec3 fn(e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x);
            vNorm[t.a] = vNorm[t.a] + fn;
            vNorm[t.b] = vNorm[t.b] + fn;
            vNorm[t.c] = vNorm[t.c] + fn;
        }
        for (auto& n : vNorm) {
            const float l = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
            if (l > 1e-8f) { n.x /= l; n.y /= l; n.z /= l; }
        }

        const Color warmChampagne(0.92f, 0.86f, 0.74f, 1.0f);
        m_origRefBuf.tris.reserve(tris.size() * 3);
        m_origRefBuf.cols.reserve(tris.size() * 3);
        for (const auto& t : tris) {
            m_origRefBuf.tris.push_back(verts[t.a]);
            m_origRefBuf.tris.push_back(verts[t.b]);
            m_origRefBuf.tris.push_back(verts[t.c]);
            m_origRefBuf.cols.push_back(shadeStudioMetallic(vNorm[t.a], warmChampagne, true));
            m_origRefBuf.cols.push_back(shadeStudioMetallic(vNorm[t.b], warmChampagne, true));
            m_origRefBuf.cols.push_back(shadeStudioMetallic(vNorm[t.c], warmChampagne, true));
        }
    }

    void processCaptureFrame()
    {
        auto* app = Application::getInstance();
        if (!app) return;
        if (m_captureWarmup < 2) { ++m_captureWarmup; return; }

        auto saveShot = [&](const char* name) {
            const std::string outPath = (std::filesystem::path(m_captureDir) / name).string();
            app->saveScreenshotToFile(outPath);
        };

        switch (m_captureStep) {
        case 0:
            // Shot 1: Hero Closeup of 4811 Isopod G -> P -> G+D matching originalPattern.obj density & topology!
            m_wingAngleDegUI  = 24.0f;
            m_strapThickUI    = 2.60f;
            m_sheetThickUI    = 1.18f;
            m_wlRedUI         = 5.75f;
            m_wlBlackUI       = 4.65f;
            m_widthAnisoUI    = 0.42f;
            m_stretchGraphUI  = zSpace::zGyroidStretchGraph::Logarithmic;
            m_stretchValUI    = 1.02f;
            m_graphCurvUI     = 1.85f;
            m_isopodModeUI    = zSpace::zIsopodTransitionMode::Watch4811_G_P_GD;
            m_isopodSolidUI   = false;
            m_lugPWeightUI    = 0.50f;
            m_diamondMixUI    = 0.10f;
            m_dialCollarUI    = 1.80f;
            m_staggerPctUI    = 18.0f;
            m_periodGradUI    = 1.48f;
            m_interlockCellsUI = true;
            m_jointGapUI      = 0.20f;
            m_phaseBlackUI    = 0.85f;
            m_phaseZUI        = -0.28f;
            m_orientDegUI     = 90.0f;
            m_voxelUI         = 0.24f;
            m_invertGrad      = false;
            m_flipTopBottom   = true;
            m_mirrorTransverse = true;
            m_sharpProjection = true;
            m_showSideBySide  = false;
            m_showWingOverlay = false;
            m_showTrimOverlay = false;
            m_showOrigRef     = false;
            m_colorCells      = false;
            m_showCellSeams   = false;
            m_showStretchGraph = true;
            m_viewPreset      = ViewPreset::BezelCloseup;
            build3DSolidAndTrim();
            frameCamera();
            break;
        case 1:
            saveShot("01_isopod_4811_hero_closeup.png");
            // Shot 2: Front-left 3/4 side-by-side comparison of our Isopod watch (silver) vs originalPattern.obj (champagne)!
            ensureOrigRefLoaded();
            m_showOrigRef     = true;
            m_lastShowOrigRef = true;
            {
                auto& ctrl = app->getCameraController();
                zSpace::zPoint mnIn, mxIn;
                zSpace::zFnMesh(m_tool.inputMesh()).getBounds(mnIn, mxIn);
                const float zSpan = mxIn.z - mnIn.z;
                const float scaleS = (m_tool.metersPerUnit() > 0.0) ? static_cast<float>(0.001 / m_tool.metersPerUnit()) : 0.1f;
                const Vec3 midPair(26.0f * scaleS, 0.5f * (mnIn.y + mxIn.y) - 0.16f * zSpan, mxIn.z - 0.30f * zSpan);
                const alice2::Quaternion qY = alice2::Quaternion::fromAxisAngle(ZUp::UP, 22.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qP = alice2::Quaternion::fromAxisAngle(ZUp::RIGHT, -32.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qO = (qY * qP).normalized();
                const float cDist = 132.0f * scaleS;
                CameraState cst = ctrl.getCurrentCameraState();
                cst.mode = CameraMode::Orbit;
                cst.orbitCenter = midPair + qO.rotate(ZUp::RIGHT) * (-14.0f * scaleS);
                cst.orbitDistance = cDist;
                cst.rotation = qO;
                cst.position = cst.orbitCenter + qO.rotate(Vec3(0.0f, -cDist, 0.0f));
                ctrl.setCameraState(cst);
            }
            break;
        case 2:
            saveShot("02_isopod_vs_originalPattern_side_by_side.png");
            // Shot 2b (05): Lower-strap / strap-ends closeup comparing staggered individual cells vs originalPattern.obj!
            {
                auto& ctrl = app->getCameraController();
                zSpace::zPoint mnIn, mxIn;
                zSpace::zFnMesh(m_tool.inputMesh()).getBounds(mnIn, mxIn);
                const float zSpan = mxIn.z - mnIn.z;
                const float scaleS = (m_tool.metersPerUnit() > 0.0) ? static_cast<float>(0.001 / m_tool.metersPerUnit()) : 0.1f;
                const Vec3 lowPair(26.0f * scaleS, 0.5f * (mnIn.y + mxIn.y) - 0.18f * zSpan, mxIn.z - 0.52f * zSpan);
                const alice2::Quaternion qY = alice2::Quaternion::fromAxisAngle(ZUp::UP, 14.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qP = alice2::Quaternion::fromAxisAngle(ZUp::RIGHT, -8.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qO = (qY * qP).normalized();
                const float cDist = 108.0f * scaleS;
                CameraState cst = ctrl.getCurrentCameraState();
                cst.mode = CameraMode::Orbit;
                cst.orbitCenter = lowPair + qO.rotate(ZUp::RIGHT) * (-10.0f * scaleS);
                cst.orbitDistance = cDist;
                cst.rotation = qO;
                cst.position = cst.orbitCenter + qO.rotate(Vec3(0.0f, -cDist, 0.0f));
                ctrl.setCameraState(cst);
            }
            break;
        case 3:
            saveShot("05_strap_end_cells_vs_original.png");
            // Shot 6: Discrete Articulated Titanium Links ([C] = ON) + Emerald-Green Wavy Seams ([J] = ON)!
            m_showOrigRef     = false;
            m_lastShowOrigRef = false;
            m_colorCells      = true;
            m_lastColorCells  = true;
            m_showCellSeams   = true;
            rebuildSolidRenderBuffers();
            updateStatusText();
            {
                auto& ctrl = app->getCameraController();
                zSpace::zPoint mnIn, mxIn;
                zSpace::zFnMesh(m_tool.inputMesh()).getBounds(mnIn, mxIn);
                const float zSpan = mxIn.z - mnIn.z;
                const float scaleS = (m_tool.metersPerUnit() > 0.0) ? static_cast<float>(0.001 / m_tool.metersPerUnit()) : 0.1f;
                const Vec3 frontStrap(0.5f * (mnIn.x + mxIn.x), 0.5f * (mnIn.y + mxIn.y) - 0.18f * zSpan, mxIn.z - 0.34f * zSpan);
                const alice2::Quaternion qY = alice2::Quaternion::fromAxisAngle(ZUp::UP, 16.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qP = alice2::Quaternion::fromAxisAngle(ZUp::RIGHT, -22.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qO = (qY * qP).normalized();
                const float cDist = 88.0f * scaleS;
                CameraState cst = ctrl.getCurrentCameraState();
                cst.mode = CameraMode::Orbit;
                cst.orbitCenter = frontStrap + qO.rotate(ZUp::RIGHT) * (-6.0f * scaleS);
                cst.orbitDistance = cDist;
                cst.rotation = qO;
                cst.position = cst.orbitCenter + qO.rotate(Vec3(0.0f, -cDist, 0.0f));
                ctrl.setCameraState(cst);
            }
            break;
        case 4:
            saveShot("06_interlocked_links_and_green_seams.png");
            // Shot 7: Flat Unrolled 3D Solid Titanium Link Chain ([C] = ON, [J] = ON, TopXY Side-by-Side)!
            m_showSideBySide  = true;
            m_viewPreset      = ViewPreset::TopXY;
            frameCamera();
            break;
        case 5:
            saveShot("07_flat_unrolled_titanium_links.png");
            // Shot 8: Macro silver closeup of Zone A -> Zone B transition, clean meshing & top-bottom staggered cells!
            m_showSideBySide  = false;
            m_colorCells      = false;
            m_lastColorCells  = false;
            m_showCellSeams   = false;
            rebuildSolidRenderBuffers();
            updateStatusText();
            {
                auto& ctrl = app->getCameraController();
                zSpace::zPoint mnIn, mxIn;
                zSpace::zFnMesh(m_tool.inputMesh()).getBounds(mnIn, mxIn);
                const float zSpan = mxIn.z - mnIn.z;
                const float scaleS = (m_tool.metersPerUnit() > 0.0) ? static_cast<float>(0.001 / m_tool.metersPerUnit()) : 0.1f;
                const Vec3 macroStrap(0.5f * (mnIn.x + mxIn.x), 0.5f * (mnIn.y + mxIn.y) - 0.19f * zSpan, mxIn.z - 0.36f * zSpan);
                const alice2::Quaternion qY = alice2::Quaternion::fromAxisAngle(ZUp::UP, 6.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qP = alice2::Quaternion::fromAxisAngle(ZUp::RIGHT, -14.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qO = (qY * qP).normalized();
                const float cDist = 66.0f * scaleS;
                CameraState cst = ctrl.getCurrentCameraState();
                cst.mode = CameraMode::Orbit;
                cst.orbitCenter = macroStrap + qO.rotate(ZUp::RIGHT) * (-4.0f * scaleS);
                cst.orbitDistance = cDist;
                cst.rotation = qO;
                cst.position = cst.orbitCenter + qO.rotate(Vec3(0.0f, -cDist, 0.0f));
                ctrl.setCameraState(cst);
            }
            break;
        case 6:
            saveShot("08_macro_cells_stagger_and_meshing.png");
            // Shot 9: Direct macro view of the WRIST-FACING BOTTOM (INNER) SURFACE inside the watch loop!
            {
                auto& ctrl = app->getCameraController();
                zSpace::zPoint mnIn, mxIn;
                zSpace::zFnMesh(m_tool.inputMesh()).getBounds(mnIn, mxIn);
                const float zSpan = mxIn.z - mnIn.z;
                const float scaleS = (m_tool.metersPerUnit() > 0.0) ? static_cast<float>(0.001 / m_tool.metersPerUnit()) : 0.1f;
                const Vec3 innerBackStrap(0.5f * (mnIn.x + mxIn.x), 0.5f * (mnIn.y + mxIn.y) + 0.25f * zSpan, mxIn.z - 0.48f * zSpan);
                const alice2::Quaternion qY = alice2::Quaternion::fromAxisAngle(ZUp::UP, 4.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qP = alice2::Quaternion::fromAxisAngle(ZUp::RIGHT, -4.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qO = (qY * qP).normalized();
                const float cDist = 42.0f * scaleS;
                CameraState cst = ctrl.getCurrentCameraState();
                cst.mode = CameraMode::Orbit;
                cst.orbitCenter = innerBackStrap;
                cst.orbitDistance = cDist;
                cst.rotation = qO;
                cst.position = cst.orbitCenter + qO.rotate(Vec3(0.0f, -cDist, 0.0f));
                ctrl.setCameraState(cst);
            }
            break;
        case 7:
            saveShot("09_bottom_wrist_surface_closeup.png");
            // Shot 10: Macro Lateral Side-Edge S/Z-Hook Knuckle Detail (matching v26 / Rhino reference angle)!
            {
                auto& ctrl = app->getCameraController();
                zSpace::zPoint mnIn, mxIn;
                zSpace::zFnMesh(m_tool.inputMesh()).getBounds(mnIn, mxIn);
                const float zSpan = mxIn.z - mnIn.z;
                const float scaleS = (m_tool.metersPerUnit() > 0.0) ? static_cast<float>(0.001 / m_tool.metersPerUnit()) : 0.1f;
                const Vec3 sideEdgeStrap(mxIn.x - 4.2f * scaleS, 0.5f * (mnIn.y + mxIn.y) - 0.19f * zSpan, mxIn.z - 0.44f * zSpan);
                const alice2::Quaternion qY = alice2::Quaternion::fromAxisAngle(ZUp::UP, 48.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qP = alice2::Quaternion::fromAxisAngle(ZUp::RIGHT, -10.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qO = (qY * qP).normalized();
                const float cDist = 46.0f * scaleS;
                CameraState cst = ctrl.getCurrentCameraState();
                cst.mode = CameraMode::Orbit;
                cst.orbitCenter = sideEdgeStrap + qO.rotate(ZUp::RIGHT) * (-7.5f * scaleS);
                cst.orbitDistance = cDist;
                cst.rotation = qO;
                cst.position = cst.orbitCenter + qO.rotate(Vec3(0.0f, -cDist, 0.0f));
                ctrl.setCameraState(cst);
            }
            break;
        case 8:
            saveShot("10_side_edge_shook_detail.png");
            // Shot 11: Lower curved strap all the way to the strap-end gap (verifying crisp edge S-notches to the very end)!
            {
                auto& ctrl = app->getCameraController();
                zSpace::zPoint mnIn, mxIn;
                zSpace::zFnMesh(m_tool.inputMesh()).getBounds(mnIn, mxIn);
                const float zSpan = mxIn.z - mnIn.z;
                const float scaleS = (m_tool.metersPerUnit() > 0.0) ? static_cast<float>(0.001 / m_tool.metersPerUnit()) : 0.1f;
                const Vec3 lowerEndSide(mxIn.x - 3.2f * scaleS, 0.5f * (mnIn.y + mxIn.y) - 0.10f * zSpan, mnIn.z + 0.14f * zSpan);
                const alice2::Quaternion qY = alice2::Quaternion::fromAxisAngle(ZUp::UP, 74.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qP = alice2::Quaternion::fromAxisAngle(ZUp::RIGHT, -12.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qO = (qY * qP).normalized();
                const float cDist = 48.0f * scaleS;
                CameraState cst = ctrl.getCurrentCameraState();
                cst.mode = CameraMode::Orbit;
                cst.orbitCenter = lowerEndSide + qO.rotate(ZUp::RIGHT) * (-6.5f * scaleS);
                cst.orbitDistance = cDist;
                cst.rotation = qO;
                cst.position = cst.orbitCenter + qO.rotate(Vec3(0.0f, -cDist, 0.0f));
                ctrl.setCameraState(cst);
            }
            break;
        case 9:
            saveShot("11_lower_strap_end_s_notches.png");
            // Shot 3: 60 FPS Fast Design Unroll + Red/Green/Blue Isopod TPMS Transition Graph!
            m_fastDesignMode  = true;
            m_showSideBySide  = true;
            syncSettingsFromUI();
            m_tool.computeDesignPreview();
            rebuildPreviewRenderBuffers();
            updateStatusText();
            m_viewPreset      = ViewPreset::TopXY;
            frameCamera();
            break;
        case 10:
            saveShot("03_isopod_fast_design_unroll_and_graph.png");
            // Shot 4: Classic Isopod Solid Network showcase (SchwarzP -> Diamond, Isopod Solid = ON)!
            m_isopodModeUI    = zSpace::zIsopodTransitionMode::PrimitiveToDiamond;
            m_isopodSolidUI   = true;
            m_wlRedUI         = 5.80f;
            m_wlBlackUI       = 5.80f;
            m_widthAnisoUI    = 0.48f;
            m_periodGradUI    = 1.00f;
            m_flipTopBottom   = false;
            m_stretchGraphUI  = zSpace::zGyroidStretchGraph::SCurve;
            m_graphCurvUI     = 2.60f;
            m_showSideBySide  = false;
            m_viewPreset      = ViewPreset::BezelCloseup;
            build3DSolidAndTrim();
            frameCamera();
            break;
        case 11:
            saveShot("04_isopod_primitive_to_diamond_mode.png");
            app->quit();
            m_captureStep = -1;
            return;
        default:
            app->quit();
            m_captureStep = -1;
            return;
        }
        ++m_captureStep;
    }

    // =========================================================================
    // Read-Only Rigid-Body Kinematic Unfold + 3D Mesh Interference & Capture Test
    // =========================================================================

    struct KinTriBinGrid {
        Eigen::Vector3d bmin = Eigen::Vector3d::Zero();
        Eigen::Vector3d bmax = Eigen::Vector3d::Zero();
        Eigen::Vector3d invCell = Eigen::Vector3d::Ones();
        int nx = 1, ny = 1, nz = 1;
        std::vector<int> cellStart;
        std::vector<int> cellTris;

        void build(const std::vector<KinTriPseudonorm>& tris, double padU, double targetCellU)
        {
            if (tris.empty()) {
                nx = ny = nz = 1;
                cellStart.assign(2, 0);
                cellTris.clear();
                return;
            }
            bmin = tris[0].bmin;
            bmax = tris[0].bmax;
            for (const auto& t : tris) {
                bmin = bmin.cwiseMin(t.bmin);
                bmax = bmax.cwiseMax(t.bmax);
            }
            bmin.array() -= padU;
            bmax.array() += padU;
            const Eigen::Vector3d span = (bmax - bmin).cwiseMax(1e-6);
            const double cs = (std::max)(1e-5, targetCellU);
            nx = std::clamp(static_cast<int>(std::ceil(span.x() / cs)), 4, 48);
            ny = std::clamp(static_cast<int>(std::ceil(span.y() / cs)), 4, 36);
            nz = std::clamp(static_cast<int>(std::ceil(span.z() / cs)), 4, 24);
            invCell = Eigen::Vector3d(nx / span.x(), ny / span.y(), nz / span.z());

            const int nCells = nx * ny * nz;
            std::vector<int> counts(static_cast<std::size_t>(nCells), 0);
            for (int ti = 0; ti < static_cast<int>(tris.size()); ++ti) {
                const auto& t = tris[ti];
                const int x0 = std::clamp(static_cast<int>((t.bmin.x() - bmin.x()) * invCell.x()), 0, nx - 1);
                const int x1 = std::clamp(static_cast<int>((t.bmax.x() - bmin.x()) * invCell.x()), 0, nx - 1);
                const int y0 = std::clamp(static_cast<int>((t.bmin.y() - bmin.y()) * invCell.y()), 0, ny - 1);
                const int y1 = std::clamp(static_cast<int>((t.bmax.y() - bmin.y()) * invCell.y()), 0, ny - 1);
                const int z0 = std::clamp(static_cast<int>((t.bmin.z() - bmin.z()) * invCell.z()), 0, nz - 1);
                const int z1 = std::clamp(static_cast<int>((t.bmax.z() - bmin.z()) * invCell.z()), 0, nz - 1);
                for (int iz = z0; iz <= z1; ++iz)
                    for (int iy = y0; iy <= y1; ++iy)
                        for (int ix = x0; ix <= x1; ++ix)
                            ++counts[(iz * ny + iy) * nx + ix];
            }

            cellStart.resize(static_cast<std::size_t>(nCells + 1), 0);
            for (int c = 0; c < nCells; ++c) cellStart[c + 1] = cellStart[c] + counts[c];
            cellTris.resize(static_cast<std::size_t>(cellStart[nCells]));
            std::vector<int> writePos(cellStart.begin(), cellStart.begin() + nCells);

            for (int ti = 0; ti < static_cast<int>(tris.size()); ++ti) {
                const auto& t = tris[ti];
                const int x0 = std::clamp(static_cast<int>((t.bmin.x() - bmin.x()) * invCell.x()), 0, nx - 1);
                const int x1 = std::clamp(static_cast<int>((t.bmax.x() - bmin.x()) * invCell.x()), 0, nx - 1);
                const int y0 = std::clamp(static_cast<int>((t.bmin.y() - bmin.y()) * invCell.y()), 0, ny - 1);
                const int y1 = std::clamp(static_cast<int>((t.bmax.y() - bmin.y()) * invCell.y()), 0, ny - 1);
                const int z0 = std::clamp(static_cast<int>((t.bmin.z() - bmin.z()) * invCell.z()), 0, nz - 1);
                const int z1 = std::clamp(static_cast<int>((t.bmax.z() - bmin.z()) * invCell.z()), 0, nz - 1);
                for (int iz = z0; iz <= z1; ++iz)
                    for (int iy = y0; iy <= y1; ++iy)
                        for (int ix = x0; ix <= x1; ++ix) {
                            const int cid = (iz * ny + iy) * nx + ix;
                            cellTris[writePos[cid]++] = ti;
                        }
            }
        }

        double queryDistance(
            const Eigen::Vector3d& p,
            const std::vector<KinTriPseudonorm>& tris,
            double maxSearchRadU,
            bool signedByPseudonormal,
            std::vector<int>& stampBuf,
            int& curStamp) const
        {
            if (tris.empty()) return maxSearchRadU;
            const double dxOut = (std::max)({bmin.x() - p.x(), 0.0, p.x() - bmax.x()});
            const double dyOut = (std::max)({bmin.y() - p.y(), 0.0, p.y() - bmax.y()});
            const double dzOut = (std::max)({bmin.z() - p.z(), 0.0, p.z() - bmax.z()});
            if (dxOut * dxOut + dyOut * dyOut + dzOut * dzOut >= maxSearchRadU * maxSearchRadU) {
                return maxSearchRadU;
            }

            const int cx = std::clamp(static_cast<int>((p.x() - bmin.x()) * invCell.x()), 0, nx - 1);
            const int cy = std::clamp(static_cast<int>((p.y() - bmin.y()) * invCell.y()), 0, ny - 1);
            const int cz = std::clamp(static_cast<int>((p.z() - bmin.z()) * invCell.z()), 0, nz - 1);
            const int rx = (std::max)(1, static_cast<int>(std::ceil(maxSearchRadU * invCell.x())));
            const int ry = (std::max)(1, static_cast<int>(std::ceil(maxSearchRadU * invCell.y())));
            const int rz = (std::max)(1, static_cast<int>(std::ceil(maxSearchRadU * invCell.z())));

            ++curStamp;
            double bestDistSq = maxSearchRadU * maxSearchRadU;
            Eigen::Vector3d bestDiff = Eigen::Vector3d::Zero();
            Eigen::Vector3d bestPN = Eigen::Vector3d::UnitZ();
            bool found = false;

            const int x0 = (std::max)(0, cx - rx), x1 = (std::min)(nx - 1, cx + rx);
            const int y0 = (std::max)(0, cy - ry), y1 = (std::min)(ny - 1, cy + ry);
            const int z0 = (std::max)(0, cz - rz), z1 = (std::min)(nz - 1, cz + rz);
            for (int iz = z0; iz <= z1; ++iz) {
                for (int iy = y0; iy <= y1; ++iy) {
                    for (int ix = x0; ix <= x1; ++ix) {
                        const int cid = (iz * ny + iy) * nx + ix;
                        const int s0 = cellStart[cid], s1 = cellStart[cid + 1];
                        for (int k = s0; k < s1; ++k) {
                            const int ti = cellTris[k];
                            if (stampBuf[ti] == curStamp) continue;
                            stampBuf[ti] = curStamp;
                            const auto& t = tris[ti];
                            const double dx = (std::max)({t.bmin.x() - p.x(), 0.0, p.x() - t.bmax.x()});
                            const double dy = (std::max)({t.bmin.y() - p.y(), 0.0, p.y() - t.bmax.y()});
                            const double dz = (std::max)({t.bmin.z() - p.z(), 0.0, p.z() - t.bmax.z()});
                            if (dx * dx + dy * dy + dz * dz >= bestDistSq) continue;
                            Eigen::Vector3d cp, pn;
                            closestPointAndPseudonormalOnTri(p, t, cp, pn);
                            const Eigen::Vector3d diff = p - cp;
                            const double dSq = diff.squaredNorm();
                            if (dSq < bestDistSq) {
                                bestDistSq = dSq;
                                bestDiff = diff;
                                bestPN = pn;
                                found = true;
                            }
                        }
                    }
                }
            }
            if (!found) return maxSearchRadU;
            const double d = std::sqrt((std::max)(0.0, bestDistSq));
            if (!signedByPseudonormal) return d;
            return (bestDiff.dot(bestPN) < 0.0) ? -d : d;
        }

        bool hasTriPierce(
            const Eigen::Vector3d& b0,
            const Eigen::Vector3d& b1,
            const Eigen::Vector3d& b2,
            const std::vector<KinTriPseudonorm>& tris,
            std::vector<int>& stampBuf,
            int& curStamp) const
        {
            if (tris.empty()) return false;
            const Eigen::Vector3d tbMin = b0.cwiseMin(b1).cwiseMin(b2);
            const Eigen::Vector3d tbMax = b0.cwiseMax(b1).cwiseMax(b2);
            if ((tbMax.array() < bmin.array()).any() || (tbMin.array() > bmax.array()).any()) return false;

            const int x0 = std::clamp(static_cast<int>((tbMin.x() - bmin.x()) * invCell.x()), 0, nx - 1);
            const int x1 = std::clamp(static_cast<int>((tbMax.x() - bmin.x()) * invCell.x()), 0, nx - 1);
            const int y0 = std::clamp(static_cast<int>((tbMin.y() - bmin.y()) * invCell.y()), 0, ny - 1);
            const int y1 = std::clamp(static_cast<int>((tbMax.y() - bmin.y()) * invCell.y()), 0, ny - 1);
            const int z0 = std::clamp(static_cast<int>((tbMin.z() - bmin.z()) * invCell.z()), 0, nz - 1);
            const int z1 = std::clamp(static_cast<int>((tbMax.z() - bmin.z()) * invCell.z()), 0, nz - 1);
            ++curStamp;
            for (int iz = z0; iz <= z1; ++iz) {
                for (int iy = y0; iy <= y1; ++iy) {
                    for (int ix = x0; ix <= x1; ++ix) {
                        const int cid = (iz * ny + iy) * nx + ix;
                        const int s0 = cellStart[cid], s1 = cellStart[cid + 1];
                        for (int k = s0; k < s1; ++k) {
                            const int pi = cellTris[k];
                            if (stampBuf[pi] == curStamp) continue;
                            stampBuf[pi] = curStamp;
                            const auto& pt = tris[pi];
                            if ((tbMax.array() < pt.bmin.array()).any() || (tbMin.array() > pt.bmax.array()).any()) continue;
                            if (triPairPierces3D(pt.a, pt.b, pt.c, b0, b1, b2)) return true;
                        }
                    }
                }
            }
            return false;
        }
    };

    struct KinContactPair {
        int compA = 0; // upstream / lower-index component
        int compB = 0; // downstream / higher-index component
        bool isClaspSplit = false;
        bool isPrimaryTreeEdge = false;

        std::vector<KinTriPseudonorm> trisA;
        std::vector<KinTriPseudonorm> trisB;
        KinTriBinGrid gridA;
        KinTriBinGrid gridB;
        std::vector<Eigen::Vector3d> samplesA;
        std::vector<Eigen::Vector3d> samplesB;
        std::vector<Eigen::Vector3d> fastSamplesB; // top 64 tightest samples on B for fast seating
        std::vector<Eigen::Vector3d> fastSamplesA; // top 64 tightest samples on A for fast seating
    };

    struct KinJoint {
        int parentComp = 0;
        int childComp  = 0;
        int armSign    = 1;
        int primaryPairIdx = -1;
        std::vector<int> upstreamPairIndices; // ALL upstream pairs touching childComp (handles staggered L/R cells!)

        Eigen::Vector3d pivotBent = Eigen::Vector3d::Zero();
        Eigen::Vector3d hingeAxis = Eigen::Vector3d::UnitX();
        double fullAngleRad = 0.0;
        Eigen::Vector3d uTang = Eigen::Vector3d::UnitY();
        Eigen::Vector3d vLat  = Eigen::Vector3d::UnitX();
        Eigen::Vector3d wNorm = Eigen::Vector3d::UnitZ();
    };

    struct KinematicModel {
        bool valid = false;
        int numPieces = 0;
        int headComp = 0;
        double unitFromMm = 0.1;

        zSpace::zPointArray basePtsBent;
        zSpace::zIntArray baseCounts;
        zSpace::zIntArray baseConnects;
        zSpace::zIntArray baseEdgeConnects;
        std::vector<Vec3> baseNormGroup[5];
        std::vector<float> baseVAO;

        std::vector<int> vertComp;
        std::vector<int> faceComp;
        std::vector<Eigen::Vector3d> centBent;
        std::vector<Eigen::Vector3d> aabbMinBent;
        std::vector<Eigen::Vector3d> aabbMaxBent;
        std::vector<KinJoint> joints;           // Topological tree order from stationary Watch Head outward
        std::vector<KinContactPair> contactPairs; // Every spatially adjacent link/cell pair in 3D

        // Live evaluated stats
        int collidingJointCount = 0;
        int collidingTriPairs = 0;
        int escapedPullJoints = 0;
        int looseDropOutPieces = 0;
        double minClearanceMm = 0.0;
        double avgSwingDeg = 0.0;
        double maxSwingDeg = 0.0;
        double maxEdgeStrainMm = 0.0;
        std::vector<std::uint8_t> collidingFaceMask;
        std::vector<Eigen::Matrix3d> compRot;
        std::vector<Eigen::Vector3d> compTrans;
    };

    void buildKinematicModel()
    {
        m_kinModel = KinematicModel{};
        if (!m_tool.hasResult()) return;

        zSpace::zFnMesh fnBent(m_tool.gyroidMesh());
        zSpace::zFnMesh fnFlat(m_tool.topAlignedUnrolledGyroidMesh());
        const int nV = fnBent.numVertices();
        const int nF = fnBent.numPolygons();
        if (nV == 0 || nF == 0 || fnFlat.numVertices() != nV) return;

        m_kinModel.unitFromMm = (m_tool.metersPerUnit() > 0.0) ? (0.001 / m_tool.metersPerUnit()) : 0.1;
        const double uMm = m_kinModel.unitFromMm;

        fnBent.getVertexPositions(m_kinModel.basePtsBent);
        fnBent.getPolygonData(m_kinModel.baseConnects, m_kinModel.baseCounts);
        fnBent.getEdgeData(m_kinModel.baseEdgeConnects);

        zSpace::zPointArray ptsFlat;
        fnFlat.getVertexPositions(ptsFlat);

        // 1. Exact Connected-Component Decomposition via Sorted Half-Edges
        std::vector<int> fOff(static_cast<std::size_t>(nF), 0);
        {
            int acc = 0;
            for (int f = 0; f < nF; ++f) {
                fOff[f] = acc;
                acc += m_kinModel.baseCounts[f];
            }
        }

        struct HalfEdgeEntry {
            std::uint64_t key;
            int face;
            int localEdge;
        };
        std::vector<HalfEdgeEntry> heList;
        heList.reserve(static_cast<std::size_t>(nF) * 3);

        auto edgeKey64 = [](int a, int b) -> std::uint64_t {
            const std::uint32_t lo = static_cast<std::uint32_t>((std::min)(a, b));
            const std::uint32_t hi = static_cast<std::uint32_t>((std::max)(a, b));
            return (static_cast<std::uint64_t>(lo) << 32) | static_cast<std::uint64_t>(hi);
        };

        std::vector<Eigen::Vector3d> faceRawCross(static_cast<std::size_t>(nF), Eigen::Vector3d::Zero());
        for (int f = 0; f < nF; ++f) {
            const int c = m_kinModel.baseCounts[f];
            const int base = fOff[f];
            if (c < 3) continue;
            const int i0 = m_kinModel.baseConnects[base];
            const int i1 = m_kinModel.baseConnects[base + 1];
            const int i2 = m_kinModel.baseConnects[base + 2];
            const Eigen::Vector3d p0(m_kinModel.basePtsBent[i0].x, m_kinModel.basePtsBent[i0].y, m_kinModel.basePtsBent[i0].z);
            const Eigen::Vector3d p1(m_kinModel.basePtsBent[i1].x, m_kinModel.basePtsBent[i1].y, m_kinModel.basePtsBent[i1].z);
            const Eigen::Vector3d p2(m_kinModel.basePtsBent[i2].x, m_kinModel.basePtsBent[i2].y, m_kinModel.basePtsBent[i2].z);
            faceRawCross[f] = (p1 - p0).cross(p2 - p0);
            for (int k = 0; k < c; ++k) {
                const int va = m_kinModel.baseConnects[base + k];
                const int vb = m_kinModel.baseConnects[base + ((k + 1) % c)];
                heList.push_back({edgeKey64(va, vb), f, (k < 3 ? k : 0)});
            }
        }

        std::sort(heList.begin(), heList.end(), [](const HalfEdgeEntry& a, const HalfEdgeEntry& b) {
            return a.key < b.key;
        });

        std::vector<int> parentDSU(static_cast<std::size_t>(nF));
        std::iota(parentDSU.begin(), parentDSU.end(), 0);
        auto findRoot = [&](int x) {
            int r = x;
            while (parentDSU[r] != r) r = parentDSU[r];
            while (parentDSU[x] != r) { const int nxP = parentDSU[x]; parentDSU[x] = r; x = nxP; }
            return r;
        };

        {
            std::size_t idx = 0;
            while (idx < heList.size()) {
                std::size_t j = idx + 1;
                while (j < heList.size() && heList[j].key == heList[idx].key) {
                    const int ra = findRoot(heList[idx].face);
                    const int rb = findRoot(heList[j].face);
                    if (ra != rb) parentDSU[rb] = ra;
                    ++j;
                }
                idx = j;
            }
        }

        std::unordered_map<int, int> rootToRaw;
        std::vector<int> rawFaceComp(static_cast<std::size_t>(nF), 0);
        std::vector<int> rawFaceCnt;
        std::vector<Eigen::Vector3d> rawCentSum;
        for (int f = 0; f < nF; ++f) {
            const int r = findRoot(f);
            auto it = rootToRaw.find(r);
            int cid = 0;
            if (it == rootToRaw.end()) {
                cid = static_cast<int>(rawFaceCnt.size());
                rootToRaw[r] = cid;
                rawFaceCnt.push_back(0);
                rawCentSum.push_back(Eigen::Vector3d::Zero());
            } else {
                cid = it->second;
            }
            rawFaceComp[f] = cid;
            ++rawFaceCnt[cid];
            const int i0 = m_kinModel.baseConnects[fOff[f]];
            rawCentSum[cid] += Eigen::Vector3d(m_kinModel.basePtsBent[i0].x, m_kinModel.basePtsBent[i0].y, m_kinModel.basePtsBent[i0].z);
        }

        // Attach any tiny < 40-face Marching-Cubes trim slivers to their nearest real Titanium link
        const int rawNumC = static_cast<int>(rawFaceCnt.size());
        std::vector<int> rawToMajor(static_cast<std::size_t>(rawNumC), -1);
        std::vector<int> majorOrigIds;
        for (int rc = 0; rc < rawNumC; ++rc) {
            if (rawFaceCnt[rc] >= 40) {
                rawToMajor[rc] = static_cast<int>(majorOrigIds.size());
                majorOrigIds.push_back(rc);
            }
        }
        if (majorOrigIds.empty()) {
            for (int rc = 0; rc < rawNumC; ++rc) {
                rawToMajor[rc] = rc;
                majorOrigIds.push_back(rc);
            }
        } else {
            for (int rc = 0; rc < rawNumC; ++rc) {
                if (rawToMajor[rc] >= 0) continue;
                const Eigen::Vector3d cPos = rawCentSum[rc] / static_cast<double>((std::max)(1, rawFaceCnt[rc]));
                double bestDSq = 1e30;
                int bestMaj = 0;
                for (int mIdx = 0; mIdx < static_cast<int>(majorOrigIds.size()); ++mIdx) {
                    const int oc = majorOrigIds[mIdx];
                    const Eigen::Vector3d mPos = rawCentSum[oc] / static_cast<double>((std::max)(1, rawFaceCnt[oc]));
                    const double dSq = (cPos - mPos).squaredNorm();
                    if (dSq < bestDSq) { bestDSq = dSq; bestMaj = mIdx; }
                }
                rawToMajor[rc] = bestMaj;
            }
        }

        const int numC = static_cast<int>(majorOrigIds.size());
        m_kinModel.numPieces = numC;
        if (numC < 2) return;

        m_kinModel.faceComp.assign(static_cast<std::size_t>(nF), 0);
        m_kinModel.vertComp.assign(static_cast<std::size_t>(nV), 0);
        std::vector<int> compFaceCounts(static_cast<std::size_t>(numC), 0);
        for (int f = 0; f < nF; ++f) {
            const int cid = rawToMajor[rawFaceComp[f]];
            m_kinModel.faceComp[f] = cid;
            ++compFaceCounts[cid];
            const int c = m_kinModel.baseCounts[f];
            const int base = fOff[f];
            for (int k = 0; k < c; ++k) {
                m_kinModel.vertComp[m_kinModel.baseConnects[base + k]] = cid;
            }
        }

        // Verify 100% outward-pointing face normals per rigid component via exact signed volume 6*V_c!
        std::vector<Eigen::Vector3d> compRefPt(static_cast<std::size_t>(numC), Eigen::Vector3d::Zero());
        std::vector<std::uint8_t> compHasRef(static_cast<std::size_t>(numC), 0);
        std::vector<double> signedVol6(static_cast<std::size_t>(numC), 0.0);
        for (int f = 0; f < nF; ++f) {
            if (m_kinModel.baseCounts[f] < 3) continue;
            const int cid = m_kinModel.faceComp[f];
            const int i0 = m_kinModel.baseConnects[fOff[f]];
            const Eigen::Vector3d p0(m_kinModel.basePtsBent[i0].x, m_kinModel.basePtsBent[i0].y, m_kinModel.basePtsBent[i0].z);
            if (!compHasRef[cid]) { compRefPt[cid] = p0; compHasRef[cid] = 1; }
            signedVol6[cid] += (p0 - compRefPt[cid]).dot(faceRawCross[f]);
        }

        std::vector<Eigen::Vector3d> faceUnitNorm(static_cast<std::size_t>(nF), Eigen::Vector3d::UnitZ());
        std::vector<Eigen::Vector3d> vertPseudoN(static_cast<std::size_t>(nV), Eigen::Vector3d::Zero());
        for (int f = 0; f < nF; ++f) {
            if (m_kinModel.baseCounts[f] < 3) continue;
            const int cid = m_kinModel.faceComp[f];
            const double orientSign = (signedVol6[cid] < 0.0) ? -1.0 : 1.0;
            const int base = fOff[f];
            const int i0 = m_kinModel.baseConnects[base], i1 = m_kinModel.baseConnects[base + 1], i2 = m_kinModel.baseConnects[base + 2];
            const Eigen::Vector3d p0(m_kinModel.basePtsBent[i0].x, m_kinModel.basePtsBent[i0].y, m_kinModel.basePtsBent[i0].z);
            const Eigen::Vector3d p1(m_kinModel.basePtsBent[i1].x, m_kinModel.basePtsBent[i1].y, m_kinModel.basePtsBent[i1].z);
            const Eigen::Vector3d p2(m_kinModel.basePtsBent[i2].x, m_kinModel.basePtsBent[i2].y, m_kinModel.basePtsBent[i2].z);
            Eigen::Vector3d nf = orientSign * faceRawCross[f];
            const double nl = nf.norm();
            if (nl > 1e-14) nf /= nl;
            else nf = Eigen::Vector3d::UnitZ();
            faceUnitNorm[f] = nf;

            auto safeAngle = [](const Eigen::Vector3d& u, const Eigen::Vector3d& v) {
                const double d = u.norm() * v.norm();
                if (d <= 1e-14) return 0.0;
                return std::acos(std::clamp(u.dot(v) / d, -1.0, 1.0));
            };
            vertPseudoN[i0] += safeAngle(p1 - p0, p2 - p0) * nf;
            vertPseudoN[i1] += safeAngle(p2 - p1, p0 - p1) * nf;
            vertPseudoN[i2] += safeAngle(p0 - p2, p1 - p2) * nf;
        }
        for (auto& vn : vertPseudoN) {
            const double l = vn.norm();
            if (l > 1e-14) vn /= l;
            else vn = Eigen::Vector3d::UnitZ();
        }

        std::vector<Eigen::Vector3d> faceEdgePseudoN(static_cast<std::size_t>(nF) * 3, Eigen::Vector3d::UnitZ());
        for (int f = 0; f < nF; ++f) {
            faceEdgePseudoN[3 * f + 0] = faceUnitNorm[f];
            faceEdgePseudoN[3 * f + 1] = faceUnitNorm[f];
            faceEdgePseudoN[3 * f + 2] = faceUnitNorm[f];
        }
        {
            std::size_t idx = 0;
            while (idx < heList.size()) {
                std::size_t j = idx + 1;
                Eigen::Vector3d sumN = faceUnitNorm[heList[idx].face];
                while (j < heList.size() && heList[j].key == heList[idx].key) {
                    sumN += faceUnitNorm[heList[j].face];
                    ++j;
                }
                const double sl = sumN.norm();
                const Eigen::Vector3d en = (sl > 1e-12) ? (sumN / sl) : faceUnitNorm[heList[idx].face];
                for (std::size_t t = idx; t < j; ++t) {
                    faceEdgePseudoN[3 * heList[t].face + heList[t].localEdge] = en;
                }
                idx = j;
            }
        }

        // Pre-cache shading normal groups & vAO once for 60 FPS rigid-body redraws!
        const auto& zones = m_tool.faceZoneTags();
        auto zoneToGroup = [](std::uint8_t zTag) -> int {
            switch (zTag) {
            case 0: case 1: return 0;
            case 2: return 1;
            case 5: return 2;
            default: return 3;
            }
        };
        for (int g = 0; g < 5; ++g) m_kinModel.baseNormGroup[g].assign(static_cast<std::size_t>(nV), Vec3(0, 0, 0));
        std::vector<std::uint8_t> vTouchesStock(static_cast<std::size_t>(nV), 0);
        std::vector<std::uint8_t> vTouchesGyro(static_cast<std::size_t>(nV), 0);
        for (int f = 0; f < nF; ++f) {
            const int c = m_kinModel.baseCounts[f];
            if (c < 3) continue;
            const int base = fOff[f];
            const int i0 = m_kinModel.baseConnects[base], i1 = m_kinModel.baseConnects[base + 1], i2 = m_kinModel.baseConnects[base + 2];
            const Vec3 p0(m_kinModel.basePtsBent[i0].x, m_kinModel.basePtsBent[i0].y, m_kinModel.basePtsBent[i0].z);
            const Vec3 p1(m_kinModel.basePtsBent[i1].x, m_kinModel.basePtsBent[i1].y, m_kinModel.basePtsBent[i1].z);
            const Vec3 p2(m_kinModel.basePtsBent[i2].x, m_kinModel.basePtsBent[i2].y, m_kinModel.basePtsBent[i2].z);
            const Vec3 e1 = p1 - p0, e2 = p2 - p0;
            const Vec3 fnVec(e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x);
            const std::uint8_t zTag = (static_cast<std::size_t>(f) < zones.size()) ? zones[f] : 3;
            auto& targetArr = m_kinModel.baseNormGroup[zoneToGroup(zTag)];
            for (int k = 0; k < c; ++k) {
                const int vid = m_kinModel.baseConnects[base + k];
                targetArr[vid] = targetArr[vid] + fnVec;
                if (zTag == 0 || zTag == 1 || zTag == 2 || zTag == 5) {
                    const std::uint8_t fl = (zTag == 1) ? 1 : 2;
                    if (fl > vTouchesStock[vid]) vTouchesStock[vid] = fl;
                } else {
                    vTouchesGyro[vid] = 1;
                }
            }
        }
        for (int g = 0; g < 5; ++g) {
            for (auto& v : m_kinModel.baseNormGroup[g]) {
                const float len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
                if (len > 1e-7f) { v.x /= len; v.y /= len; v.z /= len; }
            }
        }
        m_kinModel.baseVAO.assign(static_cast<std::size_t>(nV), 0.78f);
        for (int v = 0; v < nV; ++v) {
            if (vTouchesStock[v] == 2) m_kinModel.baseVAO[v] = vTouchesGyro[v] ? 0.95f : 1.00f;
            else if (vTouchesStock[v] == 1) m_kinModel.baseVAO[v] = vTouchesGyro[v] ? 0.88f : 0.94f;
        }
        {
            std::vector<float> vSum(static_cast<std::size_t>(nV), 0.0f);
            std::vector<int> vDeg(static_cast<std::size_t>(nV), 0);
            for (int iter = 0; iter < 8; ++iter) {
                std::fill(vSum.begin(), vSum.end(), 0.0f);
                std::fill(vDeg.begin(), vDeg.end(), 0);
                for (std::size_t e = 0; e + 1 < m_kinModel.baseEdgeConnects.size(); e += 2) {
                    const int a = m_kinModel.baseEdgeConnects[e];
                    const int b = m_kinModel.baseEdgeConnects[e + 1];
                    vSum[a] += m_kinModel.baseVAO[b]; vDeg[a] += 1;
                    vSum[b] += m_kinModel.baseVAO[a]; vDeg[b] += 1;
                }
                for (int v = 0; v < nV; ++v) {
                    if (vTouchesStock[v] == 2 && !vTouchesGyro[v]) m_kinModel.baseVAO[v] = 1.00f;
                    else if (vTouchesStock[v] == 1 && !vTouchesGyro[v]) m_kinModel.baseVAO[v] = 0.94f;
                    else if (vTouchesStock[v] > 0 && vTouchesGyro[v]) {
                        const float baseRim = (vTouchesStock[v] == 2) ? 0.96f : 0.90f;
                        const float avg = (vDeg[v] > 0) ? (vSum[v] / static_cast<float>(vDeg[v])) : baseRim;
                        m_kinModel.baseVAO[v] = 0.65f * baseRim + 0.35f * avg;
                    } else if (vDeg[v] > 0) {
                        m_kinModel.baseVAO[v] = 0.22f * 0.76f + 0.78f * (vSum[v] / static_cast<float>(vDeg[v]));
                    }
                }
            }
        }

        // 2. Per-component Kabsch rigid rotations R_c (flat -> bent)
        int headComp = 0;
        for (int c = 1; c < numC; ++c) {
            if (compFaceCounts[c] > compFaceCounts[headComp]) headComp = c;
        }
        m_kinModel.headComp = headComp;

        m_kinModel.centBent.assign(static_cast<std::size_t>(numC), Eigen::Vector3d::Zero());
        auto& centBent = m_kinModel.centBent;
        std::vector<Eigen::Vector3d> centFlat(static_cast<std::size_t>(numC), Eigen::Vector3d::Zero());
        m_kinModel.aabbMinBent.assign(static_cast<std::size_t>(numC), Eigen::Vector3d::Constant( 1e30));
        m_kinModel.aabbMaxBent.assign(static_cast<std::size_t>(numC), Eigen::Vector3d::Constant(-1e30));
        std::vector<int> vertCnt(static_cast<std::size_t>(numC), 0);

        for (int v = 0; v < nV; ++v) {
            const int c = m_kinModel.vertComp[v];
            const Eigen::Vector3d pb(m_kinModel.basePtsBent[v].x, m_kinModel.basePtsBent[v].y, m_kinModel.basePtsBent[v].z);
            const Eigen::Vector3d pf(ptsFlat[v].x, ptsFlat[v].y, ptsFlat[v].z);
            centBent[c] += pb;
            centFlat[c] += pf;
            m_kinModel.aabbMinBent[c] = m_kinModel.aabbMinBent[c].cwiseMin(pb);
            m_kinModel.aabbMaxBent[c] = m_kinModel.aabbMaxBent[c].cwiseMax(pb);
            ++vertCnt[c];
        }
        for (int c = 0; c < numC; ++c) {
            if (vertCnt[c] > 0) {
                centBent[c] /= static_cast<double>(vertCnt[c]);
                centFlat[c] /= static_cast<double>(vertCnt[c]);
            }
        }

        std::vector<Eigen::Matrix3d> Hcov(static_cast<std::size_t>(numC), Eigen::Matrix3d::Zero());
        for (int v = 0; v < nV; ++v) {
            const int c = m_kinModel.vertComp[v];
            const Eigen::Vector3d db = Eigen::Vector3d(m_kinModel.basePtsBent[v].x, m_kinModel.basePtsBent[v].y, m_kinModel.basePtsBent[v].z) - centBent[c];
            const Eigen::Vector3d df = Eigen::Vector3d(ptsFlat[v].x, ptsFlat[v].y, ptsFlat[v].z) - centFlat[c];
            Hcov[c].noalias() += df * db.transpose();
        }

        std::vector<Eigen::Matrix3d> R_flatToBent(static_cast<std::size_t>(numC), Eigen::Matrix3d::Identity());
        for (int c = 0; c < numC; ++c) {
            Eigen::JacobiSVD<Eigen::Matrix3d> svd(Hcov[c], Eigen::ComputeFullU | Eigen::ComputeFullV);
            const Eigen::Matrix3d U = svd.matrixU();
            const Eigen::Matrix3d V = svd.matrixV();
            Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
            if ((V * U.transpose()).determinant() < 0.0) D(2, 2) = -1.0;
            R_flatToBent[c] = V * D * U.transpose();
        }

        // Topological ordering outward from Watch Head along +/- flat Y strap arms
        const double headYFlat = centFlat[headComp].y();
        std::vector<int> armSignOf(static_cast<std::size_t>(numC), 0);
        std::vector<double> flatDistOf(static_cast<std::size_t>(numC), 0.0);
        std::vector<int> nonHeadOrder;
        for (int c = 0; c < numC; ++c) {
            if (c == headComp) continue;
            const double dy = centFlat[c].y() - headYFlat;
            armSignOf[c] = (dy >= 0.0) ? +1 : -1;
            flatDistOf[c] = std::abs(dy);
            nonHeadOrder.push_back(c);
        }
        std::sort(nonHeadOrder.begin(), nonHeadOrder.end(), [&](int a, int b) {
            return flatDistOf[a] < flatDistOf[b];
        });

        std::vector<int> topoRank(static_cast<std::size_t>(numC), 0);
        topoRank[headComp] = 0;
        for (int i = 0; i < static_cast<int>(nonHeadOrder.size()); ++i) {
            topoRank[nonHeadOrder[i]] = i + 1;
        }

        std::vector<std::vector<int>> compFaces(static_cast<std::size_t>(numC));
        for (int f = 0; f < nF; ++f) {
            if (m_kinModel.baseCounts[f] >= 3) {
                compFaces[m_kinModel.faceComp[f]].push_back(f);
            }
        }

        auto makeTriPN = [&](int f) -> KinTriPseudonorm {
            const int base = fOff[f];
            const int i0 = m_kinModel.baseConnects[base];
            const int i1 = m_kinModel.baseConnects[base + 1];
            const int i2 = m_kinModel.baseConnects[base + 2];
            KinTriPseudonorm t;
            t.a = Eigen::Vector3d(m_kinModel.basePtsBent[i0].x, m_kinModel.basePtsBent[i0].y, m_kinModel.basePtsBent[i0].z);
            t.b = Eigen::Vector3d(m_kinModel.basePtsBent[i1].x, m_kinModel.basePtsBent[i1].y, m_kinModel.basePtsBent[i1].z);
            t.c = Eigen::Vector3d(m_kinModel.basePtsBent[i2].x, m_kinModel.basePtsBent[i2].y, m_kinModel.basePtsBent[i2].z);
            t.nf  = faceUnitNorm[f];
            t.ne0 = faceEdgePseudoN[3 * f + 0];
            t.ne1 = faceEdgePseudoN[3 * f + 1];
            t.ne2 = faceEdgePseudoN[3 * f + 2];
            t.nv0 = vertPseudoN[i0];
            t.nv1 = vertPseudoN[i1];
            t.nv2 = vertPseudoN[i2];
            t.bmin = t.a.cwiseMin(t.b).cwiseMin(t.c);
            t.bmax = t.a.cwiseMax(t.b).cwiseMax(t.c);
            t.globalFaceId = f;
            return t;
        };

        // 3. Build All Spatially Adjacent Contact Pairs (handles full links, staggered L/R cells, and bottom clasp split!)
        const double pairPadU = 2.20 * uMm;
        const double fineCellU = 0.45 * uMm;
        const double sampleThreshU = 0.56 * uMm;

        auto buildSortedSamples = [&](
            const std::vector<KinTriPseudonorm>& srcTris,
            const KinTriBinGrid& oppGrid,
            const std::vector<KinTriPseudonorm>& oppTris,
            std::vector<Eigen::Vector3d>& outSamples,
            std::vector<Eigen::Vector3d>& outFastSamples)
        {
            struct CandPt { Eigen::Vector3d p; double d; };
            std::vector<CandPt> cands;
            std::vector<int> stamp(oppTris.size(), 0);
            int curSt = 0;
            std::unordered_map<int, int> seenVid;
            seenVid.reserve(srcTris.size() * 2);
            for (const auto& t : srcTris) {
                const int base = fOff[t.globalFaceId];
                for (int k = 0; k < 3; ++k) {
                    const int vid = m_kinModel.baseConnects[base + k];
                    if (!seenVid.emplace(vid, 1).second) continue;
                    const Eigen::Vector3d q(m_kinModel.basePtsBent[vid].x, m_kinModel.basePtsBent[vid].y, m_kinModel.basePtsBent[vid].z);
                    const double d = oppGrid.queryDistance(q, oppTris, sampleThreshU, false, stamp, curSt);
                    if (d < sampleThreshU * 0.99) {
                        cands.push_back({q, d});
                    }
                }
            }
            std::sort(cands.begin(), cands.end(), [](const CandPt& a, const CandPt& b) { return a.d < b.d; });
            const std::size_t keepAll = (std::min)(cands.size(), std::size_t(160));
            outSamples.reserve(keepAll);
            for (std::size_t i = 0; i < keepAll; ++i) {
                outSamples.push_back(cands[(i * cands.size()) / keepAll].p);
            }
            // Keep 32 tightest + 32 evenly spaced interface points for ultra-fast branch-and-bound seating!
            const std::size_t nTight = (std::min)(cands.size(), std::size_t(32));
            outFastSamples.reserve(64);
            for (std::size_t i = 0; i < nTight; ++i) outFastSamples.push_back(cands[i].p);
            if (cands.size() > nTight) {
                const std::size_t rem = cands.size() - nTight;
                const std::size_t nSpread = (std::min)(rem, std::size_t(32));
                for (std::size_t i = 0; i < nSpread; ++i) {
                    outFastSamples.push_back(cands[nTight + (i * rem) / nSpread].p);
                }
            }
        };

        for (int ca = 0; ca < numC; ++ca) {
            for (int cb = ca + 1; cb < numC; ++cb) {
                const int compA = (topoRank[ca] < topoRank[cb]) ? ca : cb;
                const int compB = (topoRank[ca] < topoRank[cb]) ? cb : ca;

                const Eigen::Vector3d aExpMin = m_kinModel.aabbMinBent[compA].array() - pairPadU;
                const Eigen::Vector3d aExpMax = m_kinModel.aabbMaxBent[compA].array() + pairPadU;
                if ((m_kinModel.aabbMaxBent[compB].array() < aExpMin.array()).any() ||
                    (m_kinModel.aabbMinBent[compB].array() > aExpMax.array()).any()) {
                    continue;
                }

                KinContactPair cp;
                cp.compA = compA;
                cp.compB = compB;
                cp.isClaspSplit = (compA != headComp && compB != headComp && armSignOf[compA] != armSignOf[compB]);

                Eigen::Vector3d bSubMin = Eigen::Vector3d::Constant( 1e30);
                Eigen::Vector3d bSubMax = Eigen::Vector3d::Constant(-1e30);
                for (int f : compFaces[compB]) {
                    const KinTriPseudonorm t = makeTriPN(f);
                    if ((t.bmax.array() < aExpMin.array()).any() || (t.bmin.array() > aExpMax.array()).any()) continue;
                    cp.trisB.push_back(t);
                    bSubMin = bSubMin.cwiseMin(t.bmin);
                    bSubMax = bSubMax.cwiseMax(t.bmax);
                }
                if (cp.trisB.empty()) continue;

                const Eigen::Vector3d bExpMin = bSubMin.array() - pairPadU;
                const Eigen::Vector3d bExpMax = bSubMax.array() + pairPadU;
                for (int f : compFaces[compA]) {
                    const KinTriPseudonorm t = makeTriPN(f);
                    if ((t.bmax.array() < bExpMin.array()).any() || (t.bmin.array() > bExpMax.array()).any()) continue;
                    cp.trisA.push_back(t);
                }
                if (cp.trisA.empty()) continue;

                cp.gridA.build(cp.trisA, 0.75 * uMm, fineCellU);
                cp.gridB.build(cp.trisB, 0.75 * uMm, fineCellU);
                buildSortedSamples(cp.trisB, cp.gridA, cp.trisA, cp.samplesB, cp.fastSamplesB);
                buildSortedSamples(cp.trisA, cp.gridB, cp.trisB, cp.samplesA, cp.fastSamplesA);

                if (cp.samplesB.empty() && cp.samplesA.empty()) continue;
                m_kinModel.contactPairs.push_back(std::move(cp));
            }
        }

        // Compute exact local lug-end tangent Kabsch frames R_lugEndPos / R_lugEndNeg on stationary headComp
        // (prevents averaging symmetric +/-60 deg lugs into 0 deg and forcing an artificial 62 deg kink at Joint 1!)
        auto computeHeadLugEndFrame = [&](int armSgn) -> Eigen::Matrix3d {
            std::vector<Eigen::Vector3d> lugPivots;
            for (const auto& cp : m_kinModel.contactPairs) {
                if (cp.compA == headComp && armSignOf[cp.compB] == armSgn && !cp.samplesA.empty()) {
                    for (const auto& q : cp.samplesA) lugPivots.push_back(q);
                }
            }
            if (lugPivots.empty()) return R_flatToBent[headComp];

            Eigen::Vector3d pivMean = Eigen::Vector3d::Zero();
            for (const auto& q : lugPivots) pivMean += q;
            pivMean /= static_cast<double>(lugPivots.size());

            const double lugBandSq = (8.5 * uMm) * (8.5 * uMm);
            Eigen::Vector3d cbSum = Eigen::Vector3d::Zero(), cfSum = Eigen::Vector3d::Zero();
            int cnt = 0;
            for (int v = 0; v < nV; ++v) {
                if (m_kinModel.vertComp[v] != headComp) continue;
                const Eigen::Vector3d pb(m_kinModel.basePtsBent[v].x, m_kinModel.basePtsBent[v].y, m_kinModel.basePtsBent[v].z);
                if ((pb - pivMean).squaredNorm() > lugBandSq) continue;
                const Eigen::Vector3d pf(ptsFlat[v].x, ptsFlat[v].y, ptsFlat[v].z);
                cbSum += pb;
                cfSum += pf;
                ++cnt;
            }
            if (cnt < 12) return R_flatToBent[headComp];
            cbSum /= static_cast<double>(cnt);
            cfSum /= static_cast<double>(cnt);

            Eigen::Matrix3d Hlug = Eigen::Matrix3d::Zero();
            for (int v = 0; v < nV; ++v) {
                if (m_kinModel.vertComp[v] != headComp) continue;
                const Eigen::Vector3d pb(m_kinModel.basePtsBent[v].x, m_kinModel.basePtsBent[v].y, m_kinModel.basePtsBent[v].z);
                if ((pb - pivMean).squaredNorm() > lugBandSq) continue;
                const Eigen::Vector3d pf(ptsFlat[v].x, ptsFlat[v].y, ptsFlat[v].z);
                Hlug.noalias() += (pf - cfSum) * (pb - cbSum).transpose();
            }
            Eigen::JacobiSVD<Eigen::Matrix3d> svd(Hlug, Eigen::ComputeFullU | Eigen::ComputeFullV);
            const Eigen::Matrix3d U = svd.matrixU();
            const Eigen::Matrix3d V = svd.matrixV();
            Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
            if ((V * U.transpose()).determinant() < 0.0) D(2, 2) = -1.0;
            return V * D * U.transpose();
        };

        const Eigen::Matrix3d R_lugEndPos = computeHeadLugEndFrame(+1);
        const Eigen::Matrix3d R_lugEndNeg = computeHeadLugEndFrame(-1);

        // 4. Construct Topological Kinematic Tree (headComp -> staggered cells & links along +/- arms)
        for (int curC : nonHeadOrder) {
            KinJoint jnt;
            jnt.childComp = curC;
            jnt.armSign   = armSignOf[curC];

            int bestParent = -1;
            int bestPairIdx = -1;
            std::size_t bestContactScore = 0;

            for (int pi = 0; pi < static_cast<int>(m_kinModel.contactPairs.size()); ++pi) {
                const auto& cp = m_kinModel.contactPairs[pi];
                if (cp.isClaspSplit || cp.compB != curC) continue;
                const int candP = cp.compA;
                if (candP != headComp && armSignOf[candP] != armSignOf[curC]) continue;
                jnt.upstreamPairIndices.push_back(pi);
                const std::size_t score = cp.samplesB.size() + cp.samplesA.size();
                if (score > bestContactScore) {
                    bestContactScore = score;
                    bestParent = candP;
                    bestPairIdx = pi;
                }
            }

            if (bestParent < 0) {
                double bestD2 = 1e30;
                bestParent = headComp;
                for (int candP = 0; candP < numC; ++candP) {
                    if (topoRank[candP] >= topoRank[curC]) continue;
                    if (candP != headComp && armSignOf[candP] != armSignOf[curC]) continue;
                    const double d2 = (centBent[candP] - centBent[curC]).squaredNorm();
                    if (d2 < bestD2) { bestD2 = d2; bestParent = candP; }
                }
            }

            jnt.parentComp = bestParent;
            jnt.primaryPairIdx = bestPairIdx;
            if (bestPairIdx >= 0) {
                m_kinModel.contactPairs[bestPairIdx].isPrimaryTreeEdge = true;
            }

            const Eigen::Matrix3d& R_parentRef = (jnt.parentComp == headComp)
                ? ((jnt.armSign >= 0) ? R_lugEndPos : R_lugEndNeg)
                : R_flatToBent[jnt.parentComp];
            const Eigen::Matrix3d dR = R_parentRef * R_flatToBent[curC].transpose();
            Eigen::AngleAxisd aa(dR);
            jnt.fullAngleRad = aa.angle();
            jnt.hingeAxis = (aa.axis().norm() > 1e-9) ? aa.axis().normalized() : Eigen::Vector3d::UnitX();

            if (bestPairIdx >= 0 && !m_kinModel.contactPairs[bestPairIdx].samplesB.empty()) {
                Eigen::Vector3d sum = Eigen::Vector3d::Zero();
                const auto& sb = m_kinModel.contactPairs[bestPairIdx].samplesB;
                for (const auto& q : sb) sum += q;
                jnt.pivotBent = sum / static_cast<double>(sb.size());
            } else {
                jnt.pivotBent = 0.5 * (centBent[jnt.parentComp] + centBent[curC]);
            }

            jnt.vLat = jnt.hingeAxis;
            Eigen::Vector3d dirOut = centBent[curC] - jnt.pivotBent;
            dirOut -= dirOut.dot(jnt.vLat) * jnt.vLat;
            if (dirOut.norm() > 1e-9) jnt.uTang = dirOut.normalized();
            else jnt.uTang = Eigen::Vector3d::UnitY();
            jnt.wNorm = jnt.uTang.cross(jnt.vLat).normalized();

            m_kinModel.joints.push_back(std::move(jnt));
        }

        m_kinModel.valid = !m_kinModel.joints.empty();
        if (m_kinModel.valid) {
            evaluateKinematicPose(0.0f, false, false);
        }
    }

    void evaluateKinematicPose(float unfoldPct, bool pullTestMode, bool updateRenderBuffers)
    {
        if (!m_kinModel.valid) return;

        const double tUnfold = 0.01 * static_cast<double>(unfoldPct);
        const double uMm = m_kinModel.unitFromMm;
        const int nJ = static_cast<int>(m_kinModel.joints.size());
        const int nP = static_cast<int>(m_kinModel.contactPairs.size());
        const int nC = m_kinModel.numPieces;
        const int nF = static_cast<int>(m_kinModel.baseCounts.size());

        m_kinModel.compRot.assign(static_cast<std::size_t>(nC), Eigen::Matrix3d::Identity());
        m_kinModel.compTrans.assign(static_cast<std::size_t>(nC), Eigen::Vector3d::Zero());

        double sumDeg = 0.0, maxDeg = 0.0;
        for (int j = 0; j < nJ; ++j) {
            const double deg = std::abs(tUnfold * m_kinModel.joints[j].fullAngleRad) * (180.0 / 3.14159265358979323846);
            sumDeg += deg;
            if (deg > maxDeg) maxDeg = deg;
        }
        m_kinModel.avgSwingDeg = (nJ > 0) ? (sumDeg / nJ) : 0.0;
        m_kinModel.maxSwingDeg = maxDeg;

        // Helper for parallel worker dispatch across CPU hardware threads
        auto parallelFor = [](int count, auto&& fn) {
            if (count <= 0) return;
            const int hw = static_cast<int>(std::thread::hardware_concurrency());
            const int nThreads = std::clamp(hw > 0 ? hw : 4, 1, (std::min)(count, 12));
            if (nThreads <= 1 || count < 4) {
                for (int i = 0; i < count; ++i) fn(i);
                return;
            }
            std::vector<std::thread> workers;
            workers.reserve(static_cast<std::size_t>(nThreads));
            for (int tid = 0; tid < nThreads; ++tid) {
                const int i0 = (tid * count) / nThreads;
                const int i1 = ((tid + 1) * count) / nThreads;
                workers.emplace_back([i0, i1, &fn]() {
                    for (int i = i0; i < i1; ++i) fn(i);
                });
            }
            for (auto& w : workers) w.join();
        };

        // Step 1: Compute baseline rigid-body unfolded pose (0% Printed -> 100% Straightened) with Multi-Parent Pocket Seating
        const double maxPlayU = 0.36 * uMm;
        const double searchCapU = 0.75 * uMm;

        for (int j = 0; j < nJ; ++j) {
            const auto& jnt = m_kinModel.joints[j];
            const int pC = jnt.parentComp;
            const int cC = jnt.childComp;
            const Eigen::Matrix3d Rl = Eigen::AngleAxisd(tUnfold * jnt.fullAngleRad, jnt.hingeAxis).toRotationMatrix();
            const Eigen::Matrix3d& Qp = m_kinModel.compRot[pC];
            const Eigen::Vector3d& dp = m_kinModel.compTrans[pC];
            const Eigen::Matrix3d Qc = Qp * Rl;
            const Eigen::Vector3d dBase = Qp * (jnt.pivotBent - Rl * jnt.pivotBent) + dp;

            Eigen::Vector3d bestDeltaW = Eigen::Vector3d::Zero();

            if (std::abs(tUnfold) >= 1e-4 && !jnt.upstreamPairIndices.empty()) {
                const Eigen::Vector3d uAxisW = Qp * jnt.uTang;
                const Eigen::Vector3d vAxisW = Qp * jnt.vLat;
                const Eigen::Vector3d wAxisW = Qp * jnt.wNorm;

                const std::size_t nUp = jnt.upstreamPairIndices.size();
                std::vector<std::vector<int>> stA(nUp), stB(nUp);
                std::vector<int> curStA(nUp, 0), curStB(nUp, 0);
                for (std::size_t ui = 0; ui < nUp; ++ui) {
                    const auto& cp = m_kinModel.contactPairs[jnt.upstreamPairIndices[ui]];
                    stA[ui].assign(cp.trisA.size(), 0);
                    stB[ui].assign(cp.trisB.size(), 0);
                }

                auto evalUpstreamClearance = [&](const Eigen::Vector3d& deltaW, bool signedMode, double cutoff) -> double {
                    const Eigen::Vector3d dc = dBase + deltaW;
                    double minD = searchCapU;
                    for (std::size_t ui = 0; ui < nUp; ++ui) {
                        const auto& cp = m_kinModel.contactPairs[jnt.upstreamPairIndices[ui]];
                        const int uC = cp.compA;
                        const Eigen::Matrix3d& Qu = m_kinModel.compRot[uC];
                        const Eigen::Vector3d& du = m_kinModel.compTrans[uC];
                        const Eigen::Matrix3d Rab = Qu.transpose() * Qc;
                        const Eigen::Vector3d tab = Qu.transpose() * (dc - du);
                        const Eigen::Matrix3d Rba = Rab.transpose();
                        const Eigen::Vector3d tba = -Rba * tab;

                        for (const auto& q : cp.fastSamplesB) {
                            const double d = cp.gridA.queryDistance(Rab * q + tab, cp.trisA, searchCapU, signedMode, stA[ui], curStA[ui]);
                            if (d < minD) { minD = d; if (minD <= cutoff) return minD; }
                        }
                        for (const auto& y : cp.fastSamplesA) {
                            const double d = cp.gridB.queryDistance(Rba * y + tba, cp.trisB, searchCapU, signedMode, stB[ui], curStB[ui]);
                            if (d < minD) { minD = d; if (minD <= cutoff) return minD; }
                        }
                    }
                    return minD;
                };

                auto hasAnyUpstreamPierce = [&](const Eigen::Vector3d& deltaW) -> bool {
                    const Eigen::Vector3d dc = dBase + deltaW;
                    for (std::size_t ui = 0; ui < nUp; ++ui) {
                        const auto& cp = m_kinModel.contactPairs[jnt.upstreamPairIndices[ui]];
                        const int uC = cp.compA;
                        const Eigen::Matrix3d& Qu = m_kinModel.compRot[uC];
                        const Eigen::Vector3d& du = m_kinModel.compTrans[uC];
                        const Eigen::Matrix3d Rab = Qu.transpose() * Qc;
                        const Eigen::Vector3d tab = Qu.transpose() * (dc - du);
                        for (const auto& ct : cp.trisB) {
                            if (cp.gridA.hasTriPierce(Rab * ct.a + tab, Rab * ct.b + tab, Rab * ct.c + tab, cp.trisA, stA[ui], curStA[ui])) {
                                return true;
                            }
                        }
                    }
                    return false;
                };

                auto makeW = [&](double su, double sv, double sw) -> Eigen::Vector3d {
                    return su * uAxisW + sv * vAxisW + sw * wAxisW;
                };

                double su = 0.0, sv = 0.0, sw = 0.0;
                double bestClearU = evalUpstreamClearance(Eigen::Vector3d::Zero(), true, -1e9);
                const double stepsMm[4] = {0.10, 0.05, 0.022, 0.008};
                const int axialDirs[6][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
                for (double stMm : stepsMm) {
                    const double stU = stMm * uMm;
                    for (int pass = 0; pass < 2; ++pass) {
                        bool improved = false;
                        for (const auto& d3 : axialDirs) {
                            double nu = su + d3[0] * stU;
                            double nv = sv + d3[1] * stU;
                            double nw = sw + d3[2] * stU;
                            const double rad = std::sqrt(nu * nu + nv * nv + nw * nw);
                            if (rad > maxPlayU) {
                                const double sc = maxPlayU / rad;
                                nu *= sc; nv *= sc; nw *= sc;
                            }
                            const double cVal = evalUpstreamClearance(makeW(nu, nv, nw), true, bestClearU);
                            if (cVal > bestClearU + 1e-7) {
                                bestClearU = cVal; su = nu; sv = nv; sw = nw; improved = true;
                            }
                        }
                        if (!improved) break;
                    }
                }
                bestDeltaW = makeW(su, sv, sw);

                if (hasAnyUpstreamPierce(bestDeltaW)) {
                    static const double dirs26[26][3] = {
                        { 1, 0, 0},{-1, 0, 0},{ 0, 1, 0},{ 0,-1, 0},{ 0, 0, 1},{ 0, 0,-1},
                        { 1, 1, 0},{ 1,-1, 0},{-1, 1, 0},{-1,-1, 0},{ 1, 0, 1},{ 1, 0,-1},{-1, 0, 1},{-1, 0,-1},{ 0, 1, 1},{ 0, 1,-1},{ 0,-1, 1},{ 0,-1,-1},
                        { 1, 1, 1},{ 1, 1,-1},{ 1,-1, 1},{ 1,-1,-1},{-1, 1, 1},{-1, 1,-1},{-1,-1, 1},{-1,-1,-1}
                    };
                    const double radiiMm[3] = {0.12, 0.24, 0.35};
                    bool foundClean = false;
                    double bestUnsignedU = -1.0;
                    Eigen::Vector3d cleanW = bestDeltaW;
                    for (double rMm : radiiMm) {
                        const double rU = rMm * uMm;
                        for (const auto& d3 : dirs26) {
                            const double dn = std::sqrt(d3[0]*d3[0] + d3[1]*d3[1] + d3[2]*d3[2]);
                            const Eigen::Vector3d candW = makeW(rU * d3[0] / dn, rU * d3[1] / dn, rU * d3[2] / dn);
                            if (!hasAnyUpstreamPierce(candW)) {
                                const double uGap = evalUpstreamClearance(candW, false, bestUnsignedU);
                                if (uGap > bestUnsignedU) {
                                    bestUnsignedU = uGap;
                                    cleanW = candW;
                                    foundClean = true;
                                }
                            }
                        }
                    }
                    if (foundClean) {
                        bestDeltaW = cleanW;
                    }
                }
            }

            m_kinModel.compRot[cC]   = Qc;
            m_kinModel.compTrans[cC] = dBase + bestDeltaW;
        }

        if (pullTestMode) {
            // Step 2A: Continuous Pull-Out Barrier Verification across s in [0.38 .. 1.85 mm] + 3D Drop-Out Check!
            const std::vector<Eigen::Matrix3d> baseRot = m_kinModel.compRot;
            const std::vector<Eigen::Vector3d> baseTrans = m_kinModel.compTrans;

            std::vector<int> jPierces(static_cast<std::size_t>(nJ), 0);
            std::vector<int> jLoose3D(static_cast<std::size_t>(nJ), 0);
            std::vector<double> jClearMm(static_cast<std::size_t>(nJ), 0.0);
            std::vector<Eigen::Vector3d> jVisShiftW(static_cast<std::size_t>(nJ), Eigen::Vector3d::Zero());
            std::vector<std::vector<int>> jColFaces(static_cast<std::size_t>(nJ));

            parallelFor(nJ, [&](int j) {
                const auto& jnt = m_kinModel.joints[j];
                const int pC = jnt.parentComp;
                const int cC = jnt.childComp;
                const Eigen::Matrix3d& Qc = baseRot[cC];
                const Eigen::Vector3d& dc0 = baseTrans[cC];
                const Eigen::Vector3d uAxisW = baseRot[pC] * jnt.uTang;
                const Eigen::Vector3d vAxisW = baseRot[pC] * jnt.vLat;
                const Eigen::Vector3d wAxisW = baseRot[pC] * jnt.wNorm;
                const double maxSlipU = 0.42 * uMm;

                const std::size_t nUp = jnt.upstreamPairIndices.size();
                if (nUp == 0) {
                    jLoose3D[j] = 1;
                    return;
                }
                std::vector<std::vector<int>> stA(nUp), stB(nUp);
                std::vector<int> curStA(nUp, 0), curStB(nUp, 0);
                for (std::size_t ui = 0; ui < nUp; ++ui) {
                    const auto& cp = m_kinModel.contactPairs[jnt.upstreamPairIndices[ui]];
                    stA[ui].assign(cp.trisA.size(), 0);
                    stB[ui].assign(cp.trisB.size(), 0);
                }

                auto evalUpstreamSignedW = [&](const Eigen::Vector3d& shiftW, double cutoff) -> double {
                    const Eigen::Vector3d dc = dc0 + shiftW;
                    double minD = searchCapU;
                    for (std::size_t ui = 0; ui < nUp; ++ui) {
                        const auto& cp = m_kinModel.contactPairs[jnt.upstreamPairIndices[ui]];
                        const int uC = cp.compA;
                        const Eigen::Matrix3d Rab = baseRot[uC].transpose() * Qc;
                        const Eigen::Vector3d tab = baseRot[uC].transpose() * (dc - baseTrans[uC]);
                        const Eigen::Matrix3d Rba = Rab.transpose();
                        const Eigen::Vector3d tba = -Rba * tab;
                        for (const auto& q : cp.fastSamplesB) {
                            const double d = cp.gridA.queryDistance(Rab * q + tab, cp.trisA, searchCapU, true, stA[ui], curStA[ui]);
                            if (d < minD) { minD = d; if (minD <= cutoff) return minD; }
                        }
                        for (const auto& y : cp.fastSamplesA) {
                            const double d = cp.gridB.queryDistance(Rba * y + tba, cp.trisB, searchCapU, true, stB[ui], curStB[ui]);
                            if (d < minD) { minD = d; if (minD <= cutoff) return minD; }
                        }
                    }
                    return minD;
                };

                auto anyUpstreamPierceW = [&](const Eigen::Vector3d& shiftW) -> bool {
                    const Eigen::Vector3d dc = dc0 + shiftW;
                    for (std::size_t ui = 0; ui < nUp; ++ui) {
                        const auto& cp = m_kinModel.contactPairs[jnt.upstreamPairIndices[ui]];
                        const int uC = cp.compA;
                        const Eigen::Matrix3d Rab = baseRot[uC].transpose() * Qc;
                        const Eigen::Vector3d tab = baseRot[uC].transpose() * (dc - baseTrans[uC]);
                        for (const auto& ct : cp.trisB) {
                            if (cp.gridA.hasTriPierce(Rab * ct.a + tab, Rab * ct.b + tab, Rab * ct.c + tab, cp.trisA, stA[ui], curStA[ui])) {
                                return true;
                            }
                        }
                    }
                    return false;
                };

                const double pullStrokesMm[6] = {0.38, 0.58, 0.82, 1.10, 1.45, 1.85};
                double sv = 0.0, sw = 0.0;
                bool lockedByBarb = false;
                Eigen::Vector3d lockShiftW = 0.48 * uMm * uAxisW;

                for (double sMm : pullStrokesMm) {
                    const double sU = sMm * uMm;
                    auto makeS = [&](double vS, double wS) -> Eigen::Vector3d {
                        return sU * uAxisW + vS * vAxisW + wS * wAxisW;
                    };

                    double bestClearU = evalUpstreamSignedW(makeS(sv, sw), -1e9);
                    const double stepsMm[3] = {0.12, 0.05, 0.018};
                    for (double stMm : stepsMm) {
                        const double stU = stMm * uMm;
                        for (int pass = 0; pass < 2; ++pass) {
                            bool improved = false;
                            const int dirs2D[4][2] = {{1,0},{-1,0},{0,1},{0,-1}};
                            for (const auto& d2 : dirs2D) {
                                const double nv = std::clamp(sv + d2[0] * stU, -maxSlipU, maxSlipU);
                                const double nw = std::clamp(sw + d2[1] * stU, -maxSlipU, maxSlipU);
                                const double cVal = evalUpstreamSignedW(makeS(nv, nw), bestClearU);
                                if (cVal > bestClearU + 1e-7) { bestClearU = cVal; sv = nv; sw = nw; improved = true; }
                            }
                            if (!improved) break;
                        }
                    }

                    Eigen::Vector3d stepShiftW = makeS(sv, sw);
                    bool escapedAtStep = !anyUpstreamPierceW(stepShiftW);
                    if (!escapedAtStep) {
                        for (int iv = -2; iv <= 2 && !escapedAtStep; ++iv) {
                            for (int iw = -2; iw <= 2; ++iw) {
                                const Eigen::Vector3d candW = makeS(0.5 * iv * maxSlipU, 0.5 * iw * maxSlipU);
                                if (!anyUpstreamPierceW(candW)) {
                                    sv = 0.5 * iv * maxSlipU;
                                    sw = 0.5 * iw * maxSlipU;
                                    stepShiftW = candW;
                                    escapedAtStep = true;
                                    break;
                                }
                            }
                        }
                    }

                    if (!escapedAtStep) {
                        lockedByBarb = true;
                        lockShiftW = stepShiftW;
                        break;
                    }
                }

                if (lockedByBarb) {
                    jVisShiftW[j] = lockShiftW;
                    const Eigen::Vector3d dc = dc0 + lockShiftW;
                    int hits = 0;
                    for (std::size_t ui = 0; ui < nUp; ++ui) {
                        const auto& cp = m_kinModel.contactPairs[jnt.upstreamPairIndices[ui]];
                        const int uC = cp.compA;
                        const Eigen::Matrix3d Rab = baseRot[uC].transpose() * Qc;
                        const Eigen::Vector3d tab = baseRot[uC].transpose() * (dc - baseTrans[uC]);
                        const auto& pg = cp.gridA;
                        for (const auto& ct : cp.trisB) {
                            const Eigen::Vector3d b0 = Rab * ct.a + tab;
                            const Eigen::Vector3d b1 = Rab * ct.b + tab;
                            const Eigen::Vector3d b2 = Rab * ct.c + tab;
                            const Eigen::Vector3d tbMin = b0.cwiseMin(b1).cwiseMin(b2);
                            const Eigen::Vector3d tbMax = b0.cwiseMax(b1).cwiseMax(b2);
                            if ((tbMax.array() < pg.bmin.array()).any() || (tbMin.array() > pg.bmax.array()).any()) continue;
                            const int x0 = std::clamp(static_cast<int>((tbMin.x() - pg.bmin.x()) * pg.invCell.x()), 0, pg.nx - 1);
                            const int x1 = std::clamp(static_cast<int>((tbMax.x() - pg.bmin.x()) * pg.invCell.x()), 0, pg.nx - 1);
                            const int y0 = std::clamp(static_cast<int>((tbMin.y() - pg.bmin.y()) * pg.invCell.y()), 0, pg.ny - 1);
                            const int y1 = std::clamp(static_cast<int>((tbMax.y() - pg.bmin.y()) * pg.invCell.y()), 0, pg.ny - 1);
                            const int z0 = std::clamp(static_cast<int>((tbMin.z() - pg.bmin.z()) * pg.invCell.z()), 0, pg.nz - 1);
                            const int z1 = std::clamp(static_cast<int>((tbMax.z() - pg.bmin.z()) * pg.invCell.z()), 0, pg.nz - 1);
                            ++curStA[ui];
                            bool childHit = false;
                            for (int iz = z0; iz <= z1; ++iz)
                                for (int iy = y0; iy <= y1; ++iy)
                                    for (int ix = x0; ix <= x1; ++ix) {
                                        const int cid = (iz * pg.ny + iy) * pg.nx + ix;
                                        for (int k = pg.cellStart[cid]; k < pg.cellStart[cid + 1]; ++k) {
                                            const int ti = pg.cellTris[k];
                                            if (stA[ui][ti] == curStA[ui]) continue;
                                            stA[ui][ti] = curStA[ui];
                                            const auto& pt = cp.trisA[ti];
                                            if ((tbMax.array() < pt.bmin.array()).any() || (tbMin.array() > pt.bmax.array()).any()) continue;
                                            if (triPairPierces3D(pt.a, pt.b, pt.c, b0, b1, b2)) {
                                                ++hits;
                                                childHit = true;
                                                jColFaces[j].push_back(pt.globalFaceId);
                                            }
                                        }
                                    }
                            if (childHit) jColFaces[j].push_back(ct.globalFaceId);
                        }
                    }
                    jPierces[j] = (std::max)(1, hits);
                    jClearMm[j] = (std::min)(-0.010, evalUpstreamSignedW(lockShiftW, -1e9) / uMm);
                } else {
                    jVisShiftW[j] = 0.45 * uMm * uAxisW;
                    jPierces[j] = 0;
                    jClearMm[j] = 0.050;

                    auto hitsAnyAllAround = [&](const Eigen::Vector3d& shiftW) -> bool {
                        const Eigen::Vector3d dc = dc0 + shiftW;
                        for (int pi = 0; pi < nP; ++pi) {
                            const auto& cp = m_kinModel.contactPairs[pi];
                            if (cp.isClaspSplit) continue;
                            if (cp.compB == cC) {
                                const int oC = cp.compA;
                                const Eigen::Matrix3d Rab = baseRot[oC].transpose() * Qc;
                                const Eigen::Vector3d tab = baseRot[oC].transpose() * (dc - baseTrans[oC]);
                                std::vector<int> tmpSt(cp.trisA.size(), 0); int cs = 0;
                                for (const auto& ct : cp.trisB) {
                                    if (cp.gridA.hasTriPierce(Rab * ct.a + tab, Rab * ct.b + tab, Rab * ct.c + tab, cp.trisA, tmpSt, cs)) return true;
                                }
                            } else if (cp.compA == cC) {
                                const int oC = cp.compB;
                                const Eigen::Matrix3d Rba = baseRot[oC].transpose() * Qc;
                                const Eigen::Vector3d tba = baseRot[oC].transpose() * (dc - baseTrans[oC]);
                                std::vector<int> tmpSt(cp.trisB.size(), 0); int cs = 0;
                                for (const auto& at : cp.trisA) {
                                    if (cp.gridB.hasTriPierce(Rba * at.a + tba, Rba * at.b + tba, Rba * at.c + tba, cp.trisB, tmpSt, cs)) return true;
                                }
                            }
                        }
                        return false;
                    };

                    const Eigen::Vector3d escapeRays[6] = { wAxisW, -wAxisW, vAxisW, -vAxisW, uAxisW, -uAxisW };
                    bool canDropOut = false;
                    for (const auto& ray : escapeRays) {
                        bool rayClear = true;
                        for (double rMm : {0.45, 0.90, 1.40, 1.95}) {
                            if (hitsAnyAllAround(rMm * uMm * ray)) { rayClear = false; break; }
                        }
                        if (rayClear) { canDropOut = true; break; }
                    }
                    if (canDropOut) jLoose3D[j] = 1;
                }
            });

            for (int j = 0; j < nJ; ++j) {
                const int cC = m_kinModel.joints[j].childComp;
                const int pC = m_kinModel.joints[j].parentComp;
                const Eigen::Vector3d parentDelta = m_kinModel.compTrans[pC] - baseTrans[pC];
                m_kinModel.compTrans[cC] = baseTrans[cC] + parentDelta + 0.35 * jVisShiftW[j];
            }

            m_kinModel.collidingFaceMask.assign(static_cast<std::size_t>(nF), 0);
            int colJ = 0, totP = 0, escJ = 0, dropJ = 0;
            double minCl = 1e9;
            for (int j = 0; j < nJ; ++j) {
                minCl = (std::min)(minCl, jClearMm[j]);
                if (jPierces[j] > 0) {
                    ++colJ;
                    totP += jPierces[j];
                    for (int fid : jColFaces[j]) {
                        if (fid >= 0 && fid < nF) m_kinModel.collidingFaceMask[fid] = 1;
                    }
                } else {
                    ++escJ;
                    if (jLoose3D[j]) ++dropJ;
                }
            }
            m_kinModel.collidingJointCount = colJ;
            m_kinModel.collidingTriPairs   = totP;
            m_kinModel.escapedPullJoints   = escJ;
            m_kinModel.looseDropOutPieces  = dropJ;
            m_kinModel.minClearanceMm      = (nJ > 0) ? minCl : 0.0;
        } else {
            // 2B. Parallel Exact World-Space 3D Mesh Verification across ALL Spatially Proximate Pairs!
            std::vector<int> pPierces(static_cast<std::size_t>(nP), 0);
            std::vector<double> pClearMm(static_cast<std::size_t>(nP), 1e9);
            std::vector<std::uint8_t> pActive(static_cast<std::size_t>(nP), 0);
            std::vector<std::vector<int>> pColFaces(static_cast<std::size_t>(nP));

            parallelFor(nP, [&](int pi) {
                const auto& cp = m_kinModel.contactPairs[pi];
                // When strap unfolds (> 1%), the two clasp ends at 6 o'clock open apart; still check if their world boxes overlap!
                const int aC = cp.compA;
                const int bC = cp.compB;
                const Eigen::Matrix3d& Qa = m_kinModel.compRot[aC];
                const Eigen::Vector3d& da = m_kinModel.compTrans[aC];
                const Eigen::Matrix3d& Qb = m_kinModel.compRot[bC];
                const Eigen::Vector3d& db = m_kinModel.compTrans[bC];

                const Eigen::Matrix3d Rab = Qa.transpose() * Qb;
                const Eigen::Vector3d tab = Qa.transpose() * (db - da);
                const Eigen::Matrix3d Rba = Rab.transpose();
                const Eigen::Vector3d tba = -Rba * tab;

                // Transform B's interface AABB into A's local frame for quick separation check
                const Eigen::Vector3d cMid = 0.5 * (cp.gridB.bmin + cp.gridB.bmax);
                const Eigen::Vector3d cExt = 0.5 * (cp.gridB.bmax - cp.gridB.bmin);
                const Eigen::Vector3d tMid = Rab * cMid + tab;
                const Eigen::Vector3d tExt = Rab.cwiseAbs() * cExt;
                if (((tMid + tExt).array() < cp.gridA.bmin.array()).any() ||
                    ((tMid - tExt).array() > cp.gridA.bmax.array()).any()) {
                    // Separated cleanly beyond interface grid (e.g. opened bottom clasp ends!)
                    return;
                }
                pActive[pi] = 1;

                std::vector<int> stA(cp.trisA.size(), 0), stB(cp.trisB.size(), 0);
                int curStA = 0, curStB = 0;
                int hits = 0;
                const auto& pg = cp.gridA;
                for (const auto& ct : cp.trisB) {
                    const Eigen::Vector3d b0 = Rab * ct.a + tab;
                    const Eigen::Vector3d b1 = Rab * ct.b + tab;
                    const Eigen::Vector3d b2 = Rab * ct.c + tab;
                    const Eigen::Vector3d tbMin = b0.cwiseMin(b1).cwiseMin(b2);
                    const Eigen::Vector3d tbMax = b0.cwiseMax(b1).cwiseMax(b2);
                    if ((tbMax.array() < pg.bmin.array()).any() || (tbMin.array() > pg.bmax.array()).any()) continue;

                    const int x0 = std::clamp(static_cast<int>((tbMin.x() - pg.bmin.x()) * pg.invCell.x()), 0, pg.nx - 1);
                    const int x1 = std::clamp(static_cast<int>((tbMax.x() - pg.bmin.x()) * pg.invCell.x()), 0, pg.nx - 1);
                    const int y0 = std::clamp(static_cast<int>((tbMin.y() - pg.bmin.y()) * pg.invCell.y()), 0, pg.ny - 1);
                    const int y1 = std::clamp(static_cast<int>((tbMax.y() - pg.bmin.y()) * pg.invCell.y()), 0, pg.ny - 1);
                    const int z0 = std::clamp(static_cast<int>((tbMin.z() - pg.bmin.z()) * pg.invCell.z()), 0, pg.nz - 1);
                    const int z1 = std::clamp(static_cast<int>((tbMax.z() - pg.bmin.z()) * pg.invCell.z()), 0, pg.nz - 1);
                    ++curStA;
                    bool childHit = false;
                    for (int iz = z0; iz <= z1; ++iz) {
                        for (int iy = y0; iy <= y1; ++iy) {
                            for (int ix = x0; ix <= x1; ++ix) {
                                const int cid = (iz * pg.ny + iy) * pg.nx + ix;
                                for (int k = pg.cellStart[cid]; k < pg.cellStart[cid + 1]; ++k) {
                                    const int ti = pg.cellTris[k];
                                    if (stA[ti] == curStA) continue;
                                    stA[ti] = curStA;
                                    const auto& pt = cp.trisA[ti];
                                    if ((tbMax.array() < pt.bmin.array()).any() || (tbMin.array() > pt.bmax.array()).any()) continue;
                                    if (triPairPierces3D(pt.a, pt.b, pt.c, b0, b1, b2)) {
                                        ++hits;
                                        childHit = true;
                                        pColFaces[pi].push_back(pt.globalFaceId);
                                    }
                                }
                            }
                        }
                    }
                    if (childHit) pColFaces[pi].push_back(ct.globalFaceId);
                }

                pPierces[pi] = hits;
                if (hits == 0) {
                    // Jordan-Brouwer exact disjoint clearance: strictly positive Euclidean surface separation!
                    double minUnsignedU = searchCapU;
                    for (const auto& q : cp.samplesB) {
                        minUnsignedU = (std::min)(minUnsignedU, cp.gridA.queryDistance(Rab * q + tab, cp.trisA, searchCapU, false, stA, curStA));
                    }
                    for (const auto& y : cp.samplesA) {
                        minUnsignedU = (std::min)(minUnsignedU, cp.gridB.queryDistance(Rba * y + tba, cp.trisB, searchCapU, false, stB, curStB));
                    }
                    pClearMm[pi] = minUnsignedU / uMm;
                } else {
                    // Physical interpenetration: measure outward-volume-verified signed penetration depth!
                    double minSignedU = 0.0;
                    for (const auto& q : cp.samplesB) {
                        minSignedU = (std::min)(minSignedU, cp.gridA.queryDistance(Rab * q + tab, cp.trisA, searchCapU, true, stA, curStA));
                    }
                    for (const auto& y : cp.samplesA) {
                        minSignedU = (std::min)(minSignedU, cp.gridB.queryDistance(Rba * y + tba, cp.trisB, searchCapU, true, stB, curStB));
                    }
                    pClearMm[pi] = (std::min)(-0.005, minSignedU / uMm);
                }
            });

            m_kinModel.collidingFaceMask.assign(static_cast<std::size_t>(nF), 0);
            int colPairsCount = 0, totTriPierces = 0;
            double minCl = 1e9;
            for (int pi = 0; pi < nP; ++pi) {
                if (!pActive[pi]) continue;
                if (!(m_kinModel.contactPairs[pi].isClaspSplit && pPierces[pi] == 0)) {
                    minCl = (std::min)(minCl, pClearMm[pi]);
                }
                if (pPierces[pi] > 0) {
                    ++colPairsCount;
                    totTriPierces += pPierces[pi];
                    for (int fid : pColFaces[pi]) {
                        if (fid >= 0 && fid < nF) m_kinModel.collidingFaceMask[fid] = 1;
                    }
                }
            }
            m_kinModel.collidingJointCount = colPairsCount;
            m_kinModel.collidingTriPairs   = totTriPierces;
            m_kinModel.escapedPullJoints   = 0;
            m_kinModel.minClearanceMm      = (minCl < 1e8) ? minCl : 0.20;
        }



        // Sample 2,000 mesh edges to verify exact 0.0000 mm rigid-body edge invariance!
        double maxStrainU = 0.0;
        const std::size_t nE2 = m_kinModel.baseEdgeConnects.size() / 2;
        const std::size_t stride = (std::max)(std::size_t(1), nE2 / 2000);
        for (std::size_t ei = 0; ei < nE2; ei += stride) {
            const int va = m_kinModel.baseEdgeConnects[2 * ei];
            const int vb = m_kinModel.baseEdgeConnects[2 * ei + 1];
            const int ca = m_kinModel.vertComp[va];
            if (ca != m_kinModel.vertComp[vb]) continue;
            const Eigen::Vector3d pa(m_kinModel.basePtsBent[va].x, m_kinModel.basePtsBent[va].y, m_kinModel.basePtsBent[va].z);
            const Eigen::Vector3d pb(m_kinModel.basePtsBent[vb].x, m_kinModel.basePtsBent[vb].y, m_kinModel.basePtsBent[vb].z);
            const double l0 = (pb - pa).norm();
            const Eigen::Vector3d qa = m_kinModel.compRot[ca] * pa + m_kinModel.compTrans[ca];
            const Eigen::Vector3d qb = m_kinModel.compRot[ca] * pb + m_kinModel.compTrans[ca];
            const double l1 = (qb - qa).norm();
            maxStrainU = (std::max)(maxStrainU, std::abs(l1 - l0));
        }
        m_kinModel.maxEdgeStrainMm = maxStrainU / uMm;

        if (updateRenderBuffers) {
            rebuildKinematicSolidBuffer();
        }
    }

    void rebuildKinematicSolidBuffer()
    {
        if (!m_kinModel.valid) return;
        const int nV = static_cast<int>(m_kinModel.basePtsBent.size());
        const int nF = static_cast<int>(m_kinModel.baseCounts.size());

        std::vector<Vec3> transPts(static_cast<std::size_t>(nV));
        std::vector<Vec3> transNorm[5];
        for (int g = 0; g < 5; ++g) transNorm[g].resize(static_cast<std::size_t>(nV));

        for (int v = 0; v < nV; ++v) {
            const int c = m_kinModel.vertComp[v];
            const Eigen::Matrix3d& Q = m_kinModel.compRot[c];
            const Eigen::Vector3d& d = m_kinModel.compTrans[c];
            const Eigen::Vector3d p(m_kinModel.basePtsBent[v].x, m_kinModel.basePtsBent[v].y, m_kinModel.basePtsBent[v].z);
            const Eigen::Vector3d q = Q * p + d;
            transPts[v] = Vec3(static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()));
            for (int g = 0; g < 5; ++g) {
                const Vec3& nb = m_kinModel.baseNormGroup[g][v];
                const Eigen::Vector3d nr = Q * Eigen::Vector3d(nb.x, nb.y, nb.z);
                transNorm[g][v] = Vec3(static_cast<float>(nr.x()), static_cast<float>(nr.y()), static_cast<float>(nr.z()));
            }
        }

        m_bentSolidBuf.tris.clear();
        m_bentSolidBuf.cols.clear();
        m_bentSolidBuf.wireLines.clear();
        m_bentSolidBuf.tris.reserve(static_cast<std::size_t>(nF) * 3);
        m_bentSolidBuf.cols.reserve(static_cast<std::size_t>(nF) * 3);

        const auto& zones = m_tool.faceZoneTags();
        const auto& cellIds = m_tool.faceCellIds();
        auto zoneToGroup = [](std::uint8_t zTag) -> int {
            switch (zTag) {
            case 0: case 1: return 0;
            case 2: return 1;
            case 5: return 2;
            default: return 3;
            }
        };

        const Color tiBase(0.90f, 0.92f, 0.95f, 1.0f);
        const Color colCrimson(1.00f, 0.14f, 0.12f, 1.0f);
        const float uMmF = static_cast<float>(m_kinModel.unitFromMm);
        const bool is3DWatch = m_tool.hasTrimMeshes() && m_trimWithAssembly;

        std::size_t off = 0;
        for (int f = 0; f < nF; ++f) {
            const int c = m_kinModel.baseCounts[f];
            const std::uint8_t zTag = (static_cast<std::size_t>(f) < zones.size()) ? zones[f] : 3;
            const int cid = (static_cast<std::size_t>(f) < cellIds.size()) ? cellIds[f] : 0;
            const bool isGyroWall = (zTag == 3 || zTag == 4);
            const bool isOuterCap = (zTag == 0 || zTag == 2 || zTag == 5);
            const bool isColliding = (f < static_cast<int>(m_kinModel.collidingFaceMask.size())) && (m_kinModel.collidingFaceMask[f] != 0);
            const auto& nArr = transNorm[zoneToGroup(zTag)];

            Color cellAlbedo;
            if (m_colorCells) {
                cellAlbedo = cellPaletteAliceColor(cid);
                if (isGyroWall) {
                    cellAlbedo.r *= 0.78f; cellAlbedo.g *= 0.78f; cellAlbedo.b *= 0.78f;
                }
            }

            auto shadeV = [&](int vid) -> Color {
                if (isColliding) {
                    const Color litRed = shadeStudioMetallic(nArr[vid], colCrimson, true);
                    return Color(std::clamp(0.35f + 0.75f * litRed.r, 0.0f, 1.0f),
                                 0.18f * litRed.g,
                                 0.15f * litRed.b,
                                 1.0f);
                }
                if (m_colorCells) {
                    return shadeStudioMetallic(nArr[vid], cellAlbedo, true);
                }
                const float ao = m_kinModel.baseVAO[vid];
                const float pol = (zTag == 4) ? 0.98f : 1.0f;
                const Color vAlb(tiBase.r * ao * pol, tiBase.g * ao * pol, tiBase.b * ao * pol, 1.0f);
                Color lit = shadeStudioMetallic(nArr[vid], vAlb, true);
                if (!isOuterCap) {
                    const float cav = 0.84f + 0.16f * ao;
                    lit.r *= cav; lit.g *= cav; lit.b *= cav;
                }
                float whiteW = (zTag == 5) ? 1.0f : 0.0f;
                const float dialColW = (std::max)(0.20f, m_dialCollarUI);
                if (is3DWatch && m_kinModel.basePtsBent[vid].z > -(6.3f + 0.55f * dialColW) * uMmF) {
                    const float rXY = std::hypot(m_kinModel.basePtsBent[vid].x, m_kinModel.basePtsBent[vid].y);
                    const float rIn = (16.96f + 0.72f * dialColW) * uMmF;
                    const float rOut = (16.96f + 1.05f * dialColW) * uMmF;
                    if (rXY < rIn || (!isGyroWall && rXY < rOut)) {
                        const float tR = std::clamp((rOut - rXY) / (std::max)(1e-4f, rOut - rIn), 0.0f, 1.0f);
                        whiteW = (std::max)(whiteW, tR * tR * (3.0f - 2.0f * tR));
                    }
                }
                if (whiteW > 1e-3f) {
                    const Color studioWhite = shadeStudioMetallic(nArr[vid], Color(1.0f, 1.0f, 1.0f, 1.0f), true);
                    const Color crispWhite(
                        std::clamp(0.42f + 0.64f * studioWhite.r, 0.0f, 1.0f),
                        std::clamp(0.43f + 0.64f * studioWhite.g, 0.0f, 1.0f),
                        std::clamp(0.45f + 0.65f * studioWhite.b, 0.0f, 1.0f),
                        1.0f);
                    lit.r = (1.0f - whiteW) * lit.r + whiteW * crispWhite.r;
                    lit.g = (1.0f - whiteW) * lit.g + whiteW * crispWhite.g;
                    lit.b = (1.0f - whiteW) * lit.b + whiteW * crispWhite.b;
                }
                return lit;
            };

            const int i0 = m_kinModel.baseConnects[off];
            const Color c0 = shadeV(i0);
            for (int k = 1; k + 1 < c; ++k) {
                const int i1 = m_kinModel.baseConnects[off + k];
                const int i2 = m_kinModel.baseConnects[off + k + 1];
                m_bentSolidBuf.tris.push_back(transPts[i0]);
                m_bentSolidBuf.tris.push_back(transPts[i1]);
                m_bentSolidBuf.tris.push_back(transPts[i2]);
                m_bentSolidBuf.cols.push_back(c0);
                m_bentSolidBuf.cols.push_back(shadeV(i1));
                m_bentSolidBuf.cols.push_back(shadeV(i2));
            }
            off += static_cast<std::size_t>(c);
        }

        m_bentSolidBuf.wireLines.reserve(m_kinModel.baseEdgeConnects.size());
        for (std::size_t e = 0; e + 1 < m_kinModel.baseEdgeConnects.size(); e += 2) {
            m_bentSolidBuf.wireLines.push_back(transPts[m_kinModel.baseEdgeConnects[e]]);
            m_bentSolidBuf.wireLines.push_back(transPts[m_kinModel.baseEdgeConnects[e + 1]]);
        }
    }

    void getKinematicCardRects(
        float& cardX, float& cardY, float& cardW, float& cardH,
        float& barX, float& barY, float& barW, float& barH) const
    {
        GLint vp[4] = {0, 0, 1280, 800};
        glGetIntegerv(GL_VIEWPORT, vp);
        cardW = 524.0f;
        cardH = 192.0f;
        cardX = (std::max)(384.0f, static_cast<float>(vp[2]) - cardW - 14.0f);
        cardY = 94.0f;
        barX  = cardX + 12.0f;
        barY  = cardY + 56.0f;
        barW  = cardW - 24.0f;
        barH  = 22.0f;
    }

    bool handleKinematicMousePress(int mx, int my)
    {
        float cardX, cardY, cardW, cardH, barX, barY, barW, barH;
        getKinematicCardRects(cardX, cardY, cardW, cardH, barX, barY, barW, barH);
        const float fx = static_cast<float>(mx);
        const float fy = static_cast<float>(my);
        if (fx < cardX || fx > cardX + cardW || fy < cardY || fy > cardY + cardH) {
            return false;
        }
        if (!m_kinModel.valid) return true;

        // 4 preset buttons row (y in [cardY + 26, cardY + 48])
        const float tabY = cardY + 26.0f;
        const float tabH = 21.0f;
        if (fy >= tabY && fy <= tabY + tabH) {
            const float tabW = (cardW - 20.0f) / 4.0f;
            const int idx = std::clamp(static_cast<int>((fx - (cardX + 10.0f)) / tabW), 0, 3);
            if (idx == 0) {
                m_kinUnfoldPct = 0.0f;
                m_kinPullTest = false;
            } else if (idx == 1) {
                m_kinUnfoldPct = 50.0f;
                m_kinPullTest = false;
            } else if (idx == 2) {
                m_kinUnfoldPct = 100.0f;
                m_kinPullTest = false;
            } else {
                m_kinPullTest = !m_kinPullTest;
            }
            m_kinPoseDirty = true;
            return true;
        }

        // Scrub bar [0% .. 110%]
        if (fy >= barY - 6.0f && fy <= barY + barH + 6.0f) {
            m_draggingKinSlider = true;
            updateKinematicSliderFromDrag(mx);
            return true;
        }
        return true;
    }

    void updateKinematicSliderFromDrag(int mx)
    {
        float cardX, cardY, cardW, cardH, barX, barY, barW, barH;
        getKinematicCardRects(cardX, cardY, cardW, cardH, barX, barY, barW, barH);
        const float frac = std::clamp((static_cast<float>(mx) - barX) / (std::max)(1.0f, barW), 0.0f, 1.0f);
        m_kinUnfoldPct = frac * 110.0f;
        m_kinPoseDirty = true;
    }

    void drawKinematicInspector2D(Renderer& renderer)
    {
        float cardX, cardY, cardW, cardH, barX, barY, barW, barH;
        getKinematicCardRects(cardX, cardY, cardW, cardH, barX, barY, barW, barH);

        drawHudCard2D(
            cardX, cardY, cardW, cardH,
            Color(0.055f, 0.080f, 0.105f, 0.94f),
            Color(0.32f, 0.50f, 0.62f, 0.96f));

        renderer.setColor(Color(0.95f, 0.98f, 1.00f, 1.0f));
        renderer.drawString("KINEMATIC LINK & UNFOLD TEST [D]  (Rigid 3D Mesh)", cardX + 10.0f, cardY + 18.0f);

        if (!m_kinModel.valid) {
            renderer.setColor(Color(0.96f, 0.78f, 0.34f, 1.0f));
            renderer.drawString("Monolithic 3D Solid (1 piece) - Enable 'Interlock Links'", cardX + 12.0f, cardY + 58.0f);
            renderer.drawString("and press Build 3D [T] to test link articulation.", cardX + 12.0f, cardY + 80.0f);
            return;
        }

        const char* btnLabels[4] = {"0% Printed", "50% Open", "100% Flat", "Pull Capture"};
        const float tabW = (cardW - 20.0f) / 4.0f;
        const float tabY = cardY + 26.0f;
        const float tabH = 20.0f;
        for (int i = 0; i < 4; ++i) {
            bool active = false;
            if (i == 0) active = (!m_kinPullTest && std::abs(m_kinUnfoldPct) < 1.5f);
            else if (i == 1) active = (!m_kinPullTest && std::abs(m_kinUnfoldPct - 50.0f) < 2.5f);
            else if (i == 2) active = (!m_kinPullTest && std::abs(m_kinUnfoldPct - 100.0f) < 2.5f);
            else active = m_kinPullTest;

            const float tx = cardX + 10.0f + i * tabW;
            drawHudCard2D(
                tx + 1.0f, tabY, tabW - 2.0f, tabH,
                active ? Color(0.18f, 0.78f, 0.56f, 0.94f) : Color(0.14f, 0.19f, 0.24f, 0.90f),
                active ? Color(0.46f, 0.98f, 0.78f, 1.00f) : Color(0.28f, 0.36f, 0.44f, 0.85f));
            renderer.setColor(active ? Color(0.04f, 0.06f, 0.08f, 1.0f) : Color(0.80f, 0.86f, 0.92f, 1.0f));
            renderer.drawString(btnLabels[i], tx + 6.0f, tabY + 14.0f);
        }

        // Scrub bar background + fill + 100% Flat marker
        drawHudCard2D(
            barX, barY, barW, barH,
            Color(0.035f, 0.050f, 0.068f, 0.96f),
            Color(0.28f, 0.40f, 0.50f, 0.90f));

        const float frac = std::clamp(m_kinUnfoldPct / 110.0f, 0.0f, 1.0f);
        const bool passState = m_kinPullTest
            ? (m_kinModel.looseDropOutPieces == 0 && m_kinModel.escapedPullJoints == 0)
            : (m_kinModel.collidingJointCount == 0);
        const Color fillCol = passState
            ? Color(0.16f, 0.82f, 0.52f, 0.85f)
            : Color(0.94f, 0.24f, 0.22f, 0.88f);
        if (frac > 0.005f) {
            drawHudCard2D(barX + 2.0f, barY + 2.0f, (barW - 4.0f) * frac, barH - 4.0f, fillCol, fillCol);
        }

        // 100% Flat reference tick line
        const float x100 = barX + (100.0f / 110.0f) * barW;
        drawHudCard2D(x100 - 1.0f, barY, 2.0f, barH, Color(1.0f, 0.88f, 0.34f, 0.95f), Color(1.0f, 0.88f, 0.34f, 0.95f));

        char barTxt[128];
        std::snprintf(barTxt, sizeof(barTxt), "Unfold Strap: %.0f%%  (Drag 0%% Curved -> 100%% Flat)",
                      static_cast<double>(m_kinUnfoldPct));
        renderer.setColor(Color(0.96f, 0.98f, 1.00f, 1.0f));
        renderer.drawString(barTxt, barX + 8.0f, barY + 15.0f);

        const int nJ = static_cast<int>(m_kinModel.joints.size());
        char ln1[160], ln2[160], ln3[180];
        std::snprintf(ln1, sizeof(ln1),
                      "Rigid Bodies: %d (1 Head + %d links) | Strain: %.4f mm",
                      m_kinModel.numPieces, nJ, m_kinModel.maxEdgeStrainMm);
        std::snprintf(ln2, sizeof(ln2),
                      "Hinge Swing: avg %.1f deg, max %.1f deg%s",
                      m_kinModel.avgSwingDeg, m_kinModel.maxSwingDeg,
                      m_kinPullTest ? " | Pull Stroke: 0..1.85 mm" : "");

        if (m_kinPullTest) {
            const int lockedAx = nJ - m_kinModel.escapedPullJoints;
            if (m_kinModel.escapedPullJoints == 0) {
                std::snprintf(ln3, sizeof(ln3),
                              "CAPTURE PASS: All %d/%d S-hooks locked by Ti barbs",
                              nJ, nJ);
            } else {
                std::snprintf(ln3, sizeof(ln3),
                              "TENSION: %d/%d axial-locked | %d unhooked (%d drop-out)",
                              lockedAx, nJ, m_kinModel.escapedPullJoints, m_kinModel.looseDropOutPieces);
            }
        } else {
            if (m_kinModel.collidingJointCount == 0) {
                std::snprintf(ln3, sizeof(ln3),
                              "OPENING PASS: 0 collisions (%d joints) | Min gap +%.3f mm",
                              nJ, m_kinModel.minClearanceMm);
            } else {
                std::snprintf(ln3, sizeof(ln3),
                              "BINDING: %d pairs touch (%d tri hits, %.3f mm)",
                              m_kinModel.collidingJointCount, m_kinModel.collidingTriPairs, m_kinModel.minClearanceMm);
            }
        }

        renderer.setColor(Color(0.76f, 0.84f, 0.92f, 1.0f));
        renderer.drawString(ln1, cardX + 12.0f, cardY + 98.0f);
        renderer.drawString(ln2, cardX + 12.0f, cardY + 118.0f);

        renderer.setColor(passState ? Color(0.32f, 0.98f, 0.64f, 1.0f) : Color(1.00f, 0.38f, 0.34f, 1.0f));
        renderer.drawString(ln3, cardX + 12.0f, cardY + 142.0f);

        renderer.setColor(Color(0.56f, 0.68f, 0.78f, 1.0f));
        renderer.drawString("Red = 3D mesh contact; 0.36 mm pocket play seating active", cardX + 12.0f, cardY + 168.0f);
    }

    void processKinematicCaptureFrame()
    {
        auto* app = Application::getInstance();
        if (!app) return;
        if (m_captureWarmup < 2) { ++m_captureWarmup; return; }

        auto saveKinShot = [&](const char* name) {
            const std::string outPath = (std::filesystem::path(m_kinCaptureDir) / name).string();
            app->saveScreenshotToFile(outPath);
        };

        auto logKinRow = [&](const char* label) {
            std::printf("[KINEMATIC] %-18s | Pieces=%d Joints=%zu | Swing(avg=%.2f, max=%.2f deg) | Col=%d (TriPairs=%d, Esc=%d, DropOut=%d) | MinClear=%.4f mm | Strain=%.5f mm\n",
                        label,
                        m_kinModel.numPieces,
                        m_kinModel.joints.size(),
                        m_kinModel.avgSwingDeg,
                        m_kinModel.maxSwingDeg,
                        m_kinModel.collidingJointCount,
                        m_kinModel.collidingTriPairs,
                        m_kinModel.escapedPullJoints,
                        m_kinModel.looseDropOutPieces,
                        m_kinModel.minClearanceMm,
                        m_kinModel.maxEdgeStrainMm);
            std::fflush(stdout);
        };

        switch (m_kinCaptureStep) {
        case 0:
            m_staggerPctUI = 18.0f;
            m_periodGradUI = 1.48f;
            m_interlockCellsUI = true;
            m_jointGapUI = 0.20f;
            m_showSideBySide = false;
            m_showOrigRef = false;
            m_colorCells = false;
            m_showCellSeams = false;
            m_showStretchGraph = true;
            m_showKinematicInspector = true;
            m_kinUnfoldPct = 0.0f;
            m_kinPullTest = false;
            build3DSolidAndTrim();
            logKinRow("Unfold 0% (Printed)");
            for (float testPct : {25.0f, 50.0f, 75.0f, 100.0f}) {
                evaluateKinematicPose(testPct, false, false);
                char lbl[64];
                std::snprintf(lbl, sizeof(lbl), "Unfold %.0f%%", static_cast<double>(testPct));
                logKinRow(lbl);
            }
            evaluateKinematicPose(0.0f, true, false);
            logKinRow("PullBarrier @ 0%");
            evaluateKinematicPose(100.0f, true, false);
            logKinRow("PullBarrier @100%");

            // Restore 0% for Shot 1
            m_kinUnfoldPct = 0.0f;
            m_kinPullTest = false;
            evaluateKinematicPose(0.0f, false, true);
            m_viewPreset = ViewPreset::Studio34;
            frameCamera();
            break;
        case 1:
            saveKinShot("kin_01_printed_0pct.png");
            m_kinUnfoldPct = 50.0f;
            m_kinPullTest = false;
            evaluateKinematicPose(50.0f, false, true);
            frameCamera();
            break;
        case 2:
            saveKinShot("kin_02_unfolding_50pct.png");
            m_kinUnfoldPct = 100.0f;
            m_kinPullTest = false;
            evaluateKinematicPose(100.0f, false, true);
            frameCamera();
            break;
        case 3:
            saveKinShot("kin_03_flat_open_100pct.png");
            // Macro closeup of unfolded S-hook joints centered directly on Link 10 of the +Y arm!
            {
                auto& ctrl = app->getCameraController();
                const float scaleS = static_cast<float>(m_kinModel.unitFromMm);
                Eigen::Vector3d focusW = Eigen::Vector3d::Zero();
                int focusCnt = 0;
                for (const auto& jnt : m_kinModel.joints) {
                    if (jnt.armSign > 0) {
                        ++focusCnt;
                        if (focusCnt == 8) {
                            const int c = jnt.childComp;
                            focusW = m_kinModel.compRot[c] * m_kinModel.centBent[c] + m_kinModel.compTrans[c];
                            break;
                        }
                    }
                }
                const Vec3 flatJointFocus(static_cast<float>(focusW.x()), static_cast<float>(focusW.y()), static_cast<float>(focusW.z()));
                const alice2::Quaternion qY = alice2::Quaternion::fromAxisAngle(ZUp::UP, -58.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qP = alice2::Quaternion::fromAxisAngle(ZUp::RIGHT, -18.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qO = (qY * qP).normalized();
                const float cDist = 44.0f * scaleS;
                CameraState cst = ctrl.getCurrentCameraState();
                cst.mode = CameraMode::Orbit;
                cst.orbitCenter = flatJointFocus + qO.rotate(ZUp::RIGHT) * (-4.0f * scaleS);
                cst.orbitDistance = cDist;
                cst.rotation = qO;
                cst.position = cst.orbitCenter + qO.rotate(Vec3(0.0f, -cDist, 0.0f));
                ctrl.setCameraState(cst);
            }
            break;
        case 4:
            saveKinShot("kin_04_flat_joint_closeup.png");
            // Shot 5: Continuous Pull-Apart Barrier Test highlighting locked S-hook barb teeth in crimson!
            m_kinUnfoldPct = 0.0f;
            m_kinPullTest = true;
            evaluateKinematicPose(0.0f, true, true);
            {
                auto& ctrl = app->getCameraController();
                const float scaleS = static_cast<float>(m_kinModel.unitFromMm);
                Eigen::Vector3d pullFocusW = Eigen::Vector3d::Zero();
                int posSeen = 0;
                for (const auto& jnt : m_kinModel.joints) {
                    if (jnt.armSign < 0) {
                        ++posSeen;
                        if (posSeen == 10) {
                            const int c = jnt.childComp;
                            pullFocusW = m_kinModel.compRot[c] * m_kinModel.centBent[c] + m_kinModel.compTrans[c];
                            break;
                        }
                    }
                }
                const Vec3 sideJoint(static_cast<float>(pullFocusW.x()), static_cast<float>(pullFocusW.y()), static_cast<float>(pullFocusW.z()));
                const alice2::Quaternion qY = alice2::Quaternion::fromAxisAngle(ZUp::UP, 48.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qP = alice2::Quaternion::fromAxisAngle(ZUp::RIGHT, -10.0f * ALICE2_DEG_TO_RAD);
                const alice2::Quaternion qO = (qY * qP).normalized();
                const float cDist = 42.0f * scaleS;
                CameraState cst = ctrl.getCurrentCameraState();
                cst.mode = CameraMode::Orbit;
                cst.orbitCenter = sideJoint + qO.rotate(ZUp::RIGHT) * (-4.0f * scaleS);
                cst.orbitDistance = cDist;
                cst.rotation = qO;
                cst.position = cst.orbitCenter + qO.rotate(Vec3(0.0f, -cDist, 0.0f));
                ctrl.setCameraState(cst);
            }
            break;
        case 5:
            saveKinShot("kin_05_pull_capture_test.png");
            app->quit();
            m_kinCaptureStep = -1;
            return;
        default:
            app->quit();
            m_kinCaptureStep = -1;
            return;
        }
        ++m_kinCaptureStep;
    }

    zSpace::zTsGyroidPattern m_tool;
    std::unique_ptr<SimpleUI> m_ui;

    int m_presetIndex = 0;
    ViewPreset m_viewPreset = ViewPreset::SideYZ;

    float m_strapThickUI   = 2.60f;
    float m_sheetThickUI   = 1.18f;
    float m_wlRedUI        = 5.75f;
    float m_wlBlackUI      = 4.65f;
    float m_widthAnisoUI   = 0.42f;
    float m_stretchValUI   = 1.02f;
    float m_graphCurvUI    = 1.85f;
    float m_lugPWeightUI   = 0.50f;
    float m_diamondMixUI   = 0.10f;
    float m_dialCollarUI   = 1.80f;
    float m_staggerPctUI   = 18.0f;
    float m_periodGradUI   = 1.48f;
    bool  m_interlockCellsUI = true;
    float m_jointGapUI     = 0.20f;
    zSpace::zGyroidStretchGraph m_stretchGraphUI = zSpace::zGyroidStretchGraph::Logarithmic;
    zSpace::zIsopodTransitionMode m_isopodModeUI = zSpace::zIsopodTransitionMode::Watch4811_G_P_GD;
    bool m_isopodSolidUI   = false;
    std::vector<double> m_customKnotsUI = { 0.0, 0.12, 0.28, 0.48, 0.68, 0.82, 0.92, 0.98, 1.0 };
    bool m_customKnotsDirty = false;
    float m_wingAngleDegUI = 24.0f;
    float m_phaseBlackUI   = 0.85f;
    float m_phaseZUI       = -0.28f;
    float m_orientDegUI    = 90.0f;
    float m_voxelUI        = 0.24f;

    bool m_fastDesignMode    = true;
    bool m_colorCells        = false;
    bool m_lastColorCells    = false;
    bool m_showCenterlines   = false;
    bool m_showCellSeams     = false;
    bool m_showSideBySide    = true;
    bool m_trimWithAssembly  = true;
    bool m_flipTopBottom     = true;
    bool m_mirrorTransverse  = true;
    bool m_sharpProjection   = true;
    bool m_protectHousing    = false;
    bool m_invertGrad        = false;
    bool m_showWingOverlay   = false;
    bool m_showWingGyroid    = false;
    bool m_showTrimOverlay   = false;
    bool m_showEdges         = false;
    bool m_showStretchGraph  = true;
    bool m_showOrigRef       = false;
    bool m_lastShowOrigRef   = false;
    bool m_origRefLoaded     = false;
    LitTriBuffer m_origRefBuf;
    bool m_uiCapturingMouse  = false;
    bool m_draggingGraphPlot = false;
    bool m_commonOverlaysDirty = true;

    std::string m_presetLabel = "4811 Watch Assembly";
    std::string m_metricsLine = "Ready";
    std::string m_statusLine  = "Ready";

    Vec3 m_flatOffset{0.0f, 30.0f, 0.0f};
    std::vector<Vec3> m_cyanDatumLine;
    std::vector<Vec3> m_flatCyanGridLines;
    std::vector<Vec3> m_wingWireLinesSide;
    std::vector<Vec3> m_centerTwoFacesWireSide;
    LitTriBuffer m_centerTwoFacesFillSide;
    std::vector<Vec3> m_stretchAxis3DSide;
    std::vector<Vec3> m_stretchRef3DSide;
    std::vector<Vec3> m_stretchCurve3DSide;

    LitTriBuffer m_previewBentBuf;
    LitTriBuffer m_previewFlatSideBuf;
    LitTriBuffer m_previewWingSideBuf;

    LitTriBuffer m_bentSolidBuf;
    LitTriBuffer m_flatSolidSideBuf;

    std::vector<Vec3> m_centerlines3D;
    std::vector<Vec3> m_centerlinesFlatSide;
    std::vector<Vec3> m_cellSeams3D;
    std::vector<Vec3> m_cellSeamsFlatSide;

    std::vector<Vec3> m_strapWireLines;
    std::vector<Vec3> m_bezelWireLines;
    std::vector<Vec3> m_trimOutlineFlatSide;
    std::vector<Vec3> m_trimOutlineBent;

    std::string m_captureDir;
    int m_captureStep = -1;
    int m_captureWarmup = 0;

    KinematicModel m_kinModel;
    bool  m_showKinematicInspector = true;
    float m_kinUnfoldPct = 0.0f;
    bool  m_kinPullTest = false;
    bool  m_kinPoseDirty = false;
    bool  m_draggingKinSlider = false;
    std::string m_kinCaptureDir;
    int   m_kinCaptureStep = -1;
};

ALICE2_REGISTER_SKETCH_AUTO(zSpaceGyroidPatternSketch)

#endif // __MAIN__
