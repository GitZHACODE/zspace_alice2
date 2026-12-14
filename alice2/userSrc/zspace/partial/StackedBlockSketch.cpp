#include <sstream>
#include <queue>
#include <chrono>
#include <functional>
#include <array>
#include <optional>
#include <alice2.h>
#include "../slicer/slicer.h"
#include <zspace/zIO/zUSDapi.h>

#include <sketches/SketchRegistry.h>
#include <zspace/slicing.h>
#include <zspace/zToolsets/fabrication/slicing/utils/IO.h>
#include <nlohmann/json.hpp>
#include <filesystem>
#include <future>
#include <thread>
#include <atomic>
#include <fstream>
#include <map>
#include <set>
#include <tuple>
#include <memory>
#include <iostream>
#include <windows.h>
#include <commdlg.h>
#include <iomanip>

// Windows headers define these legacy segmented-pointer aliases as macros.
#undef near
#undef far

using namespace alice2;
using namespace zSpace;
using namespace alice2::slicer;
namespace {
using Point = Eigen::Vector3d;
Point point(const nlohmann::json& value) {
    return {value.at(0).get<double>(),value.at(1).get<double>(),value.at(2).get<double>()};
}
Vec3 position(const Point& p) { return Vec3(p.x(),p.y(),p.z()); }
struct WallCourse { Point from,to; double width; bool onBrace; };
#include "BaselineInputTags.h"
#include "BraceRuns.h"
#include "StackedCourses.h"
#include "SectionFaceSource.h"
#include "FrontierUSD.h"
#include "SeamCourses.h"
#include "PeakWallCourses.h"
#include "SurfaceWallCourses.h"
#include "FaceSampleSupport.h"
#include "CourseMinimap.h"
#include "FrontierEditor.h"
#include "FaceTagInspector.h"
class StackedBlockSketch : public ISketch {
    zTsIO::SlicerUSDInput input;
    std::filesystem::path folder;
    std::vector<Move> moves;
    std::string comparisonStatus;
    FaceTagInspector faceInspector;
    surfaceWall::BodyFieldChart bodyFieldChart;
    zObjMesh beads;
    SlicerState view;
    Job raw;
    seamCourses::WallFrontierPreview wallPreview;
    int smoothSetting=85,allowPercent=0,frontierAction=-1;
    int appliedSmooth=85,appliedAllowance=0;
    FrontierEditor editor;
    std::array<seamCourses::FrontierDrawing,2> drawings;
    std::optional<seamCourses::BraceCurveSet> inputBraceCurves;
    static std::filesystem::path curveFile(std::filesystem::path inputFile){
        return inputFile.replace_extension(".insertion-curves.json");
    }
    void loadBraceDrawing(const std::filesystem::path& selected){
        inputBraceCurves.reset();
        if(!geometry.contains("insertionCurves"))return;
        inputBraceCurves=seamCourses::BraceCurveSet::read(geometry.at("insertionCurves"));
        auto current=*inputBraceCurves;
        const auto settings=curveFile(selected);
        if(std::filesystem::exists(settings)){
            std::ifstream in(settings);
            if(!in)throw std::runtime_error("Cannot open curve settings: "+settings.string());
            current=seamCourses::BraceCurveSet::read(nlohmann::json::parse(in));
            if(inputBraceCurves->supportReturn){
                current.supportReturn=true;
                current.levels[0]={};
            }
        }
        for(auto& methodDrawing:drawings)methodDrawing.braceCurves=current;
    }
    void saveBraceDrawing(const seamCourses::BraceCurveSet& curves){
        const auto dest=curveFile(source);
        auto temporary=dest;temporary+=L"."+std::to_wstring(GetCurrentProcessId())+L".tmp";
        try{
            std::ofstream out(temporary,std::ios::trunc);
            out.exceptions(std::ios::failbit|std::ios::badbit);
            out<<curves.json().dump(2)<<'\n';out.close();
            if(!MoveFileExW(temporary.c_str(),dest.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH))
                throw std::runtime_error("Cannot replace curve settings: "+dest.string());
        }catch(...){std::error_code ec;std::filesystem::remove(temporary,ec);throw;}
    }
    int penAction=-1;
    static bool isBracePartial(const Move& m){
        return m.role=="partial"&&!m.targets.empty()&&m.targets.front().role=="brace_partial";
    }
    static bool containsBrace(const Move& m){
        return m.role=="partial"&&std::any_of(m.targets.begin(),m.targets.end(),[](const auto& t){return t.role=="brace_partial";});
    }
    void togglePen(){
        if(editor.open){editor.open=false;return;}
        if(!canToggleRays || !seamPreview || wallPreview.empty() || method<0){
            status="Slice a double-wall main block first.";return;
        }
        editor.begin(wallPreview,input.Settings.LayerSpacing,sections,wallRails,wallFolds);
        editor.inputCurves=inputBraceCurves;
        editor.showEdges=showWallEdges;
    }
    bool previewRays=false, canToggleRays=false;
    bool seamPreview=false,shownSeamPreview=false,localExtension=false,shownExtension=false;
    Eigen::Affine3d sourceFrame=Eigen::Affine3d::Identity(),displayFrame=Eigen::Affine3d::Identity();
    bool hasSourceFrame=false,inputLocation=false,shownAtInput=false;
    void applyLocation(){
        if(inputLocation && !hasSourceFrame){
            inputLocation=false;status="This input has no original placement.";
        }
        if(inputLocation==shownAtInput)return;
        auto& controller=Application::getInstance()->getCameraController();
        const Vec3 c=controller.getOrbitCenter();
        Point center(c.x,c.y,c.z);
        if(inputLocation)center=displayFrame*center;
        else center=displayFrame.inverse()*center;
        controller.setOrbitCenter(position(center));
        shownAtInput=inputLocation;
    }
    Rings sections,wallRails;
    std::vector<Rings> wallFolds;
    bool showWallEdges=true;
    nlohmann::json geometry,upper;
    std::filesystem::path source;
    zObjMesh extension,topologyBlock;
    zIntArray topologyTags,topologyWidths;
    int importAction=-1,exportAction=-1,method=-1,lastMethod=-1,mode=0,layer=0;
    int cachedLayer=-1;
    zObjMeshScalarField grid;
    struct LayerFields {
        alice2::slicing::FieldGridSnapshot grid;
        zScalarArray path,width;
        InspectorPaths raw,samples;
        size_t used=0;
    };
    std::map<int,LayerFields> layerFields;
    size_t useClock=0;
    static std::filesystem::path dialog(bool save){
        wchar_t name[32768]={};OPENFILENAMEW d{};d.lStructSize=sizeof(d);d.hwndOwner=GetActiveWindow();d.lpstrFile=name;d.nMaxFile=32768;
        d.lpstrFilter=L"USD ASCII (*.usda)\0*.usda\0";d.lpstrDefExt=L"usda";d.Flags=OFN_NOCHANGEDIR|OFN_PATHMUSTEXIST|(save?OFN_OVERWRITEPROMPT:OFN_FILEMUSTEXIST);
        return (save?GetSaveFileNameW(&d):GetOpenFileNameW(&d))?std::filesystem::path(name):std::filesystem::path();
    }
    void load(const std::filesystem::path& selected){clearBeadDisplay();drawings={};editor={};
        ready=false;moves.clear();raw.clear();wallRails.clear();wallFolds.clear();wallPreview={};cachedLayer=-1;mode=layer=0;method=lastMethod=-1;
        view.slicer.reset();view.topoSlicer.reset();
        USDdoc doc;doc.open(selected.string());geometry=nlohmann::json::parse(doc.readString("/StackedJob","railData"));
        loadBraceDrawing(selected);
        inputLocation=false;applyLocation();hasSourceFrame=false;
        if(geometry.contains("jobToSourceYUpMM")){
            const auto& rows=geometry.at("jobToSourceYUpMM");
            Eigen::Matrix4d m;
            for(int i=0;i<4;++i)for(int j=0;j<4;++j)m(i,j)=rows.at(i).at(j).get<double>();
            sourceFrame.matrix()=m;
            if(!m.allFinite() || !sourceFrame.linear().isUnitary(1e-7) ||
               sourceFrame.linear().determinant()<0 || !m.row(3).isApprox(Eigen::RowVector4d(0,0,0,1)))
                throw std::runtime_error("Invalid source placement");
            // The source stage is Y-up; Alice's world and camera are Z-up.
            displayFrame=Eigen::AngleAxisd(std::acos(-1.)*.5,Point::UnitX())*sourceFrame;
            hasSourceFrame=true;
        }
        printExtension=false;
        const bool useBracing=geometry.value("useBracing",true);
        if(!useBracing){
            for(const char* k:{"lower","upper","extensionSupportEdges"})geometry[k]=nlohmann::json::array();
            geometry.erase("extensionBraceBottom");geometry.erase("extensionBraceTop");geometry["checkBraceTrims"]=false;
        }
        auto readMesh=[&](std::string prim,zObjMesh& mesh){
            auto xyz=doc.readWorldPoints(prim);zPointArray pts;for(auto p:xyz)pts.emplace_back(p[0],p[1],p[2]);
            auto counts=doc.readIntArray(prim,"faceVertexCounts"),indices=doc.readIntArray(prim,"faceVertexIndices"); zFnMesh(mesh).create(pts,counts,indices);
        };
        readMesh("/StackedJob/AG_block",topologyBlock);
        topologyTags=doc.readIntArray("/StackedJob/Slicer_data","block:FaceTag");
        topologyWidths=doc.readIntArray("/StackedJob/Slicer_data","block:widthid");
        upper=nlohmann::json::object();
        if(geometry.contains("centralTop") || printExtension || (useBracing && !geometry.value("extensionSupportEdges",nlohmann::json::array()).empty())){
            readMesh("/StackedJob/Extension",extension);
            upper["points"]=doc.readWorldPoints("/StackedJob/Extension");
            upper["distance"]=doc.readDoubleArray("/StackedJob/Extension","contactDistance");upper["braces"]=geometry.value("extensionSupportEdges",geometry.at("upper"));
            if(geometry.contains("extensionBraceTop")){
                upper["extensionBraceBottom"]=geometry.at("extensionBraceBottom");
                upper["extensionBraceTop"]=geometry.at("extensionBraceTop");
            }
            auto ids=doc.readIntArray("/StackedJob/Extension","faceVertexIndices");size_t offset=0;
            for(auto count:doc.readIntArray("/StackedJob/Extension","faceVertexCounts")){
                if(count!=4||offset+4>ids.size())throw std::runtime_error("Expected extension quads");
                upper["faces"].push_back(zIntArray(ids.begin()+offset,ids.begin()+offset+4));offset+=4;
            }
        }
        readBaselineInput(selected,doc,input);
        source=selected;view.inputMesh=input.Block;view.faceTags=input.FaceTags;view.faceWidthIds=input.FaceWidthIds;
        view.settings=input.Settings;view.bracingGraph=input.Bracing;view.topBracingGraph=input.TopBracing;
        view.haveBracing=view.haveTopBracing=useBracing;
        if(!useBracing){view.bracingGraph=zObjGraph();view.topBracingGraph=zObjGraph();}
        view.haveSlotAnchor=view.inputLoaded=true;view.slotAnchor=input.StartPoint;
        std::string groups;buildInputGroups(view,scene(),groups);focusCameraOnInputMesh(view,scene());
        ready=true;status=source.filename().string();
    }
    std::string status;
    bool ready=false,printExtension=true;
    static std::string heightSummary(const std::vector<Move>& paths){
        double integral=0.,length=0.;
        for(const auto& course:paths){
            for(size_t i=1;i<course.targets.size();++i){
                const auto& a=course.targets[i-1];const auto& b=course.targets[i];
                const double ds=(b.p-a.p).norm(),x=a.height-1.35,y=b.height-1.35;
                integral+=ds*(x*x+x*y+y*y)/3.;length+=ds;
            }
        }
        std::ostringstream band;
        band<<" | global | RMSE "<<std::fixed<<std::setprecision(3)
            <<(length>0.?std::sqrt(integral/length):0.)<<" mm (target 1.35 mm)";
        return band.str();
    }
    void run(bool harmonic) {
        canToggleRays=false;bodyFieldChart={};
        const size_t rayStart=domain::RayTree::queries;
        try {
            moves.clear();raw.clear();wallRails.clear();wallFolds.clear();wallPreview={};mode=layer=0;clearLayerFields();
            const auto started=std::chrono::steady_clock::now();
            auto block=input;
            if(!harmonic){block.Block=topologyBlock;block.FaceTags=topologyTags;block.FaceWidthIds=topologyWidths;}
            view.slicerChoice=harmonic?kSlicerHarmonic:kSlicerTopology;
            Rings columns;for(const auto& rail:geometry["columns"])columns.push_back(readLine(rail));
            wallRails=columns;
            // Build the wall frontier on the same slice charts as the
            // standard slicers. The stacked extension uses its own workflow.
            const bool braced=seamPreview&&view.haveBracing&&!geometry.at("lower").empty();
            if(!printExtension && block.Settings.DoubleBoundary && (braced || !view.haveBracing)){
                std::optional<nlohmann::json> receivingGeometry;
                if(braced && geometry.contains("centralTop")){
                    Line cap;
                    for(const auto& rail:columns)cap.push_back(rail.back());
                    const auto& settings=block.Settings;
                    const double rib=zTsField::printedWidth(settings.BracingWidth,false,settings.DoubleBoundary,settings.OverlapWidth);
                    receivingGeometry=receivingBraceGuides(geometry,upper,cap,rib,settings.OverlapWidth);
                    if(const auto& curves=drawings[harmonic?0:1].braceCurves)
                        (*receivingGeometry)["insertionCurves"]=curves->json();
                }
                const auto* routeGeometry=receivingGeometry?&*receivingGeometry:(braced?&geometry:nullptr);

                canToggleRays=false;previewRays=false;
                if(columns.size()<3 || block.Settings.BoundaryWidth.empty() ||
                   !(block.Settings.LayerSpacing>0) || !std::isfinite(block.Settings.LayerSpacing) ||
                   !(block.PrintSettings.ResampleLength>0) || !(block.PrintSettings.InnerResampleLength>0))
                    throw std::runtime_error("Invalid double-wall settings");
                appliedSmooth=smoothSetting;appliedAllowance=allowPercent;
                if(seamPreview)wallPreview.drawing=drawings[harmonic?0:1];
                wallPreview.smooth=appliedSmooth/100.;
                wallPreview.allowance=seamPreview?block.Settings.LayerSpacing*appliedAllowance/100.:0.;
                surfaceWall::BodyFaceLabel bodyFaceTag;
                surfaceWall::BodyInnerFace bodyInnerFace;
                surfaceWall::BodyFaceMap bodyFaceMap;
                surfaceWall::BodyFieldChart chart;
                Job paths;
                std::vector<Move> result;
                if (harmonic) {
                    view.slicer=std::make_unique<HarmonicSlicer>();
                    auto& op=*view.slicer;
                    op.setSettings(block.Settings);
                    op.setInputMesh(block.Block,solverFaceTags(block.FaceTags),block.FaceWidthIds);
                    op.setSlotAnchor(block.StartPoint);
                    if (!op.computeBasicStructure() || !op.computeHarmonicField() ||
                        !op.computeVolumetricParameterization() || !op.computeContours())
                        throw std::runtime_error(op.getStatus());
                    rebuildTetWireGraph(view,scene());
                    surfaceWall::build(op,columns,block,paths,result,seamPreview,&wallPreview,sections,previewRays,routeGeometry,&wallFolds,&bodyFaceTag,&chart,&bodyFaceMap,&bodyInnerFace);
                } else {
                    view.topoSlicer=std::make_unique<TopologySlicer>();
                    auto& op=*view.topoSlicer;
                    op.setSettings(block.Settings);
                    op.setInputMesh(block.Block,braced?surfaceWall::nativeBodyFaceInputTags(block.FaceTags):solverFaceTags(block.FaceTags),block.FaceWidthIds);
                    if(braced)op.setBracingGraph(block.Bracing);
                    op.setSlotAnchor(block.StartPoint);
                    if (!op.computeBasicStructure() || !op.computeSlice() || !op.computeUnroll())
                        throw std::runtime_error(op.getStatus());
                    surfaceWall::build(op,columns,block,paths,result,seamPreview,&wallPreview,sections,previewRays,routeGeometry,&wallFolds,&bodyFaceTag,&chart,&bodyFaceMap,&bodyInnerFace);
                }
                const bool curveMode=routeGeometry&&routeGeometry->contains("insertionCurves");
                const auto activeCurves=curveMode?seamCourses::BraceCurveSet::read(routeGeometry->at("insertionCurves")):seamCourses::BraceCurveSet{};
                const bool supportReturn=curveMode&&activeCurves.supportReturn;
                const int topCount=0;
                if(bodyFaceTag){
                    const bool direct=curveMode && !previewRays;
                    const Move first=direct?result.front():Move{};
                    auto changed=direct?std::vector<std::vector<size_t>>(result.size()):
                        frontierUSD::segmentFaceChanges(result,geometry,block,bodyFaceTag,bodyFaceMap,bodyInnerFace,false);
                    // Resolve the mutable chart cache on this thread. Each
                    // constant-fraction full then owns an immutable query.
                    std::vector<frontierUSD::FaceFieldChart> fullCharts(result.size());
                    if(harmonic && direct){
                        for(size_t i=0;i<result.size();++i){
                            const auto& m=result[i];
                            if(m.role!="lower" || m.targets.empty())continue;
                            const double f=m.targets.front().sectionFraction;
                            if(std::all_of(m.targets.begin(),m.targets.end(),[&](const Target& t){return t.sectionFraction==f;}))
                                fullCharts[i]=chart(i,f);
                        }
                        std::vector<std::exception_ptr> errors(result.size());
                        #pragma omp parallel for schedule(dynamic) num_threads(6)
                        for(int i=0;i<int(result.size());++i)if(fullCharts[i].owner){
                            try{frontierUSD::originalFeatures::mark(result[i],[&](double){return fullCharts[i];},changed[i]);}
                            catch(...){errors[i]=std::current_exception();}
                        }
                        for(const auto& error:errors)if(error)std::rethrow_exception(error);
                    }
                    for(size_t i=0;i<result.size();++i){
                        if(fullCharts[i].owner)continue;
                        auto& m=result[i];
                        if(direct && i && !frontierUSD::targetInterpolation::full(m))continue;
                        if(m.role=="extension"||m.role=="extension_partial"){
                            auto upperChart=frontierUSD::UpperFeatureField(geometry,m,block).chart();
                            frontierUSD::originalFeatures::mark(m,[&](double){return upperChart;},changed[i]);
                        }else{
                            frontierUSD::originalFeatures::mark(m,[&](double f){return chart(i,f);},changed[i]);
                        }
                    }
                    if(direct){
                        const bool seat=activeCurves.extension.is_null() && routeGeometry && !seamCourses::junctionBraceRails(*routeGeometry).empty();
                        frontierUSD::targetInterpolation::generate(result,first,block,seat,nullptr);
                    }
                    else frontierUSD::matchFullCounts(result,changed);
                    if(previewRays){
                        auto& mesh=harmonic?view.slicer->getIsoMeshes():view.topoSlicer->getIsoMeshes();
                        auto& flat=harmonic?view.slicer->getIsoMeshes2D():view.topoSlicer->getIsoMeshes2D();
                        const surfaceWall::Section bed(mesh.front(),flat.front(),columns);
                        checkFaceSampleSupport(result,changed,bed.facets,block.Settings.LayerSpacing,curveMode);
                    }
                }
                else frontierUSD::markOuterFaceChanges(result,block.Block,block.FaceTags,geometry);
                clearBeadDisplay();
                bodyFieldChart=std::move(chart);
                makeBeads(result,beads);
                std::cout<<"Compute ms "<<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count()<<std::endl;
                const auto full=std::count_if(result.begin(),result.end(),[](const auto& move){return move.role=="lower";});
                const auto braceCount=std::count_if(result.begin(),result.end(),isBracePartial);
                const auto topPartials=std::count_if(result.begin(),result.end(),[](const Move& m){return m.role=="extension_partial";});
                size_t unsupported=0;
                for (const auto& move:result) unsupported+=move.unsupported.size();
                status=(harmonic?"Harmonic ARAP":"Topology unroll")+std::string(" | ")+std::to_string(full)+
                       " full + "+std::to_string(result.size()-full-braceCount-topCount-topPartials)+" wall pairs";
                if(topCount)status+=" | top "+std::to_string(topCount)+" full + "+std::to_string(topPartials)+" partial";
                if(braced){
                    status+=" | "+std::to_string(std::count_if(result.begin(),result.end(),containsBrace))+" pairs with braces";

                }
                if(seamPreview){
                    size_t below=0,above=0;
                    for(const auto& path:result)for(const auto& t:path.targets){
                        below+=t.height<block.Settings.LayerSpacing-1e-7;
                        above+=t.height>2*block.Settings.LayerSpacing+1e-7;
                    }
                    std::cout<<"Bead ray queries "<<domain::RayTree::queries-rayStart
                             <<" | projected low "<<below<<" high "<<above<<std::endl;
                }
                if(braced){
                    status+=heightSummary(result);
                }
                if(wallPreview.drawing.braceCurves)status+=" | Insertions prescribed by curves (U)";
                else if(wallPreview.drawing.complete()){
                    status+=braced?" | Drawn primary reach (U)":" | Exact (U)";
                    if(!wallPreview.skipped.empty()){
                        status+=" | Skipped "+std::to_string(wallPreview.skipped.size())+" (first "+std::to_string(wallPreview.skipped.front())+")";
                        std::cout<<"Invalid drawn intervals";
                        for(auto i:wallPreview.skipped)std::cout<<" "<<i;
                        std::cout<<std::endl;
                    }
                }
                if(harmonic && canToggleRays) status+=previewRays?" | Rays on (R)":" | Rays off (R) - support unchecked";

                if (unsupported) status+=" | "+std::to_string(unsupported)+" unsupported TCPs";
                if (seamPreview) status="PREVIEW | "+status+" | preview USDA";
                comparisonStatus=status;
                moves=std::move(result);
                raw=std::move(paths);
                mode=displayModeCount(method)-4;
                std::cout<<status<<std::endl;
                if(braced && std::getenv("ALICE_BRACE_TEST")){
                    if(const char* dest=std::getenv("ALICE_BRACE_EXPORT"))exportToolpath(dest);
                    std::ofstream out(folder.parent_path()/(harmonic?"check-harmonic.tsv":"check-topology.tsv"));
                    out<<std::setprecision(14);
                    for(auto& m:moves)for(auto& t:m.targets)out<<m.layer<<' '<<m.role<<' '<<t.role<<' '<<t.p.transpose()<<' '<<t.axis.transpose()<<' '<<t.height<<' '<<t.width<<'\n';
                    out.close();
                    std::exit(0);
                }

                return;
            }

            throw std::runtime_error("Partial layers require a double-boundary body with valid brace guides.");
        } catch(const std::exception& e){status=e.what();std::cerr<<status<<std::endl;if(std::getenv("ALICE_BRACE_TEST"))std::exit(2);}
    }
    void exportToolpath(const std::filesystem::path& file){
        frontierUSD::save(file,source,moves,beads,inputLocation?&sourceFrame:nullptr,
            seamPreview,canToggleRays&&previewRays,wallPreview.drawing.complete()||bool(wallPreview.drawing.braceCurves),int(wallPreview.skipped.size()),
            wallPreview.drawing.braceCurves?wallPreview.drawing.braceCurves->json():nlohmann::json(nullptr));
        status=std::string(seamPreview?"Saved preview only | ":"Saved toolpath | ")+file.filename().string();
    }
#include "CornerBlockDisplay.h"
};
}
ALICE2_REGISTER_SKETCH_AUTO(StackedBlockSketch)
