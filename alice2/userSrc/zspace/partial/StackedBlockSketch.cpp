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
#include <zspace/zToolsets/fabrication/slicing/utils/CourseGeometry.h>
#include <zspace/zToolsets/fabrication/slicing/utils/PreparedField.h>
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
struct StageTimer {
    using Clock=std::chrono::steady_clock;
    bool enabled=std::getenv("ALICE_SLICE_TIMING")!=nullptr;
    Clock::time_point start=Clock::now();
    void step(const char* name){
        if(!enabled)return;
        const auto end=Clock::now();
        std::cout<<"[stage] "<<name<<" "<<std::chrono::duration<double,std::milli>(end-start).count()<<std::endl;
        start=end;
    }
};
#include "SurfaceWallCourses.h"
#include "CentralTop.h"
#include "ReceivingStrip.h"
#include "BedTransition.h"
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
    std::vector<centralTop::ExtensionRow> extensionRows;
    void togglePen(bool extension=false){
        if(editor.open){editor.open=false;return;}
        if(!seamPreview || wallPreview.empty() || method<0){
            status="Slice a double-wall main block first.";return;
        }
        if(extension){
            if(!drawings[method].braceCurves || extensionRows.empty()){status="Slice the extension first.";return;}
            editor.beginExtension(drawings[method],extensionRows,input.Settings.LayerSpacing);
            return;
        }
        editor.begin(wallPreview,input.Settings.LayerSpacing,sections,wallRails,wallFolds);
        editor.inputCurves=inputBraceCurves;
        editor.showEdges=showWallEdges;
    }
    bool fixedLevels=[](){
        const auto* option=std::getenv("ALICE_HARMONIC_FIXED_LEVELS");
        return !option || std::string(option)=="1";
    }();
    static constexpr bool previewRays=false;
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
    // GPU lists depend on the active scene. Only transfer CPU data.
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
        if(geometry.contains("extensionRailIds")){
            const auto points=readLine(upper.at("points"));
            auto& rails=geometry.at("centralTop")["meshRails"];
            rails=nlohmann::json::array();
            for(const auto& ids:geometry.at("extensionRailIds")){
                nlohmann::json rail=nlohmann::json::array();
                for(size_t id:ids){
                    const auto& p=points.at(id);
                    rail.push_back({p.x(),p.y(),p.z()});
                }
                rails.push_back(rail);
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
    static std::string heightSummary(const std::vector<Move>& paths,double pitch){
        double integral=0.,length=0.,low=std::numeric_limits<double>::infinity(),high=0.;
        for(const auto& course:paths){
            for(const auto& t:course.targets){low=std::min(low,t.height);high=std::max(high,t.height);}
            for(size_t i=1;i<course.targets.size();++i){
                const auto& a=course.targets[i-1];const auto& b=course.targets[i];
                const double ds=(b.p-a.p).norm(),x=a.height-pitch,y=b.height-pitch;
                integral+=ds*(x*x+x*y+y*y)/3.;length+=ds;
            }
        }
        std::ostringstream band;
        band<<" | global | RMSE "<<std::fixed<<std::setprecision(3)
            <<(length>0.?std::sqrt(integral/length):0.)<<" mm (target "<<pitch<<" mm), print height "<<low<<" .. "<<high<<" mm";
        return band.str();
    }
    void run(bool harmonic) {
        extensionRows.clear();bodyFieldChart={};
        const size_t rayStart=domain::RayTree::queries;
        try {
            sections.clear();moves.clear();raw.clear();wallRails.clear();wallFolds.clear();wallPreview={};mode=layer=0;clearLayerFields();
            const auto started=std::chrono::steady_clock::now();
            StageTimer timing;
            auto block=input;
            // Keep the indexed control cage for authored rail and width lookups.
            block.Block=topologyBlock;block.FaceTags=topologyTags;block.FaceWidthIds=topologyWidths;
            view.slicerChoice=method;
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
                    if(const auto& curves=drawings[method].braceCurves)
                        (*receivingGeometry)["insertionCurves"]=curves->json();
                }
                const auto* routeGeometry=receivingGeometry?&*receivingGeometry:(braced?&geometry:nullptr);

                if(columns.size()<3 || block.Settings.BoundaryWidth.empty() ||
                   !(block.Settings.LayerSpacing>0) || !std::isfinite(block.Settings.LayerSpacing) ||
                   !(block.PrintSettings.ResampleLength>0) || !(block.PrintSettings.InnerResampleLength>0))
                    throw std::runtime_error("Invalid double-wall settings");
                appliedSmooth=smoothSetting;appliedAllowance=allowPercent;
                if(seamPreview)wallPreview.drawing=drawings[method];
                wallPreview.smooth=appliedSmooth/100.;
                wallPreview.allowance=seamPreview?block.Settings.LayerSpacing*appliedAllowance/100.:0.;
                surfaceWall::BodyFaceLabel bodyFaceTag;
                surfaceWall::BodyInnerFace bodyInnerFace;
                surfaceWall::BodyFaceMap bodyFaceMap;
                surfaceWall::BodyFieldChart chart;
                Job paths;
                std::vector<Move> result;
                bool initialChart=block.Settings._HArapIterations<=0;
                if (harmonic) {
                    view.slicer=std::make_unique<HarmonicSlicer>();
                    auto& op=*view.slicer;
                    op.setSettings(block.Settings);
                    op.setInputMesh(input.Block,input.FaceTags,input.FaceWidthIds);
                    op.setSlotAnchor(block.StartPoint);
                    timing.step("setup");
                    if(!op.computeBasicStructure())throw std::runtime_error(op.getStatus());
                    timing.step("structure_and_distances");
                    if(timing.enabled)std::cout<<"[size] tets="<<op.getTetVolume().Volumes.size()<<std::endl;
                    if(!op.computeHarmonicField())throw std::runtime_error(op.getStatus());
                    timing.step("scalar_field");
                    if(!op.computeVolumetricParameterization())throw std::runtime_error(op.getStatus());
                    timing.step("volume_uv");
                    const bool prescribed=braced && routeGeometry->contains("insertionCurves");
                    const bool fixed=fixedLevels && prescribed && block.Settings.PrintLayerCount==0;
                    const size_t nominal=fixed?surfaceWall::nominalIntervals(op):0;
                    if(!nominal && !op.computeContours())throw std::runtime_error(op.getStatus());
                    timing.step("native_sections");
                    rebuildTetWireGraph(view,scene());
                    timing.step("display_geometry");
                    auto buildWalls=[&](){
                        surfaceWall::build(op,columns,block,paths,result,seamPreview,&wallPreview,sections,previewRays,routeGeometry,&wallFolds,&bodyFaceTag,&chart,&bodyFaceMap,&bodyInnerFace,{},nominal,fixed);
                    };
                    try{buildWalls();}
                    catch(const surfaceWall::OutsideChart& e){
                        // A relaxed chart can cut across an authored return. Retry the
                        // entire stack in its initial UV coordinates so adjacent walls
                        // still share one parameterization and one sampling policy.
                        if(initialChart)throw;
                        std::cout<<"[chart] "<<e.what()<<". Retrying with initial UV."<<std::endl;
                        initialChart=true;
                        paths.clear();result.clear();sections.clear();wallFolds.clear();
                        chart={};bodyFaceMap={};bodyFaceTag={};bodyInnerFace={};
                        wallPreview={};
                        if(seamPreview)wallPreview.drawing=drawings[method];
                        wallPreview.smooth=appliedSmooth/100.;
                        wallPreview.allowance=seamPreview?block.Settings.LayerSpacing*appliedAllowance/100.:0.;
                        op.getSettings()._HArapIterations=0;
                        if(!nominal && !op.computeContours())throw std::runtime_error(op.getStatus());
                        buildWalls();
                    }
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
                timing.step("body_total");
                const bool curveMode=routeGeometry&&routeGeometry->contains("insertionCurves");
                const auto activeCurves=curveMode?seamCourses::BraceCurveSet::read(routeGeometry->at("insertionCurves")):seamCourses::BraceCurveSet{};
                const bool supportReturn=curveMode&&activeCurves.supportReturn;
                const int topCount=braced?centralTop::append(paths,result,geometry,block,previewRays,
                    curveMode?&wallPreview.drawnBodyAxes:nullptr,supportReturn,curveMode,&activeCurves.extension,
                    &extensionRows,seamCourses::junctionBraceRails(*routeGeometry)):0;
                timing.step("extension");
                if(bodyFaceTag){
                    const bool direct=curveMode;
                    auto changed=direct?std::vector<std::vector<size_t>>(result.size()):
                        frontierUSD::segmentFaceChanges(result,geometry,block,bodyFaceTag,bodyFaceMap,bodyInnerFace,false);
                    // Resolve the mutable chart cache on this thread. Each
                    // constant-fraction full then owns an immutable query.
                    std::vector<frontierUSD::FaceFieldChart> fullCharts(result.size());
                    if(direct){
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
                        if(direct && !frontierUSD::targetInterpolation::full(m))continue;
                        if(m.role=="extension"||m.role=="extension_partial"){
                            auto upperChart=frontierUSD::UpperFeatureField(geometry,m,block).chart();
                            frontierUSD::originalFeatures::mark(m,[&](double){return upperChart;},changed[i]);
                        }else{
                            frontierUSD::originalFeatures::mark(m,[&](double f){return chart(i,f);},changed[i]);
                        }
                    }
                    timing.step("feature_points");
                    if(direct){
                        const bool seat=activeCurves.extension.is_null() && routeGeometry && !seamCourses::junctionBraceRails(*routeGeometry).empty();
                        receivingStrip::Fit strip;
                        const bool fit=harmonic && supportReturn && geometry.contains("centralTop") &&
                            activeCurves.levelCount()==1 && !std::getenv("ALICE_DISABLE_STRIP_FIT");
                        frontierUSD::targetInterpolation::generate(result,block,seat,nullptr,[&](const auto& plans){
                            // Spread paired-wall bed correction over four bead widths, six for flow-balanced sections.
                            const double scale=harmonic && block.Settings.FlowWeight>0. ? 3. : 2.;
                            bedTransition::apply(plans,columns,block.Settings.LayerSpacing,0,scale);
                            if(fit && !strip.prepare(plans,geometry.at("centralTop"),block.Settings.OverlapWidth))
                                std::cout<<"[strip] incompatible receiving strip, retained native paths"<<std::endl;
                        });

                    }
                    else frontierUSD::matchFullCounts(result,changed);
                }
                else frontierUSD::markOuterFaceChanges(result,block.Block,block.FaceTags,geometry);
                if(topCount && geometry.contains("centralTop")){
                    const auto& top=geometry.at("centralTop");
                    centralTop::Plane end(readLine(top.at("free"))),begin(readLine(top.at("contact")));
                    frontierUSD::targetInterpolation::finishExtension(result,end.center,end.normal,
                        begin.normal,block.Settings.LayerSpacing);
                }
                timing.step("final_sampling");
                clearBeadDisplay();
                bodyFieldChart=std::move(chart);
                if(std::getenv("ALICE_BRACE_TEST")){
                    for(auto& m:result)for(size_t j=1;j<m.targets.size();++j){
                        const auto& a=m.targets[j-1];const auto& b=m.targets[j];
                        if((a.p-b.p).norm()<1.e-4)
                            std::cerr<<"Collapsed edge "<<m.layer<<" "<<j<<" "<<a.role<<" "<<b.role<<" "<<a.p.transpose()<<std::endl;
                    }
                }
                makeBeads(result,beads);
                timing.step("print_mesh");
                std::cout<<"Compute ms "<<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count()<<std::endl;
                const auto full=std::count_if(result.begin(),result.end(),[](const auto& move){return move.role=="lower";});
                const auto braceCount=std::count_if(result.begin(),result.end(),isBracePartial);
                const auto topPartials=std::count_if(result.begin(),result.end(),[](const Move& m){return m.role=="extension_partial";});
                size_t unsupported=0;
                for (const auto& move:result) unsupported+=move.unsupported.size();
                status=(harmonic?(initialChart?"Harmonic initial UV":"Harmonic ARAP"):"Topology unroll")+std::string(" | ")+std::to_string(full)+
                       " full + "+std::to_string(result.size()-full-braceCount-topCount-topPartials)+" wall pairs";
                if(harmonic && block.Settings.PrintLayerCount==0 && curveMode)
                    status+=fixedLevels?" | G for dynamic levels":" | G for fixed levels";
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
                    status+=heightSummary(result,block.Settings.LayerSpacing);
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

                if (unsupported) status+=" | "+std::to_string(unsupported)+" unsupported TCPs";
                if (seamPreview) status="PREVIEW | "+status+" | preview USDA";
                comparisonStatus=status;
                moves=std::move(result);
                raw=std::move(paths);
                mode=displayModeCount(method)-4;
                std::cout<<status<<std::endl;
                if(braced && std::getenv("ALICE_BRACE_TEST")){
                    if(std::getenv("ALICE_TEST_EDITORS")){
                        togglePen();
                        if(!editor.open)throw std::runtime_error("Body editor did not open");
                        togglePen();
                        togglePen(true);
                        if(!editor.open || !editor.extensionMode)throw std::runtime_error("Extension editor did not open");
                        togglePen();
                        std::cout<<"[editor] body and extension opened"<<std::endl;
                    }
                    if(const auto* file=std::getenv("ALICE_TEST_PROFILES")){
                        zPointArray points;zFnMesh(beads).getVertexPositions(points);
                        std::ofstream stream(file);
                        stream<<std::setprecision(14);
                        for(auto& v:points)stream<<v.x<<' '<<v.y<<' '<<v.z<<'\n';
                        if(!stream)throw std::runtime_error("Cannot export test profiles");
                    }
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
            seamPreview,false,wallPreview.drawing.complete()||bool(wallPreview.drawing.braceCurves),int(wallPreview.skipped.size()),
            wallPreview.drawing.braceCurves?wallPreview.drawing.braceCurves->json():nlohmann::json(nullptr));
        status=std::string(seamPreview?"Saved preview only | ":"Saved toolpath | ")+file.filename().string();
    }
#include "CornerBlockDisplay.h"
};
}
ALICE2_REGISTER_SKETCH_AUTO(StackedBlockSketch)
