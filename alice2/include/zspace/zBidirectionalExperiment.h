#pragma once

#include <zspace/zToolsets/fabrication/slicing/zSlicer/HarmonicSlicer.h>
#include <chrono>
#include <cmath>
#include <iostream>
#include <sstream>

namespace alice2::slicing {

// Opt-in experiment adapter. The existing Harmonic/Heat UI modes are unchanged.
class BidirectionalExperiment : public zSpace::HarmonicSlicer {
public:
    zSpace::zTsBidirectional::Settings ExperimentSettings;
    zSpace::zTsBidirectional::Report ExperimentReport;
    bool SeedOnly = false;
    bool FinalBoundsSatisfied = false;
    double OptimizationAndRebuildMilliseconds = 0;
    double FinalPathMilliseconds = 0;
    std::string ExperimentFailure;

    bool retainAllPrintComponents() const override { return true; }

    bool computePostProcess(const zSpace::PrintSynSetting& print, bool parallel = true) override
    {
        using Clock = std::chrono::steady_clock;
        // The new solver is measured independently of the legacy mesh optimizer.
        const bool oldSurfaceSetting = i_Settings.HPrintHeight.OptimizeSurfaces;
        struct Restore { bool& Value; bool Previous; ~Restore() { Value = Previous; } } restore{i_Settings.HPrintHeight.OptimizeSurfaces,oldSurfaceSetting};
        i_Settings.HPrintHeight.OptimizeSurfaces = false;
        ExperimentReport = {}; ExperimentFailure.clear();FinalBoundsSatisfied=false;
        OptimizationAndRebuildMilliseconds = FinalPathMilliseconds = 0;
        if (!HarmonicSlicer::computePostProcess(print,parallel)) return false;
        if (SeedOnly) return true;

        ExperimentSettings.Parallel = parallel;
        ExperimentSettings.TargetHeight = i_Settings.LayerSpacing;
        if (i_Settings.HPrintHeight.Enabled) {
            ExperimentSettings.Minimum = i_Settings.HPrintHeight.Minimum;
            ExperimentSettings.Maximum = i_Settings.HPrintHeight.Maximum;
            ExperimentSettings.Tolerance = i_Settings.HPrintHeight.Tolerance;
        }
        std::vector<zSpace::zPointArray> targets(o_PrintPaths3D.size());
        std::vector<std::vector<double>> weights(targets.size());
        for(size_t k=0;k<targets.size();++k)for(const auto& path:o_PrintPaths3D[k]){
            zSpace::zPointArray points;zSpace::zIntArray edges;zSpace::zFnGraph fn(const_cast<zSpace::zObjGraph&>(path.graph));fn.getVertexPositions(points);fn.getEdgeData(edges);
            std::vector<double> local(points.size(),0);
            for(size_t i=0;i+1<edges.size();i+=2){const double length=std::sqrt(zSpace::zTsUtils::vecDistSq(points[edges[i]],points[edges[i+1]]));local[edges[i]]+=.5*length;local[edges[i+1]]+=.5*length;}
            for(double& w:local)w=(std::max)(w,1e-8);
            targets[k].insert(targets[k].end(),points.begin(),points.end());
            weights[k].insert(weights[k].end(),local.begin(),local.end());
        }
        const auto optimizationStart=Clock::now();
        const bool optimized=optimizeBidirectionalLayers(targets,ExperimentSettings,ExperimentReport,ExperimentFailure,&weights);
        OptimizationAndRebuildMilliseconds=std::chrono::duration<double,std::milli>(Clock::now()-optimizationStart).count();
        if(!optimized){
            const std::string cause=ExperimentFailure;
            // The publication helper restores the seed geometry if a rebuilt
            // chart fails. Restore its fabrication paths too for inspection.
            HarmonicSlicer::computePostProcess(print,parallel);
            _Status="Joint-stack experiment rejected: "+cause;o_ResultantPrintPath=zSpace::PrintPath();
            resetPrintStatistics();return false;
        }
        if(ExperimentReport.AcceptedIterations>0){
            const auto pathStart=Clock::now();
            const bool mapped=HarmonicSlicer::computePostProcess(print,parallel);
            FinalPathMilliseconds=std::chrono::duration<double,std::milli>(Clock::now()-pathStart).count();
            if(!mapped){ExperimentFailure=_Status;return false;}
        }
        FinalBoundsSatisfied=!o_PrintPaths3D.empty();
        double low=INFINITY,high=0;size_t outside=0;
        for(const auto& layer:o_PrintPaths3D)for(const auto& path:layer)for(double h:path.heights){
            low=(std::min)(low,h);high=(std::max)(high,h);
            if(!std::isfinite(h)||h<ExperimentSettings.Minimum-ExperimentSettings.Tolerance||h>ExperimentSettings.Maximum+ExperimentSettings.Tolerance)++outside;
        }
        FinalBoundsSatisfied=FinalBoundsSatisfied&&outside==0;
        std::ostringstream status;
        status<<"Joint-stack experiment: actual final TCP gaps ["<<low<<","<<high<<"] mm; outside="<<outside
              <<"; iterations="<<ExperimentReport.AcceptedIterations<<"/"<<ExperimentReport.OuterIterations
              <<"; correctionMs="<<ExperimentReport.Milliseconds
              <<"; geometry/chartMs="<<OptimizationAndRebuildMilliseconds
              <<"; finalPathMs="<<FinalPathMilliseconds<<"; "<<ExperimentReport.Status;
        _Status=status.str();std::cout<<"[BidirectionalExperiment] "<<_Status<<std::endl;
        if(!FinalBoundsSatisfied){o_ResultantPrintPath=zSpace::PrintPath();resetPrintStatistics();}
        return FinalBoundsSatisfied;
    }
};
}
