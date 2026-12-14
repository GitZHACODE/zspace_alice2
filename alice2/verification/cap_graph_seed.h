#pragma once

// Verification-only initializer for a planar bottom and an extruded roof cap.
// This recognizes geometry; it never clamps a free scalar value to [0,1].
#include <zspace/zToolsets/fabrication/slicing/zSlicer/HarmonicSlicer.h>
#include <nlohmann/json.hpp>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace alice2::slicing {
inline bool applyCapGraphSeed(zSpace::HarmonicField& tet,nlohmann::json& report,std::string& error) {
    using V=Eigen::Vector3d;
    using Tri=std::array<int,3>;
    using J=nlohmann::json;
    report={{"method","Verification-only planar-bottom / extruded-top cap fraction"},
            {"applied",false},{"freeValuesClamped",false}};
    error.clear();
    const auto fail=[&](const std::string& why){error=why;report["error"]=why;return false;};
    const auto position=[&](int i){return zSpace::zTsUtils::toEigenVec(tet.Vertices.at(size_t(i)).Position);};
    if(tet.Vertices.empty()||tet.UVW.size()!=tet.Vertices.size()||tet.vertextag.size()!=tet.Vertices.size()||tet.FaceTags.size()!=tet.Faces.size())
        return fail("Cap graph seed needs complete nodal field and cap identities.");
    std::vector<Tri> bottomFaces,topFaces;std::set<int> bottomIds,topIds;
    V bottomCenter=V::Zero(),topCenter=V::Zero(),normal=V::Zero();double bottomArea=0,topArea=0,coordinate=1;
    try {
        for(const auto& vertex:tet.Vertices){const V p=zSpace::zTsUtils::toEigenVec(vertex.Position);
            if(!p.allFinite())return fail("Cap graph seed has a nonfinite volume vertex.");
            coordinate=(std::max)(coordinate,p.cwiseAbs().maxCoeff());}
        for(size_t f=0;f<tet.Faces.size();++f){
            const bool bottom=tet.FaceTags[f]==zSpace::HarmonicField::TetFaceTag::Bottom;
            const bool top=tet.FaceTags[f]==zSpace::HarmonicField::TetFaceTag::Top;
            if(!bottom&&!top)continue;
            if(!tet.Faces[f].Valid)return fail("Cap graph seed has an invalid tagged cap triangle.");
            const auto& ids=tet.Faces[f].VertexIds;const V a=position(ids[0]),b=position(ids[1]),c=position(ids[2]);
            const V cross=(b-a).cross(c-a);const double area=cross.norm();
            if(!(area>0)||!std::isfinite(area))return fail("Cap graph seed has a degenerate cap triangle.");
            if(bottom){bottomFaces.push_back(ids);bottomIds.insert(ids.begin(),ids.end());normal+=cross;bottomCenter+=area*(a+b+c)/3;bottomArea+=area;}
            else{topFaces.push_back(ids);topIds.insert(ids.begin(),ids.end());topCenter+=area*(a+b+c)/3;topArea+=area;}
        }
        if(bottomFaces.empty()||topFaces.empty()||!(normal.norm()>0))return fail("Cap graph seed needs both consistently oriented caps.");
        bottomCenter/=bottomArea;topCenter/=topArea;normal.normalize();
        if(normal.dot(topCenter-bottomCenter)<0)normal=-normal;
        const double tolerance=(std::max)(1e-6,8*double(std::numeric_limits<float>::epsilon())*coordinate);
        if(normal.dot(topCenter-bottomCenter)<=tolerance)return fail("Cap separation does not orient a positive intrinsic axis.");
        for(int id:bottomIds)if(std::abs(normal.dot(position(id)-bottomCenter))>tolerance)
            return fail("Bottom cap is not planar within source-coordinate precision.");
        Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero(),slopeCovariance=Eigen::Matrix3d::Zero();
        for(int id:topIds){const V q=position(id)-topCenter;const V projected=q-normal*normal.dot(q);covariance+=projected*projected.transpose();}
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(covariance);
        if(eigen.info()!=Eigen::Success)return fail("Top cap projected frame could not be recovered.");
        // Normal variation identifies the profile direction independently of
        // asymmetric cap triangulation / Steiner-vertex sampling density.
        for(const auto& ids:topFaces){const V a=position(ids[0]),b=position(ids[1]),c=position(ids[2]);const V cross=(b-a).cross(c-a);
            const double axial=cross.dot(normal);if(std::abs(axial)>1e-10*cross.norm()){
                const V slope=(cross-normal*axial)/axial;slopeCovariance+=cross.norm()*slope*slope.transpose();}}
        std::vector<V> directions;
        if(slopeCovariance.trace()>1e-16*topArea){Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> slopes(slopeCovariance);
            if(slopes.info()==Eigen::Success)directions.push_back(slopes.eigenvectors().col(2));}
        directions.push_back(eigen.eigenvectors().col(2));directions.push_back(eigen.eigenvectors().col(1));
        std::vector<std::pair<double,double>> knots;V axis=V::Zero(),transverse=V::Zero();std::string rejected;
        const auto graph=[&](double s,double& h,const std::vector<std::pair<double,double>>& profile){
            if(profile.size()<2||s<profile.front().first-tolerance||s>profile.back().first+tolerance)return false;
            auto hi=std::upper_bound(profile.begin(),profile.end(),s,[](double value,const auto& p){return value<p.first;});
            size_t k=hi==profile.begin()?0:size_t(hi-profile.begin()-1);k=(std::min)(k,profile.size()-2);
            const double span=profile[k+1].first-profile[k].first;
            h=profile[k].second+(s-profile[k].first)*(profile[k+1].second-profile[k].second)/span;
            return std::isfinite(h)&&h>tolerance;
        };
        // Test both intrinsic projected principal axes; reject rather than use
        // an arbitrary extension when the cap is not an extruded height graph.
        for(V direction:directions){
            direction-=normal*normal.dot(direction);
            if(direction.norm()<1e-10)continue;direction.normalize();Eigen::Index major;direction.cwiseAbs().maxCoeff(&major);
            if(direction[major]<0)direction=-direction;
            const V across=normal.cross(direction).normalized();std::vector<std::pair<double,double>> samples;
            for(int id:topIds){const V q=position(id)-bottomCenter;samples.emplace_back(direction.dot(q),normal.dot(q));}
            std::sort(samples.begin(),samples.end());std::vector<std::pair<double,double>> profile;bool valid=true;
            for(size_t first=0;first<samples.size();){size_t last=first+1;double sumS=samples[first].first,sumH=samples[first].second,lo=sumH,hi=sumH;
                while(last<samples.size()&&samples[last].first-samples[first].first<=tolerance){sumS+=samples[last].first;sumH+=samples[last].second;lo=(std::min)(lo,samples[last].second);hi=(std::max)(hi,samples[last].second);++last;}
                if(hi-lo>2*tolerance){valid=false;rejected="Top cap height changes along the proposed extrusion direction.";break;}
                profile.emplace_back(sumS/(last-first),sumH/(last-first));first=last;}
            if(!valid||profile.size()<2)continue;
            std::vector<std::pair<double,double>> coverage;
            for(const auto& ids:topFaces){V p[3];double s[3],h[3];for(int j=0;j<3;++j){p[j]=position(ids[j])-bottomCenter;s[j]=direction.dot(p[j]);h[j]=normal.dot(p[j]);}
                const V cross=(p[1]-p[0]).cross(p[2]-p[0]);
                if(std::abs(cross.dot(normal))<=1e-10*cross.norm()){valid=false;rejected="Top cap has a vertical or overlapping projected facet.";break;}
                const double low=(std::min)({s[0],s[1],s[2]}),high=(std::max)({s[0],s[1],s[2]});coverage.emplace_back(low,high);
                // Checking every profile knot across each affine triangle,
                // including its boundary intersections, verifies whole facets
                // rather than fitting arbitrary heights only at the vertices.
                for(const auto& knot:profile){if(knot.first<low-tolerance||knot.first>high+tolerance)continue;
                    for(int j=0;j<3;++j){const int next=(j+1)%3;const double ds=s[next]-s[j];
                        if(std::abs(ds)<=tolerance){if(std::abs(s[j]-knot.first)<=tolerance&&(std::abs(h[j]-knot.second)>3*tolerance||std::abs(h[next]-knot.second)>3*tolerance))valid=false;}
                        else{const double t=(knot.first-s[j])/ds;if(t>=0&&t<=1&&std::abs(h[j]+t*(h[next]-h[j])-knot.second)>3*tolerance)valid=false;}
                    }
                    if(!valid){rejected="Top cap triangles do not share one extruded piecewise-linear height graph.";break;}
                }
                if(!valid)break;
            }
            if(!valid)continue;
            std::sort(coverage.begin(),coverage.end());double end=profile.front().first;
            for(const auto& interval:coverage){if(interval.first>end+tolerance){valid=false;break;}end=(std::max)(end,interval.second);}
            if(!valid||end<profile.back().first-tolerance){rejected="Top graph has an uncovered profile interval.";continue;}
            for(const auto& vertex:tet.Vertices){double top;const V p=zSpace::zTsUtils::toEigenVec(vertex.Position)-bottomCenter;
                if(!graph(direction.dot(p),top,profile)){valid=false;rejected="A volume vertex is outside the recognized roof profile domain.";break;}}
            if(valid){axis=direction;transverse=across;knots=std::move(profile);break;}
        }
        if(knots.empty())return fail(rejected.empty()?"Top cap is not a recognized extruded graph.":rejected);
        std::vector<float> values(tet.Vertices.size());double minimum=INFINITY,maximum=-INFINITY,minTop=INFINITY,maxTop=0;
        int bottomCount=0,topCount=0,projectionMisses=0,numericalDomainExtensions=0;
        for(size_t i=0;i<tet.Vertices.size();++i){const V p=position(int(i))-bottomCenter;const double s=axis.dot(p),height=normal.dot(p);double top;
            if(!graph(s,top,knots))return fail("Volume vertex has no recognized cap-graph height.");
            minTop=(std::min)(minTop,top);maxTop=(std::max)(maxTop,top);
            numericalDomainExtensions+=s<knots.front().first||s>knots.back().first;
            double value=height/top;
            if(tet.vertextag[i]==int(zSpace::VertexTag::Bottom)){if(std::abs(height)>tolerance)return fail("Bottom Dirichlet node is off the recognized cap plane.");value=0;++bottomCount;}
            else if(tet.vertextag[i]==int(zSpace::VertexTag::Top)){if(std::abs(height-top)>3*tolerance)return fail("Top Dirichlet node is off the recognized roof graph.");value=1;++topCount;}
            if(!std::isfinite(value)||value<0||value>1)return fail("Unclamped cap fraction leaves [0,1] at volume vertex "+std::to_string(i)+".");
            values[i]=float(value);minimum=(std::min)(minimum,value);maximum=(std::max)(maximum,value);
            bool projected=false;const Eigen::Vector2d q(s,transverse.dot(p));
            for(const auto& ids:topFaces){Eigen::Vector2d a[3];for(int j=0;j<3;++j){const V v=position(ids[j])-bottomCenter;a[j]={axis.dot(v),transverse.dot(v)};}
                Eigen::Matrix2d matrix;matrix.col(0)=a[1]-a[0];matrix.col(1)=a[2]-a[0];
                if(std::abs(matrix.determinant())<1e-20)continue;const Eigen::Vector2d b=matrix.inverse()*(q-a[0]);
                if(b.x()>=-1e-7&&b.y()>=-1e-7&&b.sum()<=1+1e-7){projected=true;break;}}
            projectionMisses+=!projected;
        }
        if(!bottomCount||!topCount)return fail("Cap graph seed has no nodal cap Dirichlet identities.");
        double minGradient=INFINITY,minAxialGradient=INFINITY;
        if(tet.VolumeBasisGradients.size()!=tet.Volumes.size())return fail("Cap graph seed needs cached tetrahedral gradient operators.");
        for(size_t t=0;t<tet.Volumes.size();++t)if(tet.Volumes[t].Valid){Eigen::Vector4d f;for(int j=0;j<4;++j)f[j]=values[size_t(tet.Volumes[t].VertexIds[j])];
            const V gradient=tet.VolumeBasisGradients[t]*f;
            if(!gradient.allFinite()||gradient.norm()<=1e-12||gradient.dot(normal)<=0)return fail("Interpolated cap fraction has a zero or reversed axial gradient.");
            minGradient=(std::min)(minGradient,gradient.norm());minAxialGradient=(std::min)(minAxialGradient,gradient.dot(normal));}
        J profile=J::array();for(const auto& p:knots)profile.push_back({p.first,p.second});
        report.update({{"applied",true},{"bottomOrigin",{bottomCenter.x(),bottomCenter.y(),bottomCenter.z()}},
            {"axis",{normal.x(),normal.y(),normal.z()}},{"profileAxis",{axis.x(),axis.y(),axis.z()}},
            {"extrusionAxis",{transverse.x(),transverse.y(),transverse.z()}},{"coordinateTolerance",tolerance},
            {"profile",profile},{"topHeightMinimum",minTop},{"topHeightMaximum",maxTop},
            {"minimum",minimum},{"maximum",maximum},{"bottomNodes",bottomCount},{"topNodes",topCount},
            {"outsideTopProjectionNodes",projectionMisses},{"extrudedExtensionUsed",projectionMisses>0},
            {"numericalProfileDomainExtensions",numericalDomainExtensions},
            {"minimumGradient",minGradient},{"minimumAxialGradient",minAxialGradient}});
        // Transactional publication: XY, validity, topology and all source
        // positions stay untouched. The caller refreshes cached gradients.
        for(size_t i=0;i<values.size();++i)tet.UVW[i].z=values[i];
        return true;
    }catch(const std::exception& exception){return fail(std::string("Cap graph recognition failed: ")+exception.what());}
}
} // namespace alice2::slicing
