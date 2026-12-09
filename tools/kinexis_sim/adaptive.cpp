#include "adaptive.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace kinexis {
namespace {
using Point=std::array<double,2>;
constexpr double pi=3.14159265358979323846;
void need(bool ok,const char* why) {if(!ok) throw std::invalid_argument(std::string("adaptive chain: ")+why);}
double length(const CouponTrack& leg) {return std::hypot(leg.end[0]-leg.start[0],leg.end[1]-leg.start[1]);}
double cross(Point a,Point b,Point c) {return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);}
double point_distance(Point p,Point a,Point b) {
    double dx=b[0]-a[0],dy=b[1]-a[1];
    double t=std::clamp(((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy),0.0,1.0);
    return std::hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy);
}
double distance(const CouponTrack& a,const CouponTrack& b) {
    double a1=cross(a.start,a.end,b.start),a2=cross(a.start,a.end,b.end);
    double b1=cross(b.start,b.end,a.start),b2=cross(b.start,b.end,a.end);
    bool boxes=true;
    for(int j=0;j<2;++j) boxes=boxes && std::max(std::min(a.start[j],a.end[j]),std::min(b.start[j],b.end[j]))<=
        std::min(std::max(a.start[j],a.end[j]),std::max(b.start[j],b.end[j]));
    if(boxes && a1*a2<=0 && b1*b2<=0) return 0;
    return std::min({point_distance(a.start,b.start,b.end),point_distance(a.end,b.start,b.end),
                     point_distance(b.start,a.start,a.end),point_distance(b.end,a.start,a.end)});
}
}
AdaptiveChain check_adaptive_chain(const CouponConfig& c,const std::vector<CouponTrack>& legs) {
    need(c.layers==3 && c.curvature_x==0 && c.curvature_y==0,"requires exactly three planar layers");
    need(std::isfinite(c.bead_width) && std::isfinite(c.layer_height) && c.layer_height>0 &&
         c.bead_width>=c.layer_height && c.bead_width<=10,"invalid width/height envelope");
    need(legs.size()>=3 && legs.size()<=100,"segment budget or incomplete chain");
    AdaptiveChain result; result.legs=legs;
    std::vector<double> prefix(legs.size()+1,0);
    std::vector<size_t> lanes;
    int part=1;
    for(size_t i=0;i<legs.size();++i) {
        const auto& leg=legs[i];
        need(leg.solid_role==1 && !leg.adjacent && !leg.wall && !leg.wall_contact && !leg.close_loop &&
             leg.join_previous==(i>0),"invalid solid/group role");
        need(leg.adaptive_part>=1 && leg.adaptive_part<=100 && (leg.adaptive_part==part || leg.adaptive_part==part+1),"invalid native part order");
        if(i==0) need(leg.adaptive_part==1,"native parts must start at one");
        for(const auto& p:{leg.start,leg.end}) for(double n:p)
            need(std::isfinite(n) && std::abs(n)<=10000,"invalid coordinate range");
        need(std::isfinite(leg.source_width) && leg.source_width>=c.layer_height &&
             leg.source_width>=0.9*c.bead_width && leg.source_width<=c.bead_width,"width outside narrow adaptive envelope");
        need(std::isfinite(leg.volume_scale) && leg.volume_scale>0 && leg.volume_scale<=1 &&
             std::abs(leg.volume_scale-(leg.source_width-(1-pi/4)*c.layer_height)/c.bead_width)<=1e-6,"native width/flow mismatch");
        double len=length(leg); need(std::isfinite(len) && len>1e-8,"zero or invalid segment");
        prefix[i+1]=prefix[i]+len;
        if(len>=4*c.bead_width) lanes.push_back(i);
        if(i>0) {
            const auto& old=legs[i-1];
            need(std::hypot(old.end[0]-leg.start[0],old.end[1]-leg.start[1])<=1e-9,"disconnected native parts");
            if(leg.adaptive_part==part)
                need(std::abs(old.source_width-leg.source_width)<=1e-9 && std::abs(old.volume_scale-leg.volume_scale)<=1e-9,"width/flow changed inside native part");
            double dot=(old.end[0]-old.start[0])*(leg.end[0]-leg.start[0])+(old.end[1]-old.start[1])*(leg.end[1]-leg.start[1]);
            need(dot/(length(old)*len)>=-0.5-1e-6,"turn exceeds 120 degrees or reverses");
        }
        part=leg.adaptive_part;
    }
    need(lanes.size()>=2 && lanes.front()==0 && lanes.back()+1==legs.size(),"chain must begin/end with raster lanes");
    const auto& first=legs.front();
    int along=std::abs(first.end[0]-first.start[0])>=std::abs(first.end[1]-first.start[1])?0:1,normal=1-along;
    std::vector<int> row_start(legs.size(),-1),row_end(legs.size(),-1);
    double progression=0;
    for(size_t row=0;row<lanes.size();++row) {
        size_t index=lanes[row]; const auto& leg=legs[index];
        need(std::abs(leg.end[normal]-leg.start[normal])<=2e-6,"raster lane is not near-axis aligned");
        need(std::abs(std::min(leg.start[along],leg.end[along])-std::min(first.start[along],first.end[along]))<=c.bead_width/2 &&
             std::abs(std::max(leg.start[along],leg.end[along])-std::max(first.start[along],first.end[along]))<=c.bead_width/2,"raster span changed too far");
        row_start[index]=row_end[index]=int(row);
        if(row==0) continue;
        size_t old_index=lanes[row-1]; const auto& old=legs[old_index];
        double offset=leg.start[normal]-old.start[normal];
        need(std::abs(offset)>=c.layer_height/2-2e-6 && std::abs(offset)<=c.bead_width+2e-6 &&
             (progression==0 || progression*offset>0),"invalid raster spacing or lane order");
        progression=offset;
        need(index>old_index+1 && prefix[index]-prefix[old_index+1]<=c.bead_width+2e-6,"connector arc exceeds width or is absent");
        double lo=std::min(old.start[normal],leg.start[normal])-2e-6,hi=std::max(old.start[normal],leg.start[normal])+2e-6;
        for(size_t j=old_index+1;j<index;++j) {
            row_start[j]=int(row-1); row_end[j]=int(row);
            for(const auto& p:{legs[j].start,legs[j].end}) need(p[normal]>=lo && p[normal]<=hi,"connector leaves adjacent lane band");
        }
    }
    result.contacts.assign(legs.size(),std::vector<unsigned char>(legs.size(),0));
    for(size_t i=0;i<legs.size();++i) for(size_t j=0;j<i;++j) {
        double separation=distance(legs[i],legs[j]);
        if(i>j+1) need(separation>1e-9,"non-adjacent centerlines intersect");
        unsigned char relation=0;
        if(prefix[i]-prefix[j+1]<=c.bead_width+2e-6) relation|=1;
        if(row_start[i]-row_end[j]==1 && separation>=c.layer_height/2-2e-6 && separation<=c.bead_width+2e-6) relation|=2;
        result.contacts[i][j]=relation;
    }
    return result;
}
}
