#include "adaptive.hpp"
#include "material.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace kinexis {
namespace {
using Point=std::array<double,2>;
constexpr double pi=3.14159265358979323846;
void need(bool ok,const std::string& why) {if(!ok) throw std::invalid_argument(std::string("adaptive chain: ")+why);}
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
        const int expected_segment=(i==0 || leg.adaptive_part!=part)?1:legs[i-1].adaptive_segment+1;
        need(leg.adaptive_segment>=1 && leg.adaptive_segment<=100 && leg.adaptive_segment==expected_segment,
             "missing, reused or out-of-order native segment identity");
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
size_t check_adaptive_source_support(const CouponConfig& c,const std::vector<CouponTrack>& legs,
    int layer,const std::vector<CouponTrack>& preceding,int preceding_layer) {
    check_adaptive_chain(c,legs);
    need(layer==2 && preceding_layer==layer-1,"support must be from immediately preceding layer");
    for(const auto& leg:legs)
        need(planar_strip_centerline_supported(c,leg.start,leg.end,preceding),
             "preceding-layer strip support missing for native part "+std::to_string(leg.adaptive_part)+
              " segment "+std::to_string(leg.adaptive_segment));
    return legs.size();
}
size_t check_adaptive_completed_support(const CouponConfig& c,const std::vector<CouponTrack>& legs,
    const std::vector<Sample>& samples,const CouponResult& history,double radius,double margin,size_t budget) {
    check_adaptive_replay(c,legs,samples);
    need(!history.frames.empty() && history.frames.back().source.time<samples.front().time,
         "support history must end before adaptive landing");
    const auto material=check_material(c,history,radius,margin,budget);
    std::vector<CouponTrack> lower;
    for(const auto& lane:material.completed_solid_lanes) {
        need(lane.completed_time<samples.front().time,"support lane completed after adaptive landing");
        if(lane.layer==samples.front().layer-1) lower.push_back(lane.source);
    }
    return check_adaptive_source_support(c,legs,samples.front().layer,lower,samples.front().layer-1);
}
static AdaptiveContactResult adaptive_contacts(const CouponConfig& c,const std::vector<CouponTrack>& legs,
    const std::vector<Sample>& samples,const CouponResult& history,double radius,double margin,size_t budget,
    const std::vector<Sample>* landing,const std::vector<Sample>* departure) {
    check_adaptive_replay(c,legs,samples);
    const auto chain=check_adaptive_chain(c,legs);
    need(!history.frames.empty() && history.frames.back().source.time<(landing?landing->front().time:samples.front().time),
         "contact history must end before adaptive landing");
    if(landing) {
        need(std::isfinite(c.clearance_z) && c.clearance_z>samples.front().tip[2] &&
             std::isfinite(c.retract) && c.retract>=0,"invalid adaptive boundary configuration");
        auto close=[](double a,double b) {return std::abs(a-b)<=1e-9;};
        auto phase=[&](const std::vector<Sample>& points,const Sample& anchor,bool arriving) {
            need(points.size()>=2 && points.size()<=10000,"invalid adaptive boundary sample budget");
            const auto& shared=arriving?points.back():points.front();
            need(shared.time==anchor.time && shared.tip==anchor.tip && shared.extrusion==anchor.extrusion && shared.kind==anchor.kind,
                 "adaptive boundary does not share deposition endpoint");
            double retracted=0;
            for(size_t i=0;i<points.size();++i) {
                const auto& s=points[i];
                for(double n:{s.time,s.tip[0],s.tip[1],s.tip[2],s.extrusion,s.pose.lift,s.pose.pitch,s.pose.roll})
                    need(std::isfinite(n),"non-finite adaptive boundary state");
                need(s.time>=0 && (!i || s.time>points[i-1].time),"invalid adaptive boundary chronology");
                need(close(s.tip[0],anchor.tip[0]) && close(s.tip[1],anchor.tip[1]) &&
                     s.pose.lift==anchor.pose.lift && s.pose.pitch==anchor.pose.pitch && s.pose.roll==anchor.pose.roll &&
                     s.layer==anchor.layer && s.path_id==anchor.path_id && s.leg_id==anchor.leg_id &&
                     s.adaptive_part==anchor.adaptive_part && s.adaptive_segment==anchor.adaptive_segment &&
                     s.source_width==anchor.source_width && s.volume_scale==anchor.volume_scale && s.solid_role==anchor.solid_role &&
                     s.fill_id==0 && s.wall_path_id==0 && !s.adjacent && !s.closing_leg,
                     "adaptive boundary identity, position or pose changed");
                need(s.tip[2]>=anchor.tip[2]-1e-9 && s.tip[2]<=c.clearance_z+1e-9,"adaptive boundary leaves vertical clearance range");
                if(arriving) need(s.kind=="lift" && s.extrusion==anchor.extrusion &&
                                  (!i || s.tip[2]<=points[i-1].tip[2]+1e-9),"invalid adaptive landing");
                else if(i) {
                    const auto& a=points[i-1];double de=s.extrusion-a.extrusion;
                    need(s.tip[2]>=a.tip[2]-1e-9,"adaptive departure descends");
                    if(s.kind=="retract") {
                        need(close(s.tip[2],anchor.tip[2]) && close(a.tip[2],anchor.tip[2]) && de<0,
                             "adaptive retract must be stationary at endpoint");
                        retracted-=de;need(retracted<=c.retract+1e-9,"excess adaptive retraction");
                    } else need(s.kind=="lift" && de==0 && close(retracted,c.retract),"invalid adaptive lift or recovery");
                }
            }
            need(close((arriving?points.front():points.back()).tip[2],c.clearance_z),"adaptive boundary lacks clearance endpoint");
            if(!arriving) need(close(retracted,c.retract),"adaptive departure lacks configured retraction");
        };
        phase(*landing,samples.front(),true);phase(*departure,samples.back(),false);
    }
    const auto prior=check_material(c,history,radius,margin,budget);
    if(landing) {
        const auto& a=history.frames.back().source;const auto& b=landing->front();
        need(a.tip==b.tip && a.pose.lift==b.pose.lift && a.pose.pitch==b.pose.pitch && a.pose.roll==b.pose.roll &&
             a.extrusion==b.extrusion && prior.retraction_debt<=1e-9,
             "adaptive landing requires continuous staged state and recovered extrusion");
    }
    std::vector<CouponTrack> lower;
    for(const auto& lane:prior.completed_solid_lanes)
        if(lane.layer==1) lower.push_back(lane.source);
    check_adaptive_source_support(c,legs,2,lower,1);
    need(std::isfinite(c.position_tolerance) && c.position_tolerance>0 &&
         std::sqrt(2.0)*(c.bead_width/2+2*c.position_tolerance+radius+margin+c.bead_width/4)<=2*c.bead_width,
         "adaptive contact radius cannot cover configured tool/bounds");
    AdaptiveContactResult result; result.work=prior.work;
    auto spend=[&] {need(result.work<budget,"adaptive contact work budget exhausted");++result.work;};
    struct Cell {DepositedMaterialCell box; int leg;};
    std::vector<Cell> cells;
    for(const auto& cell:prior.deposited_material) cells.push_back({cell,-1});
    auto overlap=[](const auto& a,const auto& b) {
        for(int j=0;j<3;++j) if(a.maximum[j]<b.minimum[j] || b.maximum[j]<a.minimum[j]) return false;
        return true;
    };
    auto near=[&](const auto& box,Point p) {
        double x=std::max(std::abs(box.minimum[0]-p[0]),std::abs(box.maximum[0]-p[0]));
        double y=std::max(std::abs(box.minimum[1]-p[1]),std::abs(box.maximum[1]-p[1]));
        return x*x+y*y<=4*c.bead_width*c.bead_width;
    };
    auto bounds=[&](const Sample& a,const Sample& b,double xy,double below,double above) {
        DepositedMaterialCell box;
        for(int j=0;j<2;++j) {box.minimum[j]=std::min(a.tip[j],b.tip[j])-xy;box.maximum[j]=std::max(a.tip[j],b.tip[j])+xy;}
        box.minimum[2]=std::min(a.tip[2],b.tip[2])-below;
        box.maximum[2]=std::max(a.tip[2],b.tip[2])+above;box.layer=2;
        return box;
    };
    if(landing) for(size_t i=1;i<landing->size();++i) {
        spend();++result.landing_intervals;
        const auto tip=bounds((*landing)[i-1],(*landing)[i],c.position_tolerance+radius+margin,
                              c.position_tolerance+margin,c.position_tolerance+margin);
        for(const auto& old:cells) {spend();++result.candidate_pairs;
            need(!overlap(tip,old.box),"adaptive landing collides with prior material");}
    }
    for(size_t i=1;i<samples.size();++i) {
        spend();++result.intervals;
        const auto& a=samples[i-1];const auto& b=samples[i];
        const int leg=b.leg_id-1;
        need(std::hypot(b.tip[0]-a.tip[0],b.tip[1]-a.tip[1])<=c.bead_width/4+1e-9,
             "adaptive contact requires short deposition cells");
        const double error=c.position_tolerance;
        const auto tip=bounds(a,b,error+radius+margin,error+margin,error+margin);
        for(const auto& old:cells) {
            spend();++result.candidate_pairs;
            if(!overlap(tip,old.box)) continue;
            if(old.leg==leg) {++result.same_leg_pairs;continue;}
            need(old.leg>=0 && old.leg<leg,"tip clearance from unrelated prior material not established");
            unsigned char relation=chain.contacts[size_t(leg)][size_t(old.leg)];
            const auto& source=legs[size_t(old.leg)];
            double dx=source.end[0]-source.start[0],dy=source.end[1]-source.start[1];
            double t=std::clamp((((a.tip[0]+b.tip[0])/2-source.start[0])*dx+
                                ((a.tip[1]+b.tip[1])/2-source.start[1])*dy)/(dx*dx+dy*dy),0.0,1.0);
            Point projection{source.start[0]+t*dx,source.start[1]+t*dy};
            need(relation!=0 && near(tip,projection) && near(old.box,projection),
                 "adaptive contact with nonlocal or non-neighbor material not established at interval "+std::to_string(i)+
                 " leg "+std::to_string(leg+1)+" against leg "+std::to_string(old.leg+1));
            if(relation&1) ++result.local_pairs; else ++result.neighbor_pairs;
        }
        need(cells.size()<100000,"adaptive material history size exhausted");
        cells.push_back({bounds(a,b,c.bead_width/2+error,c.layer_height+error,error),leg});
    }
    if(departure) for(size_t i=1;i<departure->size();++i) {
        spend();++result.departure_intervals;
        const auto tip=bounds((*departure)[i-1],(*departure)[i],c.position_tolerance+radius+margin,
                              c.position_tolerance+margin,c.position_tolerance+margin);
        const int last=int(legs.size()-1);
        for(const auto& old:cells) {
            spend();++result.candidate_pairs;if(!overlap(tip,old.box)) continue;
            need(old.leg>=0 && old.leg<=last,"adaptive departure collides with unrelated material");
            const auto relation=chain.contacts[size_t(last)][size_t(old.leg)];
            const auto& source=legs[size_t(old.leg)];
            const auto& endpoint=legs.back().end;
            double dx=source.end[0]-source.start[0],dy=source.end[1]-source.start[1];
            double t=std::clamp(((endpoint[0]-source.start[0])*dx+(endpoint[1]-source.start[1])*dy)/(dx*dx+dy*dy),0.0,1.0);
            Point projection{source.start[0]+t*dx,source.start[1]+t*dy};
            need((old.leg==last || relation!=0) && near(tip,projection) && near(old.box,projection),
                 "adaptive departure contact is not local to endpoint");
            if(old.leg==last) ++result.same_leg_pairs;else if(relation&1) ++result.local_pairs;else ++result.neighbor_pairs;
        }
    }
    result.continuation.work=result.work;
    result.continuation.retraction_debt=departure?c.retract:0;
    result.continuation.completed=prior.completed_solid_lanes;
    for(const auto& cell:cells) result.continuation.cells.push_back(cell.box);
    if(departure) for(size_t j=0;j<legs.size();++j) if(length(legs[j])>=4*c.bead_width) {
        auto lane=legs[j];lane.join_previous=false;lane.adjacent=true;lane.adaptive_part=lane.adaptive_segment=0;
        result.continuation.completed.push_back({lane,2,0,departure->back().time,
            legs[j].adaptive_part,legs[j].adaptive_segment,samples.front().path_id,int(j+1)});
    }
    return result;
}
AdaptiveContactResult check_adaptive_contacts(const CouponConfig& c,const std::vector<CouponTrack>& legs,
    const std::vector<Sample>& samples,const CouponResult& history,double radius,double margin,size_t budget) {
    return adaptive_contacts(c,legs,samples,history,radius,margin,budget,nullptr,nullptr);
}
AdaptiveContactResult check_adaptive_sequence(const Machine& machine,const CouponConfig& c,const std::vector<CouponTrack>& legs,
    const std::vector<Sample>& landing,const std::vector<Sample>& samples,const std::vector<Sample>& departure,
    const CouponResult& history,double radius,double margin,size_t budget) {
    need(!landing.empty() && !departure.empty(),"adaptive boundary phases are missing");
    need(history.frames.size()<=100000 && landing.size()<=10000 && samples.size()<=100001 && departure.size()<=10000 &&
         history.frames.size()+landing.size()+samples.size()+departure.size()<=200000,"adaptive combined sample budget exhausted");
    auto result=adaptive_contacts(c,legs,samples,history,radius,margin,budget,&landing,&departure);
    std::vector<Sample> combined;
    for(const auto& frame:history.frames) combined.push_back(frame.source);
    combined.insert(combined.end(),landing.begin(),landing.end());
    combined.insert(combined.end(),samples.begin()+1,samples.end());
    combined.insert(combined.end(),departure.begin()+1,departure.end());
    simulate(machine,combined);
    return result;
}
size_t check_adaptive_replay(const CouponConfig& c,const std::vector<CouponTrack>& legs,
                             const std::vector<Sample>& samples) {
    check_adaptive_chain(c,legs);
    need(samples.size()>=legs.size()+1 && samples.size()<=100001,"invalid replay sample budget");
    need(std::isfinite(c.filament_diameter) && c.filament_diameter>0,"invalid replay filament diameter");
    const double area=pi*c.filament_diameter*c.filament_diameter/4;
    need(std::isfinite(area) && area>0,"invalid replay filament area");
    const double z=coupon_surface(c,2,0,0);
    need(std::isfinite(z),"invalid replay surface");
    auto at=[](const Sample& s,const Point& p) {
        return std::hypot(s.tip[0]-p[0],s.tip[1]-p[1])<=1e-9;
    };
    size_t leg=0;
    double progress=0;
    for(size_t i=0;i<samples.size();++i) {
        const auto& s=samples[i];
        for(double n:{s.time,s.tip[0],s.tip[1],s.tip[2],s.extrusion,s.pose.lift,s.pose.pitch,s.pose.roll})
            need(std::isfinite(n),"non-finite adaptive replay state");
        need(s.layer==2 && std::abs(s.tip[2]-z)<=1e-9 && s.time>=0 &&
             std::abs(s.pose.lift-c.bed_lift)<=1e-9 && s.pose.pitch==0 && s.pose.roll==0,
             "adaptive replay leaves planar middle layer");
        need(s.fill_id==0 && s.wall_path_id==0 && !s.adjacent && !s.closing_leg,
             "adaptive replay carries unrelated contact permissions");
        // Source part/segment identity is independent of the planner's path/leg.
        need(s.path_id>0 && s.path_id==samples.front().path_id && s.leg_id==int(leg+1),
             "adaptive replay path or leg identity changed");
        const auto& source=legs[leg];
        need(s.adaptive_part==source.adaptive_part && s.adaptive_segment==source.adaptive_segment &&
             s.solid_role==source.solid_role && s.source_width==source.source_width && s.volume_scale==source.volume_scale,
             "adaptive replay source identity, width or flow changed");
        if(i==0) {
            need(s.kind=="lift" && at(s,source.start),"adaptive replay lacks initial source anchor");
            continue;
        }
        const auto& a=samples[i-1];
        need(s.kind=="extrusion" && s.time>a.time,"adaptive replay is interrupted or not chronological");
        double dx=source.end[0]-source.start[0],dy=source.end[1]-source.start[1],len=length(source);
        double t=((s.tip[0]-source.start[0])*dx+(s.tip[1]-source.start[1])*dy)/(len*len);
        need(std::isfinite(t) && t>progress && t<=1+1e-12 &&
             std::abs((s.tip[0]-source.start[0])*dy-(s.tip[1]-source.start[1])*dx)<=1e-9*len,
             "adaptive replay reverses or leaves source segment");
        double dose=(s.extrusion-a.extrusion)*area;
        double expected=source.volume_scale*c.bead_width*c.layer_height*len*(t-progress);
        need(std::isfinite(dose) && dose>0 && std::abs(dose-expected)<=1e-9*std::max(1.0,expected),
             "adaptive replay dose differs from native segment");
        progress=t;
        if(at(s,source.end)) {
            if(leg+1==legs.size()) {
                need(i+1==samples.size(),"adaptive replay reacquires completed chain");
                return legs.size();
            }
            ++leg; progress=0;
        }
    }
    throw std::invalid_argument("adaptive chain: replay omitted source segments or endpoint");
}
}
