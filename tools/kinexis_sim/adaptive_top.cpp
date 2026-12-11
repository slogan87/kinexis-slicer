#include "adaptive.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace kinexis {
MaterialResult check_adaptive_top(const Machine& machine,const CouponConfig& c,const CouponLayers& layers,
    const AdaptiveSequence& prior,const CouponResult& top,double radius,double margin) {
    auto need=[](bool ok,const char* why) {if(!ok) throw std::invalid_argument(why);};
    need(layers.size()==3 && !layers[2].empty() && layers[2].size()<=100,"invalid adaptive top source layers");
    const auto checked=check_adaptive_sequence(machine,c,layers[1],prior.landing,prior.deposition,prior.departure,
                                              prior.history,radius,margin,c.material_work_budget);
    need(top.frames.size()>=2 && top.frames.size()==top.position_bounds.size() && top.frames.size()<=100000,
         "invalid adaptive top replay");
    const auto& staged=prior.departure.back();const auto& first=top.frames.front().source;
    need(first.time==staged.time && first.tip==staged.tip && first.extrusion==staged.extrusion &&
         first.pose.lift==staged.pose.lift && first.pose.pitch==staged.pose.pitch && first.pose.roll==staged.pose.roll,
         "adaptive top must continue the actual staged predecessor");
    int fill_base=0;
    for(const auto& lane:checked.continuation.completed) fill_base=std::max(fill_base,lane.fill_id);
    size_t next=0;int active=-1;double progress=0;
    auto at=[](const Sample& s,const std::array<double,2>& p) {return std::hypot(s.tip[0]-p[0],s.tip[1]-p[1])<=1e-9;};
    for(size_t i=1;i<top.frames.size();++i) {
        const auto& a=top.frames[i-1].source;const auto& b=top.frames[i].source;
        if(b.kind=="extrusion") {
            if(a.kind!="extrusion") {
                need(active==-1 && next<layers[2].size() && at(a,layers[2][next].start),"adaptive top source start/order changed");
                active=int(next++);progress=0;
            }
            need(active>=0,"adaptive top has no source run");
            const auto& source=layers[2][size_t(active)];
            need(source.solid_role==2 && !source.join_previous && !source.close_loop && source.adjacent &&
                 !source.wall && !source.wall_contact && source.adaptive_part==0 && source.adaptive_segment==0,
                 "invalid independent top source role");
            need(b.fill_id==fill_base+active+1 && b.path_id==0 && b.leg_id==0 && b.wall_path_id==0 && b.adjacent &&
                 b.solid_role==2 && b.source_width==source.source_width && b.volume_scale==source.volume_scale &&
                 b.adaptive_part==0 && b.adaptive_segment==0,"adaptive top source identity, width or flow changed");
            double dx=source.end[0]-source.start[0],dy=source.end[1]-source.start[1],len=std::hypot(dx,dy);
            need(std::isfinite(len) && len>=4*c.bead_width,"invalid adaptive top source length");
            double t=((b.tip[0]-source.start[0])*dx+(b.tip[1]-source.start[1])*dy)/(len*len);
            need(std::isfinite(t) && t>progress && t<=1+1e-12 &&
                 std::abs((b.tip[0]-source.start[0])*dy-(b.tip[1]-source.start[1])*dx)<=1e-9*len,
                 "adaptive top leaves or reverses its source");
            progress=t;
        } else if(a.kind=="extrusion") {
            need(active>=0 && at(a,layers[2][size_t(active)].end),"adaptive top omitted a source endpoint");
            active=-1;
        }
    }
    need(next==layers[2].size() && active==-1,"adaptive top source runs are missing or unfinished");
    // The legacy solid checker sees the actual global layer/geometry, with only
    // a constant E origin removed. No material boxes or support are fabricated.
    auto relative=top;
    for(auto& frame:relative.frames) frame.source.extrusion-=first.extrusion;
    auto result=detail::check_material_continuation(c,relative,radius,margin,c.material_work_budget,checked.continuation);
    need(result.solid_strip_support_checks==layers[2].size(),"adaptive top replay skipped preceding-layer support");
    std::vector<Sample> combined;
    for(const auto& frame:prior.history.frames) combined.push_back(frame.source);
    combined.insert(combined.end(),prior.landing.begin(),prior.landing.end());
    combined.insert(combined.end(),prior.deposition.begin()+1,prior.deposition.end());
    combined.insert(combined.end(),prior.departure.begin()+1,prior.departure.end());
    for(size_t i=1;i<top.frames.size();++i) combined.push_back(top.frames[i].source);
    need(combined.size()<=200000,"adaptive top combined sample budget exhausted");
    simulate(machine,combined);
    return result;
}
}
