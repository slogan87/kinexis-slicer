#include "adaptive.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace kinexis {
AdaptiveSequence plan_adaptive_sequence(const Machine& machine,const CouponConfig& c,
    const CouponLayers& layers,double radius,double margin,bool deposit_top) {
    auto need=[](bool ok,const char* why) {if(!ok) throw std::invalid_argument(why);};
    need(layers.size()==3 && c.layers==3,"adaptive planner requires three source layers");
    check_adaptive_chain(c,layers[1]);
    for(const auto& leg:layers[1]) for(const auto& p:{leg.start,leg.end})
        need(p[0]>=c.x_min && p[0]<=c.x_max && p[1]>=c.y_min && p[1]<=c.y_max,"adaptive source outside coupon domain");
    need(c.point_budget>0 && c.point_budget<=100000,"adaptive planner point budget outside bounded range");
    need(std::isfinite(c.print_speed) && c.print_speed>0 && std::isfinite(c.travel_speed) && c.travel_speed>0,
         "invalid adaptive planner speeds");
    AdaptiveSequence out;
    auto bottom=c;bottom.layers=1;
    out.history=make_coupon(machine,bottom,layers[0]);
    size_t points=out.history.samples.size();
    auto append=[&](std::vector<Sample>& target,Sample s,const Sample& previous,bool printing) {
        need(++points<=size_t(c.point_budget),"adaptive planner point budget exhausted");
        auto a=transform(machine,previous.pose,previous.tip),b=transform(machine,s.pose,s.tip);
        auto u=inverse(machine,previous.pose),v=inverse(machine,s.pose);
        double dt=std::hypot(b[0]-a[0],b[1]-a[1],b[2]-a[2])/(printing?c.print_speed:c.travel_speed);
        for(size_t j=0;j<3;++j) {
            dt=std::max(dt,std::abs(b[j]-a[j])/machine.speed[j]);
            dt=std::max(dt,std::abs(v[j]-u[j])/machine.actuators[j].speed);
        }
        dt=std::max(dt,std::abs(s.extrusion-previous.extrusion)/machine.extruder_speed);
        s.time=previous.time+std::max(1e-6,dt*1.01);
        target.push_back(s);
    };
    // Stage above the first native point before landing; recover the bottom
    // planner's final retraction at clearance, never while moving.
    auto staged=out.history.samples.back();staged.kind="travel";
    staged.tip={layers[1].front().start[0],layers[1].front().start[1],c.clearance_z};
    append(out.history.samples,staged,out.history.samples.back(),false);
    staged=out.history.samples.back();staged.kind="transition";staged.pose={c.bed_lift,0,0};
    append(out.history.samples,staged,out.history.samples.back(),false);
    staged=out.history.samples.back();staged.extrusion+=c.retract;
    append(out.history.samples,staged,out.history.samples.back(),false);
    out.history.frames=simulate(machine,out.history.samples);
    out.history.position_bounds.resize(out.history.samples.size(),0);
    auto metadata=[&](Sample& s,size_t leg) {
        const auto& source=layers[1][leg];
        s.layer=2;s.path_id=1;s.leg_id=int(leg+1);s.fill_id=0;s.wall_path_id=0;s.adjacent=false;s.closing_leg=false;
        s.solid_role=source.solid_role;s.source_width=source.source_width;s.volume_scale=source.volume_scale;
        s.adaptive_part=source.adaptive_part;s.adaptive_segment=source.adaptive_segment;
    };
    staged=out.history.samples.back();staged.kind="lift";metadata(staged,0);
    append(out.landing,staged,out.history.samples.back(),false);
    staged=out.landing.back();staged.tip[2]=coupon_surface(c,2,staged.tip[0],staged.tip[1]);
    append(out.landing,staged,out.landing.back(),false);
    out.deposition.push_back(out.landing.back());
    const double area=3.14159265358979323846*c.filament_diameter*c.filament_diameter/4;
    for(size_t j=0;j<layers[1].size();++j) {
        const auto& source=layers[1][j];
        const double dx=source.end[0]-source.start[0],dy=source.end[1]-source.start[1],len=std::hypot(dx,dy);
        const double divisions=std::ceil(len/(c.bead_width/8));
        need(std::isfinite(divisions) && divisions>=1 && divisions<=c.point_budget,"adaptive subdivision budget exhausted");
        const size_t count=size_t(divisions);
        for(size_t k=1;k<=count;++k) {
            Sample s=out.deposition.back();metadata(s,j);s.kind="extrusion";
            const double t=double(k)/count;
            s.tip[0]=source.start[0]+t*dx;s.tip[1]=source.start[1]+t*dy;
            s.extrusion+=source.volume_scale*c.bead_width*c.layer_height*len/count/area;
            append(out.deposition,s,out.deposition.back(),true);
        }
    }
    out.departure.push_back(out.deposition.back());
    if(c.retract>0) {
        auto s=out.departure.back();s.kind="retract";s.extrusion-=c.retract;
        append(out.departure,s,out.departure.back(),false);
    }
    auto lifted=out.departure.back();lifted.kind="lift";lifted.tip[2]=c.clearance_z;
    append(out.departure,lifted,out.departure.back(),false);
    out.checked=check_adaptive_sequence(machine,c,layers[1],out.landing,out.deposition,out.departure,out.history,
                                       radius,margin,c.material_work_budget);
    // Only long, completed raster legs qualify as top-source support. Short
    // connectors are never promoted into lower strips by dropping provenance.
    std::vector<CouponTrack> completed;
    for(auto leg:layers[1]) if(std::hypot(leg.end[0]-leg.start[0],leg.end[1]-leg.start[1])>=4*c.bead_width) {
        leg.adaptive_part=leg.adaptive_segment=0;leg.join_previous=false;leg.adjacent=true;
        completed.push_back(leg);
    }
    need(!layers[2].empty() && layers[2].size()<=100,"invalid adaptive top source budget");
    for(const auto& top:layers[2]) {
        need(top.solid_role==2 && solid_centerline_supported(c,top,completed),"top source lacks completed adaptive lane support");
        need(std::isfinite(top.volume_scale) && std::abs(top.volume_scale-
             (top.source_width-(1-3.14159265358979323846/4)*c.layer_height)/c.bead_width)<=1e-6,
             "top source width and flow disagree");
        ++out.top_source_support_checks;
    }
    out.combined.samples=out.history.samples;
    out.combined.samples.insert(out.combined.samples.end(),out.landing.begin(),out.landing.end());
    out.combined.samples.insert(out.combined.samples.end(),out.deposition.begin()+1,out.deposition.end());
    out.combined.samples.insert(out.combined.samples.end(),out.departure.begin()+1,out.departure.end());
    out.combined.frames=simulate(machine,out.combined.samples);
    out.combined.position_bounds.assign(out.combined.samples.size(),c.position_tolerance);
    out.combined.max_position_error_bound=c.position_tolerance;
    if(deposit_top) {
        auto top_config=c;top_config.layers=1;top_config.transition_layers=0;
        top_config.substrate_thickness+=2*c.layer_height;
        const auto raw=make_coupon(machine,top_config,layers[2]);
        int fill_base=0;
        for(const auto& lane:out.checked.continuation.completed) fill_base=std::max(fill_base,lane.fill_id);
        Sample s=out.combined.samples.back();s.layer=3;s.kind="lift";
        s.path_id=s.leg_id=s.fill_id=s.wall_path_id=s.adaptive_part=s.adaptive_segment=s.solid_role=0;
        s.closing_leg=s.adjacent=false;s.source_width=0;s.volume_scale=1;
        out.top.samples.push_back(s); // shared, physically identical boundary
        if(c.retract>0) {
            s.kind="transition";s.extrusion+=c.retract;
            append(out.top.samples,s,out.top.samples.back(),false);
        }
        s=out.top.samples.back();s.kind="transition";s.pose={};
        append(out.top.samples,s,out.top.samples.back(),false);
        s=out.top.samples.back();s.kind="travel";s.tip=raw.samples.front().tip;
        append(out.top.samples,s,out.top.samples.back(),false);
        const double e_origin=out.top.samples.back().extrusion;
        for(size_t i=1;i<raw.samples.size();++i) {
            auto point=raw.samples[i];point.layer=3;point.extrusion+=e_origin;
            if(point.fill_id>0) point.fill_id+=fill_base;
            append(out.top.samples,point,out.top.samples.back(),point.kind=="extrusion");
        }
        const size_t boundary=out.combined.samples.size()-1;
        out.combined.samples.insert(out.combined.samples.end(),out.top.samples.begin()+1,out.top.samples.end());
        out.combined.frames=simulate(machine,out.combined.samples);
        out.combined.position_bounds.assign(out.combined.samples.size(),c.position_tolerance);
        out.top.frames.assign(out.combined.frames.begin()+boundary,out.combined.frames.end());
        out.top.frames.front().source=out.top.samples.front();
        out.top.position_bounds.assign(out.top.samples.size(),c.position_tolerance);
        out.top.max_position_error_bound=c.position_tolerance;
        out.top.volume=raw.volume;out.top.volume_error_bound=raw.volume_error_bound;
        out.top_checked=check_adaptive_top(machine,c,layers,out,out.top,radius,margin);
        out.top_layer_deposited=true;
    }
    return out;
}
}
