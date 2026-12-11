#include "adaptive.hpp"
#include "material.hpp"
#include "scene.hpp"
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
int checks=0;
void check(bool value,const char* why) {++checks; if(!value) throw std::runtime_error(why);}
void rejects(const std::function<void()>& run) {
    bool rejected=false;
    try {run();} catch(const std::invalid_argument&) {rejected=true;}
    check(rejected,"malformed adaptive chain accepted");
}
void rejects_for(const std::function<void()>& run,const std::string& reason) {
    try {run();} catch(const std::invalid_argument& e) {
        check(std::string(e.what()).find(reason)!=std::string::npos,"wrong adaptive rejection reason");return;
    }
    throw std::runtime_error("unsafe adaptive contact accepted");
}
}
int main() {
    using namespace kinexis;
    try {
        auto c=read_coupon(std::string(FIXTURE_DIR)+"/solid-volume-coupon.cfg");
        // Rounded coordinates recorded from native Ensuring output. The native
        // integration separately checks the original scaled coordinates/flow.
        const std::vector<std::array<double,2>> points={
            {3.91574,-1.91573},{-3.91573,-1.91573},{-3.83146,-1.66292},
            {3.83146,-1.66292},{3.83146,-1.32584},{-3.83146,-1.32584},
            {-3.83146,-.988761},{3.83146,-.988761},{3.83146,-.651682},
            {-3.83146,-.651682},{-3.83146,-.314603},{3.83146,-.314603},
            {3.83146,.022476},{-3.83146,.022476},{-3.83146,.359555},
            {3.83146,.359555},{3.83146,.696634},{-3.83146,.696634},
            {-3.83146,1.03371},{3.83146,1.03371},{3.83146,1.37079},
            {-3.83146,1.37079},{-3.83146,1.70787},{3.83146,1.70787},
            {3.85394,1.85394},{-3.85394,1.85394}};
        std::vector<CouponTrack> legs;
        for(size_t i=1;i<points.size();++i) {
            int part=i<=2?1:(i<=23?2:3);
            double width=part==2?.379999:.38292;
            legs.push_back({points[i-1],points[i],(width-(1-3.14159265358979323846/4)*c.layer_height)/c.bead_width,
                            i>1,false,false,false,false,1,width,part,int(part==1?i:part==2?i-2:i-23)});
        }
        auto result=check_adaptive_chain(c,legs);
        // Independently recorded bottom-layer strip layout, with no adaptive
        // permissions. Every connector must have full interval coverage too.
        std::vector<CouponTrack> lower;
        for(int i=0;i<23;++i) {
            double x=3.826038-i*.347826;
            CouponTrack strip{{x,-1.983145},{x,1.983148}};
            strip.adjacent=true; strip.solid_role=1; strip.source_width=.3907463550567627;
            lower.push_back(strip);
        }
        check(check_adaptive_source_support(c,legs,2,lower,1)==25,"adaptive segments lost source support");
        for(const auto& leg:legs) {
            check(planar_strip_centerline_supported(c,leg.start,leg.end,lower),"unsupported adaptive segment");
            check(planar_strip_centerline_supported(c,leg.end,leg.start,lower),"support depends on direction");
        }
        rejects([&]{check_adaptive_source_support(c,legs,2,lower,0);});
        rejects([&]{check_adaptive_source_support(c,legs,2,lower,2);});
        rejects([&]{check_adaptive_source_support(c,legs,3,lower,2);});
        rejects([&]{check_adaptive_source_support(c,legs,2,{},1);});
        auto bad_support=[&](const std::function<void(std::vector<CouponTrack>&)>& mutate) {
            auto copy=lower; mutate(copy); rejects([&]{check_adaptive_source_support(c,legs,2,copy,1);});
        };
        bad_support([](auto& x){x.erase(x.begin()+11);});
        bad_support([](auto& x){for(auto& s:x) s.solid_role=0;});
        bad_support([](auto& x){for(auto& s:x) s.adaptive_part=1;});
        bad_support([](auto& x){for(auto& s:x) s.adaptive_segment=1;});
        bad_support([](auto& x){for(auto& s:x) s.end[1]=1.8;});
        bad_support([](auto& x){for(auto& s:x) s.source_width=std::numeric_limits<double>::quiet_NaN();});
        auto uncertain=c; uncertain.position_tolerance=.02;
        rejects([&]{check_adaptive_source_support(uncertain,legs,2,lower,1);});
        // A diagonal connector can have supported endpoints while crossing a
        // gap. Checking the complete clipped parameter interval must reject it.
        CouponTrack left{{-.5,-1},{-.5,1}},right{{.5,-1},{.5,1}};
        for(auto* s:{&left,&right}) {s->adjacent=true;s->solid_role=1;s->source_width=.4;}
        check(!planar_strip_centerline_supported(c,{-.5,-.5},{.5,.5},{left,right}),"diagonal interior support gap accepted");
        check(result.legs.size()==25,"lost native segments");
        check(result.contacts.size()==25,"incomplete contact matrix");
        for(size_t i=0;i<legs.size();++i) {
            check(result.legs[i].start==legs[i].start && result.legs[i].end==legs[i].end &&
                  result.legs[i].source_width==legs[i].source_width && result.legs[i].volume_scale==legs[i].volume_scale &&
                  result.legs[i].adaptive_part==legs[i].adaptive_part &&
                  result.legs[i].adaptive_segment==legs[i].adaptive_segment,"geometry or provenance changed");
            for(size_t j=i;j<legs.size();++j) check(result.contacts[i][j]==0,"future/self contact authorized");
        }
        check((result.contacts[1][0]&1)!=0,"lost immediate connector candidate");
        check((result.contacts[2][0]&2)!=0,"lost neighboring lane candidate");
        check(result.contacts[6][0]==0,"non-neighboring lane received blanket permission");
        auto bad=[&](const std::function<void(std::vector<CouponTrack>&)>& mutate) {
            auto copy=legs; mutate(copy); rejects([&]{check_adaptive_chain(c,copy);});
        };
        bad([](auto& x){x[2].start[0]+=.001;});
        bad([](auto& x){x[0].adaptive_part=2;});
        bad([](auto& x){x[2].adaptive_part=3;});
        bad([](auto& x){x[3].adaptive_part=1;});
        bad([](auto& x){x[0].adaptive_segment=0;});
        bad([](auto& x){x[0].adaptive_segment=2;});
        bad([](auto& x){x[1].adaptive_segment=1;});
        bad([](auto& x){x[1].adaptive_segment=3;});
        bad([](auto& x){x[2].adaptive_segment=3;});
        bad([](auto& x){x[23].adaptive_segment=22;});
        bad([](auto& x){x[24].adaptive_segment=-1;});
        bad([](auto& x){x[24].adaptive_segment=101;});
        // Dropping a connector and repairing the geometry must still fail its
        // source identity check rather than silently renumbering later legs.
        bad([](auto& x){x.erase(x.begin()+3);x[2].end=x[3].start;});
        bad([](auto& x){x[3].source_width+=.001;});
        bad([](auto& x){x[3].volume_scale+=.001;});
        bad([](auto& x){x[0].source_width=.5;});
        bad([](auto& x){x[0].source_width=.2;});
        bad([](auto& x){x[0].end=x[0].start;});
        bad([](auto& x){x[0].start[0]=std::numeric_limits<double>::quiet_NaN();});
        bad([](auto& x){x[0].volume_scale=std::numeric_limits<double>::infinity();});
        bad([](auto& x){x[0].join_previous=true;});
        bad([](auto& x){x[1].join_previous=false;});
        bad([](auto& x){x[1].solid_role=3;});
        bad([](auto& x){x[1].adjacent=true;});
        bad([](auto& x){x[1].wall=true;});
        bad([](auto& x){x[1].close_loop=true;});
        bad([](auto& x){std::swap(x[0].start,x[0].end);x[1].start=x[0].end;});
        bad([](auto& x){x[3].end[1]=x[4].start[1]=x[2].start[1];});
        bad([](auto& x){x[2].end[1]+=.001;x[3].start=x[2].end;});
        bad([](auto& x){x[2].start[0]-=.3;x[1].end=x[2].start;});
        bad([](auto& x){x.resize(2);});
        bad([](auto& x){x.resize(101,x.back());});
        for(int layers:{1,2,4}) {auto copy=c;copy.layers=layers;rejects([&]{check_adaptive_chain(copy,legs);});}
        auto curved=c;curved.curvature_x=.001;rejects([&]{check_adaptive_chain(curved,legs);});
        auto invalid=c;invalid.layer_height=0;rejects([&]{check_adaptive_chain(invalid,legs);});
        // Independently interpolate each native leg with two different sample
        // densities. Width changes occur at joins without zero-length moves.
        auto replay=[&](int subdivisions) {
            std::vector<Sample> samples;
            double e=0,time=0;
            const double area=3.14159265358979323846*c.filament_diameter*c.filament_diameter/4;
            for(size_t j=0;j<legs.size();++j) {
                const auto& source=legs[j];
                double len=std::hypot(source.end[0]-source.start[0],source.end[1]-source.start[1]);
                for(int k=(j?1:0);k<=subdivisions;++k) {
                    double t=double(k)/subdivisions;
                    Sample s{}; s.time=time; s.kind=k?"extrusion":"lift";
                    s.tip={source.start[0]+t*(source.end[0]-source.start[0]),source.start[1]+t*(source.end[1]-source.start[1]),
                           c.substrate_thickness+2*c.layer_height};
                    if(k) e+=source.volume_scale*c.bead_width*c.layer_height*len/subdivisions/area;
                    s.extrusion=e; s.pose.lift=c.bed_lift; s.layer=2; s.path_id=7; s.leg_id=int(j+1);
                    s.volume_scale=source.volume_scale; s.source_width=source.source_width; s.solid_role=source.solid_role;
                    s.adaptive_part=source.adaptive_part; s.adaptive_segment=source.adaptive_segment;
                    samples.push_back(s); time+=1;
                }
            }
            return samples;
        };
        for(int subdivisions:{1,7}) check(check_adaptive_replay(c,legs,replay(subdivisions))==25,"incomplete adaptive replay");
        auto samples=replay(3);
        auto bad_replay=[&](const std::function<void(std::vector<Sample>&)>& mutate) {
            auto copy=samples; mutate(copy); rejects([&]{check_adaptive_replay(c,legs,copy);});
        };
        bad_replay([](auto& x){x[4].adaptive_part=2;});
        bad_replay([](auto& x){x[4].adaptive_segment=1;});
        bad_replay([](auto& x){x[4].leg_id=1;});
        bad_replay([](auto& x){x[4].path_id=8;});
        bad_replay([](auto& x){x[4].source_width+=.001;});
        bad_replay([](auto& x){x[4].volume_scale+=.001;});
        bad_replay([](auto& x){x[4].solid_role=2;});
        bad_replay([](auto& x){x[4].extrusion+=.001;});
        bad_replay([](auto& x){x[4].tip[0]+=.001;});
        bad_replay([](auto& x){x[4].tip=x[3].tip;});
        bad_replay([](auto& x){x[4].time=x[3].time;});
        bad_replay([](auto& x){x[4].kind="travel";});
        bad_replay([](auto& x){x[4].layer=3;});
        bad_replay([](auto& x){x[4].fill_id=1;});
        bad_replay([](auto& x){x[4].pose.pitch=.1;});
        bad_replay([](auto& x){x[4].time=std::numeric_limits<double>::infinity();});
        bad_replay([](auto& x){x.erase(x.begin()+3);}); // missing join endpoint
        bad_replay([](auto& x){x.pop_back();});
        bad_replay([](auto& x){x.push_back(x.back());});
        bad_replay([](auto& x){x.front().tip[0]+=.001;});
        // The bed transform must retain incoming-segment identity unchanged.
        auto machine=read_machine(std::string(FIXTURE_DIR)+"/virtual-bed.machine");
        auto bottom_config=c; bottom_config.layers=1;
        for(auto& lane:lower)
            lane.volume_scale=(lane.source_width-(1-3.14159265358979323846/4)*c.layer_height)/c.bead_width;
        auto history=make_coupon(machine,bottom_config,lower);
        auto material=check_material(c,history,.2,.02,c.material_work_budget);
        check(material.completed_solid_lanes.size()==23,"completed support registry lost lanes");
        for(size_t j=0;j<lower.size();++j) {
            const auto& lane=material.completed_solid_lanes[j];
            check(lane.layer==1 && lane.fill_id==int(j+1) && lane.source.start==lower[j].start &&
                  lane.source.end==lower[j].end && lane.source.source_width==lower[j].source_width &&
                  lane.source.volume_scale==lower[j].volume_scale && lane.completed_time>0,
                  "completed support registry changed source provenance");
        }
        auto supported_samples=samples;
        for(auto& s:supported_samples) s.time+=history.frames.back().source.time+1;
        check(check_adaptive_completed_support(c,legs,supported_samples,history,.2,.02,c.material_work_budget)==25,
              "completed preceding-layer support rejected");
        auto contact_samples=replay(80);
        for(auto& s:contact_samples) s.time+=history.frames.back().source.time+1;
        auto contacts=check_adaptive_contacts(c,legs,contact_samples,history,.1,.02,c.material_work_budget);
        CouponTrack top{{-3.7,0},{3.7,0},lower.front().volume_scale,false,false,false,false,true,2,lower.front().source_width};
        CouponLayers native_layers{lower,legs,{top}};
        auto generated=plan_adaptive_sequence(machine,c,native_layers,.1,.02);
        check(generated.top_source_support_checks==1 && generated.checked.local_pairs>0 && generated.checked.neighbor_pairs>0,
              "generated adaptive sequence missed validation gates");
        check(check_adaptive_replay(c,legs,generated.deposition)==25,"generated planner lost native provenance");
        auto scene=read_scene(std::string(FIXTURE_DIR)+"/coupon.scene");scene.tip_radius=.1;
        check(check_scene_geometry(machine,c,generated.combined,scene).intervals_checked==generated.combined.samples.size(),
              "generated adaptive static scene incomplete");
        auto full=plan_adaptive_sequence(machine,c,native_layers,.1,.02,true);
        check(full.top_layer_deposited && full.top_checked.tracks==1 && full.top_checked.solid_strip_support_checks==1,
              "generated top deposition gates missing");
        check(full.top_checked.work>full.checked.work && full.top_checked.work<=c.material_work_budget,
              "top replay lost shared work budget");
        size_t promoted=0;
        for(const auto& lane:full.checked.continuation.completed) if(lane.layer==2) {
            const auto& source=legs[size_t(lane.leg_id-1)];
            check(std::hypot(source.end[0]-source.start[0],source.end[1]-source.start[1])>=4*c.bead_width &&
                  lane.adaptive_part==source.adaptive_part && lane.adaptive_segment==source.adaptive_segment &&
                  lane.completed_time==full.departure.back().time && lane.source.source_width==source.source_width,
                  "connector or forged adaptive provenance promoted into support");
            ++promoted;
        }
        check(promoted==13,"completed adaptive support lane count changed");
        auto zero_retract=c;zero_retract.retract=0;
        auto zero_full=plan_adaptive_sequence(machine,zero_retract,native_layers,.1,.02,true);
        check(zero_full.top_layer_deposited && zero_full.top_checked.retraction_debt==0,
              "zero-retract three-layer sequence rejected");
        auto small_top_budget=c;small_top_budget.material_work_budget=full.top_checked.work-1;
        rejects_for([&]{check_adaptive_top(machine,small_top_budget,native_layers,full,full.top,.1,.02);},"work budget");
        check(check_scene_geometry(machine,c,full.combined,scene).intervals_checked==full.combined.samples.size(),
              "three-layer static scene incomplete");
        double top_volume=0;size_t top_cells=0;
        for(size_t i=1;i<full.top.frames.size();++i) if(full.top.frames[i].source.kind=="extrusion") {
            const auto& a=full.top.frames[i-1].source;const auto& b=full.top.frames[i].source;
            top_volume+=(b.extrusion-a.extrusion)*3.14159265358979323846*c.filament_diameter*c.filament_diameter/4;
            ++top_cells;check(b.layer==3 && b.fill_id==24 && b.solid_role==2 && b.source_width==top.source_width,
                             "top native provenance was changed");
        }
        check(top_cells>0 && std::abs(top_volume-top.volume_scale*c.bead_width*c.layer_height*7.4)<1e-9,
              "top native dose was changed");
        auto bad_top_replay=[&](const std::function<void(CouponResult&)>& mutate) {
            auto copy=full.top;mutate(copy);rejects([&]{check_adaptive_top(machine,c,native_layers,full,copy,.1,.02);});
        };
        bad_top_replay([](auto& x){x.frames.front().source.extrusion+=.01;});
        bad_top_replay([](auto& x){for(auto& f:x.frames) if(f.source.kind=="extrusion") {f.source.fill_id=1;break;}});
        bad_top_replay([](auto& x){for(auto& f:x.frames) if(f.source.kind=="extrusion") {f.source.extrusion+=.01;break;}});
        bad_top_replay([](auto& x){for(auto& f:x.frames) if(f.source.kind=="extrusion") {f.source.source_width+=.001;break;}});
        bad_top_replay([](auto& x){for(auto& f:x.frames) if(f.source.kind=="extrusion") {f.source.volume_scale+=.001;break;}});
        bad_top_replay([](auto& x){for(auto& f:x.frames) if(f.source.kind=="extrusion") {f.source.layer=2;break;}});
        bad_top_replay([](auto& x){for(auto& f:x.frames) if(f.source.kind=="extrusion") {f.source.adaptive_part=1;break;}});
        bad_top_replay([](auto& x){for(auto& f:x.frames) if(f.source.fill_id>0) f.source.solid_role=1;});
        auto forged_prior=full;forged_prior.checked.continuation.completed.clear();
        check(check_adaptive_top(machine,c,native_layers,forged_prior,full.top,.1,.02).solid_strip_support_checks==1,
              "top checker trusted mutable cached support instead of replaying predecessor");
        forged_prior=full;forged_prior.deposition[2].extrusion+=.001;
        rejects([&]{check_adaptive_top(machine,c,native_layers,forged_prior,full.top,.1,.02);});
        forged_prior=full;forged_prior.departure.clear();
        rejects([&]{check_adaptive_top(machine,c,native_layers,forged_prior,full.top,.1,.02);});
        // Bottom strips reach x=4, but the preceding adaptive lane ends do not.
        // Borrowing the older bottom layer would incorrectly accept this case.
        auto unsupported_layers=native_layers;unsupported_layers[2][0].end[0]=4;
        auto unsupported_top=full.top;
        for(auto& f:unsupported_top.frames) if(f.source.fill_id==24)
            f.source.tip[0]=-3.7+(f.source.tip[0]+3.7)/7.4*7.7;
        rejects_for([&]{check_adaptive_top(machine,c,unsupported_layers,full,unsupported_top,.1,.02);},"completed preceding-layer strip support");
        rejects([&]{check_scene(machine,c,generated.combined,scene);}); // no bypass through legacy replay
        auto collision_scene=scene;collision_scene.world_boxes.push_back({"adaptive_obstacle",{-1,-2,7.3},{1,-1.8,7.5}});
        rejects([&]{check_scene_geometry(machine,c,generated.combined,collision_scene);});
        auto bad_top=native_layers;bad_top[2][0].end[0]=4.1;
        rejects([&]{plan_adaptive_sequence(machine,c,bad_top,.1,.02);});
        auto exhausted=c;exhausted.point_budget=100;
        rejects([&]{plan_adaptive_sequence(machine,exhausted,native_layers,.1,.02);});
        rejects([&]{plan_adaptive_sequence(machine,c,native_layers,.2,.02);});
        // The existing larger virtual tip has an unresolved connector overlap.
        rejects_for([&]{check_adaptive_contacts(c,legs,contact_samples,history,.2,.02,c.material_work_budget);},"nonlocal or non-neighbor");
        check(contacts.intervals==2000 && contacts.same_leg_pairs>0 && contacts.local_pairs>0 && contacts.neighbor_pairs>0,
              "adaptive chronological contact classes not exercised");
        check(contacts.work<=c.material_work_budget && contacts.candidate_pairs>contacts.local_pairs+contacts.neighbor_pairs,
              "adaptive history candidates were skipped");
        auto stage_history=[&](CouponResult prior) {
            auto staged=prior.frames.back();staged.source.tip={legs.front().start[0],legs.front().start[1],c.clearance_z};
            staged.source.pose={c.bed_lift,0,0};staged.source.kind="transition";staged.source.time+=2;
            prior.frames.push_back(staged);prior.position_bounds.push_back(0);
            staged.source.extrusion+=c.retract;staged.source.time+=1;
            prior.frames.push_back(staged);prior.position_bounds.push_back(0);
            return prior;
        };
        auto sequence_history=stage_history(history);
        auto sequence_deposition=contact_samples;
        for(auto& s:sequence_deposition) {
            s.time+=sequence_history.frames.back().source.time+3-contact_samples.front().time;
            s.extrusion+=sequence_history.frames.back().source.extrusion;
        }
        auto high=sequence_deposition.front();high.tip[2]=c.clearance_z;high.time-=2;
        std::vector<Sample> landing{high,sequence_deposition.front()};
        auto retract=sequence_deposition.back();retract.kind="retract";retract.time+=1;retract.extrusion-=c.retract;
        auto lifted=retract;lifted.kind="lift";lifted.time+=1;lifted.tip[2]=c.clearance_z;
        std::vector<Sample> departure{sequence_deposition.back(),retract,lifted};
        auto sequence=check_adaptive_sequence(machine,c,legs,landing,sequence_deposition,departure,sequence_history,.1,.02,c.material_work_budget);
        check(sequence.landing_intervals==1 && sequence.departure_intervals==2 && sequence.intervals==2000 && sequence.work>contacts.work,
              "adaptive boundary intervals were skipped");
        auto bad_boundary=[&](const std::function<void(std::vector<Sample>&,std::vector<Sample>&)>& mutate) {
            auto a=landing,b=departure;mutate(a,b);
            rejects([&]{check_adaptive_sequence(machine,c,legs,a,sequence_deposition,b,sequence_history,.1,.02,c.material_work_budget);});
        };
        bad_boundary([](auto& a,auto&){a.clear();});
        bad_boundary([](auto&,auto& b){b.clear();});
        bad_boundary([](auto& a,auto&){a.front().tip[0]+=.001;});
        bad_boundary([](auto& a,auto&){a.front().pose.pitch=.1;});
        bad_boundary([](auto& a,auto&){a.front().extrusion+=.01;});
        bad_boundary([](auto& a,auto&){a.front().adaptive_segment=2;});
        bad_boundary([](auto& a,auto&){a.front().time=a.back().time;});
        bad_boundary([](auto& a,auto&){a.back().time+=.01;});
        bad_boundary([](auto& a,auto&){a.front().tip[2]-=1;});
        bad_boundary([](auto& a,auto&){a.front().tip[2]=std::numeric_limits<double>::quiet_NaN();});
        bad_boundary([](auto&,auto& b){b[1].tip[0]+=.001;});
        bad_boundary([](auto&,auto& b){b[1].pose.roll=.1;});
        bad_boundary([](auto&,auto& b){b[1].extrusion-=.01;});
        bad_boundary([](auto&,auto& b){b[1].tip[2]+=.01;});
        bad_boundary([](auto&,auto& b){b[2].tip[2]=b[0].tip[2]-.01;});
        bad_boundary([](auto&,auto& b){b[2].extrusion+=.01;});
        bad_boundary([](auto&,auto& b){b[2].kind="travel";});
        bad_boundary([](auto&,auto& b){b[2].tip[2]-=1;});
        bad_boundary([](auto&,auto& b){b[2].path_id+=1;});
        bad_boundary([](auto&,auto& b){b[2].time=b[1].time+.00001;});
        bad_boundary([](auto&,auto& b){b[0].extrusion+=.01;});
        rejects([&]{check_adaptive_sequence(machine,c,legs,landing,sequence_deposition,departure,sequence_history,.1,.02,sequence.work-1);});
        rejects_for([&]{check_adaptive_sequence(machine,c,legs,landing,sequence_deposition,departure,history,.1,.02,c.material_work_budget);},
                    "continuous staged state");
        auto unrecovered=sequence_history;unrecovered.frames.pop_back();unrecovered.position_bounds.pop_back();
        auto debt_landing=landing,debt_deposition=sequence_deposition,debt_departure=departure;
        for(auto* phase:{&debt_landing,&debt_deposition,&debt_departure}) for(auto& s:*phase) s.extrusion-=c.retract;
        rejects_for([&]{check_adaptive_sequence(machine,c,legs,debt_landing,debt_deposition,debt_departure,unrecovered,.1,.02,c.material_work_budget);},
                    "recovered extrusion");
        auto no_retract=c;no_retract.retract=0;
        auto direct_lift=departure.back();direct_lift.extrusion=sequence_deposition.back().extrusion;
        check(check_adaptive_sequence(machine,no_retract,legs,landing,sequence_deposition,{sequence_deposition.back(),direct_lift},
                                      sequence_history,.1,.02,c.material_work_budget).departure_intervals==1,
              "zero-retract vertical departure rejected");
        auto rate_machine=machine;rate_machine.speed[2]=1;
        rejects_for([&]{check_adaptive_sequence(rate_machine,c,legs,landing,sequence_deposition,departure,sequence_history,.1,.02,c.material_work_budget);},
                    "speed");
        auto landing_config=c;landing_config.layers=2;
        CouponTrack landing_obstacle{{-3.95,-1.91573},{3.95,-1.91573},lower.front().volume_scale,
                                     false,false,false,false,true,2,lower.front().source_width};
        auto landing_history=stage_history(make_coupon_layers(machine,landing_config,{lower,{landing_obstacle}}));
        auto later_landing=landing,later_deposition=sequence_deposition,later_departure=departure;
        for(auto* phase:{&later_landing,&later_deposition,&later_departure})
            for(auto& s:*phase) {s.time+=landing_history.frames.back().source.time;s.extrusion+=
                landing_history.frames.back().source.extrusion-sequence_history.frames.back().source.extrusion;}
        rejects_for([&]{check_adaptive_sequence(machine,c,legs,later_landing,later_deposition,later_departure,landing_history,.1,.02,c.material_work_budget);},
                    "landing collides with prior material");
        rejects([&]{check_adaptive_contacts(c,legs,supported_samples,history,.1,.02,c.material_work_budget);});
        rejects([&]{check_adaptive_contacts(c,legs,contact_samples,history,.3,.02,c.material_work_budget);});
        rejects([&]{check_adaptive_contacts(c,legs,contact_samples,history,.1,.02,contacts.work-1);});
        auto uncertain_contact=c;uncertain_contact.position_tolerance=.02;
        rejects([&]{check_adaptive_contacts(uncertain_contact,legs,contact_samples,history,.1,.02,c.material_work_budget);});
        auto two_config=c;two_config.layers=2;
        CouponTrack unrelated{{-3.8,0},{3.8,0},lower.front().volume_scale,false,false,false,false,true,2,lower.front().source_width};
        auto crossed_history=make_coupon_layers(machine,two_config,{lower,{unrelated}});
        auto crossed_samples=contact_samples;
        for(auto& s:crossed_samples) s.time+=crossed_history.frames.back().source.time;
        rejects_for([&]{check_adaptive_contacts(c,legs,crossed_samples,crossed_history,.1,.02,c.material_work_budget);},"unrelated prior material");
        // Two successive narrow rows place a non-neighbor inside the tip box.
        // A candidate for the immediately preceding row cannot exempt it.
        auto compressed=legs;
        for(auto& leg:compressed) for(auto* p:{&leg.start,&leg.end}) {
            if((*p)[1]==1.70787) (*p)[1]=1.5;
            if((*p)[1]==1.85394) (*p)[1]=1.63;
        }
        auto compressed_samples=contact_samples;
        for(auto& s:compressed_samples) {
            const auto& source=compressed[size_t(s.leg_id-1)];
            const auto& old=legs[size_t(s.leg_id-1)];
            double t=(std::abs(old.end[0]-old.start[0])>std::abs(old.end[1]-old.start[1]))?
                (s.tip[0]-old.start[0])/(old.end[0]-old.start[0]):(s.tip[1]-old.start[1])/(old.end[1]-old.start[1]);
            s.tip[0]=source.start[0]+t*(source.end[0]-source.start[0]);
            s.tip[1]=source.start[1]+t*(source.end[1]-source.start[1]);
        }
        // Recompute native dose for the changed connector lengths independently.
        double compressed_e=0;
        for(size_t i=0;i<compressed_samples.size();++i) {
            if(i) compressed_e+=compressed_samples[i].volume_scale*c.bead_width*c.layer_height*
                std::hypot(compressed_samples[i].tip[0]-compressed_samples[i-1].tip[0],
                           compressed_samples[i].tip[1]-compressed_samples[i-1].tip[1])/
                (3.14159265358979323846*c.filament_diameter*c.filament_diameter/4);
            compressed_samples[i].extrusion=compressed_e;
        }
        check(check_adaptive_replay(c,compressed,compressed_samples)==25,"non-neighbor control lost source fidelity");
        rejects_for([&]{check_adaptive_contacts(c,compressed,compressed_samples,history,.1,.02,c.material_work_budget);},"nonlocal or non-neighbor");
        rejects([&]{check_adaptive_completed_support(c,legs,samples,history,.2,.02,c.material_work_budget);});
        rejects([&]{check_adaptive_completed_support(c,legs,supported_samples,history,.2,.02,1);});
        auto missing_lower=lower; missing_lower.erase(missing_lower.begin());
        auto missing_history=make_coupon(machine,bottom_config,missing_lower);
        rejects([&]{check_adaptive_completed_support(c,legs,supported_samples,missing_history,.2,.02,c.material_work_budget);});
        auto unfinished=history;
        size_t last_begin=0;
        for(size_t i=1;i<unfinished.frames.size();++i)
            if(unfinished.frames[i].source.fill_id==23 && unfinished.frames[i].source.kind=="extrusion") {last_begin=i;break;}
        check(last_begin>0,"missing incomplete-lane fixture");
        size_t last_end=last_begin;
        while(last_end+1<unfinished.frames.size() && unfinished.frames[last_end+1].source.kind=="extrusion") ++last_end;
        // Even a full endpoint does not complete the lane until deposition is
        // explicitly left. A shorter run also fails the existing span gate.
        unfinished.frames.resize(last_end+1); unfinished.position_bounds.resize(last_end+1);
        auto unfinished_stats=check_material(c,unfinished,.2,.02,c.material_work_budget);
        check(unfinished_stats.completed_solid_lanes.size()==22,"unfinished lane qualified as support");
        rejects([&]{check_adaptive_completed_support(c,legs,supported_samples,unfinished,.2,.02,c.material_work_budget);});
        auto bad_history=history;
        for(auto& frame:bad_history.frames) if(frame.source.layer==1) frame.source.layer=2;
        rejects([&]{check_adaptive_completed_support(c,legs,supported_samples,bad_history,.2,.02,c.material_work_budget);});
        bad_history=history; bad_history.frames[last_begin].source.extrusion+=.001;
        rejects([&]{check_adaptive_completed_support(c,legs,supported_samples,bad_history,.2,.02,c.material_work_budget);});
        auto neutral=samples;
        for(auto& s:neutral) s.pose={};
        auto frames=simulate(machine,neutral);
        for(size_t i=0;i<frames.size();++i)
            check(frames[i].source.adaptive_part==neutral[i].adaptive_part &&
                  frames[i].source.adaptive_segment==neutral[i].adaptive_segment,"simulation lost adaptive identity");
        CouponResult marked; marked.frames=frames; marked.position_bounds.resize(frames.size(),0);
        rejects([&]{check_material(c,marked,.1,.00001,100000);});
        // Geometry validation alone must never enable motion production.
        auto m=read_machine(std::string(FIXTURE_DIR)+"/virtual-bed.machine");
        rejects([&]{make_coupon_layers(m,c,{legs,legs,legs});});
        auto segment_only=legs;
        for(auto& leg:segment_only) leg.adaptive_part=0;
        rejects([&]{make_coupon_layers(m,c,{segment_only,segment_only,segment_only});});
        std::cout<<checks<<" adaptive geometry checks passed\n";
        return 0;
    } catch(const std::exception& e) {std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
