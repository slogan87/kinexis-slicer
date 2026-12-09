#include "material.hpp"
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>

namespace {
int checks=0;
void check(bool ok,const char* label) {++checks; if(!ok) throw std::runtime_error(label);}
void reject(const std::function<void()>& fn,const std::string& message) {
    try {fn();} catch(const std::invalid_argument& e) {
        check(std::string(e.what()).find(message)!=std::string::npos,"wrong rejection reason"); return;
    }
    throw std::runtime_error("unsafe or unsupported material motion was accepted");
}
}
int main() {
    using namespace kinexis;
    try {
        const std::string fixtures=FIXTURE_DIR;
        auto machine=read_machine(fixtures+"/virtual-bed.machine");
        auto c=read_coupon(fixtures+"/supported-coupon.cfg");
        auto actual=make_coupon(machine,c);
        auto stats=check_material(c,actual,0.2,0.02);
        check(stats.tracks==10,"default coupon track count");
        check(stats.deposited_cells==2560,"default coupon material cell count");
        check(stats.intervals_checked==actual.frames.size(),"not every interval checked");
        check(stats.permitted_contact_pairs>0,"intended fresh contact not exercised");
        reject([&]{check_material(c,actual,0.2,0.02,1);},"work budget");
        auto transition=read_coupon(fixtures+"/transition-coupon.cfg");
        auto solid_config=read_coupon(fixtures+"/solid-coupon.cfg");
        const double solid_scale=(0.38-(1-3.14159265358979323846/4)*solid_config.layer_height)/solid_config.bead_width;
        std::vector<CouponTrack> solid_tracks;
        for(double x:{-0.51,-0.17,0.17,0.51})
            solid_tracks.push_back({{x,-1.2},{x,1.2},solid_scale,false,false,false,false,true,2,0.38});
        auto solid_motion=make_coupon(machine,solid_config,solid_tracks);
        auto solid_stats=check_material(solid_config,solid_motion,0.2,0.02,solid_config.material_work_budget);
        check(solid_stats.tracks==4 && solid_stats.permitted_adjacent_pairs>0,"solid adjusted pitch not exercised");
        auto solid_bad=solid_tracks; solid_bad[0].source_width=0.41;
        reject([&]{make_coupon(machine,solid_config,solid_bad);},"solid source requires");
        solid_bad=solid_tracks; solid_bad[0].source_width=0;
        reject([&]{make_coupon(machine,solid_config,solid_bad);},"solid source requires");
        solid_bad=solid_tracks; solid_bad[0].solid_role=4;
        reject([&]{make_coupon(machine,solid_config,solid_bad);},"invalid solid source metadata");
        auto unsupported_solid=solid_config; unsupported_solid.layers=4;
        reject([&]{make_coupon(machine,unsupported_solid,solid_tracks);},"solid source requires");
        unsupported_solid=solid_config; unsupported_solid.curvature_x=0.005;
        reject([&]{make_coupon(machine,unsupported_solid,solid_tracks);},"solid source requires");
        solid_bad=solid_tracks; for(auto& leg:solid_bad) leg.volume_scale=1;
        auto wrong_solid_flow=make_coupon(machine,solid_config,solid_bad);
        reject([&]{check_material(solid_config,wrong_solid_flow,0.2,0.02,solid_config.material_work_budget);},"solid native width and flow disagree");
        auto missing_solid=solid_motion;
        for(auto& frame:missing_solid.frames) {frame.source.solid_role=0; frame.source.source_width=0;}
        reject([&]{check_material(solid_config,missing_solid,0.2,0.02,solid_config.material_work_budget);},"adjacent raster spacing");
        auto changed_solid=solid_motion;
        bool solid_entered=false;
        for(auto& frame:changed_solid.frames) if(frame.source.fill_id==1 && frame.source.kind=="extrusion") {
            if(solid_entered) {frame.source.solid_role=1; break;} solid_entered=true;
        }
        reject([&]{check_material(solid_config,changed_solid,0.2,0.02,solid_config.material_work_budget);},"infill identity changed");
        reject([&]{check_material(solid_config,solid_motion,0.3,0.02,solid_config.material_work_budget);},"contact radius");
        auto stack_config=solid_config; stack_config.layers=2;
        CouponLayers stack(2);
        for(int j=0;j<11;++j) stack[0].push_back({{-1.69+0.338*j,-1.2},{-1.69+0.338*j,1.2},solid_scale,
                                                false,false,false,false,true,1,0.38});
        for(int j=0;j<6;++j) stack[1].push_back({{-1.8,-0.845+0.338*j},{1.8,-0.845+0.338*j},solid_scale,
                                               false,false,false,false,true,2,0.38});
        check(solid_centerline_supported(stack_config,stack[1][0],stack[0]),"crossed solid strip union rejected");
        auto overflow_upper=stack[1][0]; overflow_upper.start[0]=-1e308; overflow_upper.end[0]=1e308;
        check(!solid_centerline_supported(stack_config,overflow_upper,stack[0]),"solid support coordinate overflow accepted");
        auto stack_motion=make_coupon_layers(machine,stack_config,stack);
        auto stack_stats=check_material(stack_config,stack_motion,0.2,0.02,stack_config.material_work_budget);
        check(stack_stats.tracks==17 && stack_stats.solid_strip_support_checks==6,
              "two-layer crossed solid replay rejected");
        auto missing_strip=stack; missing_strip[0].erase(missing_strip[0].begin()+5);
        reject([&]{make_coupon_layers(machine,stack_config,missing_strip);},"strip support");
        auto high_error=stack_config; high_error.position_tolerance=0.015;
        reject([&]{make_coupon_layers(machine,high_error,stack);},"strip support");
        auto overhang=stack; overhang[1][0].end[0]=2;
        reject([&]{make_coupon_layers(machine,stack_config,overhang);},"strip support");
        auto sparse_support=stack;
        for(auto& leg:sparse_support[0]) {leg.solid_role=0; leg.source_width=0;}
        reject([&]{make_coupon_layers(machine,stack_config,sparse_support);},"strip support");
        auto aligned_stack=stack; aligned_stack[1]=aligned_stack[0];
        for(auto& leg:aligned_stack[1]) {leg.start[1]=-1.15; leg.end[1]=1.15; leg.solid_role=2;}
        auto aligned_stack_motion=make_coupon_layers(machine,stack_config,aligned_stack);
        check(check_material(stack_config,aligned_stack_motion,0.2,0.02,stack_config.material_work_budget).tracks==22,
              "nested aligned solid support rejected");
        auto unsupported_replay=stack_motion;
        for(auto& frame:unsupported_replay.frames) if(frame.source.layer==2) frame.source.tip[0]+=0.15;
        reject([&]{check_material(stack_config,unsupported_replay,0.2,0.02,stack_config.material_work_budget);},"solid replay lacks completed");
        auto dropped_roles=stack;
        for(auto& leg:dropped_roles[1]) {leg.solid_role=0; leg.source_width=0;}
        reject([&]{make_coupon_layers(machine,stack_config,dropped_roles);},"explicit solid upper roles");
        auto dropped_replay=stack_motion;
        for(auto& frame:dropped_replay.frames) if(frame.source.layer==2) {frame.source.solid_role=0; frame.source.source_width=0;}
        reject([&]{check_material(stack_config,dropped_replay,0.2,0.02,stack_config.material_work_budget);},"cannot drop upper role metadata");
        unsupported_replay=stack_motion;
        for(auto& frame:unsupported_replay.frames) if(frame.source.layer==1) frame.source.layer=2;
        reject([&]{check_material(stack_config,unsupported_replay,0.2,0.02,stack_config.material_work_budget);},"solid replay lacks completed");
        auto grid_stack=stack; grid_stack[1][0].end[1]+=1e-6;
        auto grid_motion=make_coupon_layers(machine,stack_config,grid_stack);
        check(check_material(stack_config,grid_motion,0.2,0.02,stack_config.material_work_budget).tracks==17,
              "native solid grid-angle allowance rejected");
        auto volume_config=stack_config; volume_config.layers=3;
        auto volume=stack; volume.push_back(stack[0]);
        for(auto& leg:volume[1]) leg.solid_role=3;
        for(auto& leg:volume[2]) {leg.start[1]=-0.95; leg.end[1]=0.95; leg.solid_role=2;}
        auto volume_motion=make_coupon_layers(machine,volume_config,volume);
        auto volume_stats=check_material(volume_config,volume_motion,0.2,0.02,volume_config.material_work_budget);
        check(volume_stats.tracks==28 && volume_stats.solid_strip_support_checks==17,"three-layer internal-density replay rejected");
        auto wrong_internal=volume; wrong_internal[0][0].solid_role=3;
        reject([&]{make_coupon_layers(machine,volume_config,wrong_internal);},"middle of three layers");
        auto wrong_internal_replay=volume_motion;
        for(auto& frame:wrong_internal_replay.frames) if(frame.source.layer==1 && frame.source.fill_id>0) frame.source.solid_role=3;
        reject([&]{check_material(volume_config,wrong_internal_replay,0.2,0.02,volume_config.material_work_budget);},"middle of three layers");
        auto missing_middle=volume; missing_middle[1].erase(missing_middle[1].begin()+3);
        reject([&]{make_coupon_layers(machine,volume_config,missing_middle);},"strip support");
        auto skipped_middle=volume[2][0]; skipped_middle.start[1]+=0.2; skipped_middle.end[1]+=0.2;
        check(solid_centerline_supported(volume_config,skipped_middle,volume[0]),"older layer control does not cover target");
        check(!solid_centerline_supported(volume_config,skipped_middle,volume[1]),"middle layer control unexpectedly covers target");
        auto skipped_middle_replay=volume_motion;
        for(auto& frame:skipped_middle_replay.frames) if(frame.source.layer==3) frame.source.tip[1]+=0.2;
        reject([&]{check_material(volume_config,skipped_middle_replay,0.2,0.02,volume_config.material_work_budget);},"solid replay lacks completed");
        auto connected_volume=volume; connected_volume[1][1].join_previous=true;
        reject([&]{make_coupon_layers(machine,volume_config,connected_volume);},"solid source requires");
        std::vector<CouponTrack> raster;
        for(double x:{-0.6,-0.2,0.2,0.6}) raster.push_back({{x,-1.5},{x,1.5},1,false,false,false,false,true});
        auto raster_motion=make_coupon(machine,transition,raster);
        auto raster_stats=check_material(transition,raster_motion,0.2,0.02,transition.material_work_budget);
        check(raster_stats.tracks==96 && raster_stats.permitted_adjacent_pairs>0,"adjacent lane contact not exercised");
        auto raster_bad=raster_motion;
        for(auto& frame:raster_bad.frames) {frame.source.fill_id=0; frame.source.adjacent=false;}
        reject([&]{check_material(transition,raster_bad,0.2,0.02,transition.material_work_budget);},"prior material");
        for(double pitch:{0.2,0.5}) {
            auto bad=raster;
            for(size_t j=0;j<bad.size();++j) bad[j].start[0]=bad[j].end[0]=-0.6+j*pitch;
            auto bad_motion=make_coupon(machine,transition,bad);
            reject([&]{check_material(transition,bad_motion,0.2,0.02,transition.material_work_budget);},"adjacent raster spacing");
        }
        auto bad_raster=raster; bad_raster[1].end[1]=1.4;
        auto bad_raster_motion=make_coupon(machine,transition,bad_raster);
        reject([&]{check_material(transition,bad_raster_motion,0.2,0.02,transition.material_work_budget);},"adjacent raster spacing");
        bad_raster=raster; bad_raster[2]=bad_raster[0];
        bad_raster_motion=make_coupon(machine,transition,bad_raster);
        reject([&]{check_material(transition,bad_raster_motion,0.2,0.02,transition.material_work_budget);},"adjacent raster spacing");
        bad_raster=raster; bad_raster[1].start={-1.5,-0.2}; bad_raster[1].end={1.5,-0.2};
        bad_raster_motion=make_coupon(machine,transition,bad_raster);
        reject([&]{check_material(transition,bad_raster_motion,0.2,0.02,transition.material_work_budget);},"adjacent raster spacing");
        raster_bad=raster_motion;
        for(auto& frame:raster_bad.frames) if(frame.source.fill_id==2 && frame.source.kind=="extrusion") frame.source.volume_scale=0.8;
        reject([&]{check_material(transition,raster_bad,0.2,0.02,transition.material_work_budget);},"adjacent raster spacing");
        auto reversed_raster=raster;
        std::swap(reversed_raster[1].start,reversed_raster[1].end);
        auto reversed_motion=make_coupon(machine,transition,reversed_raster);
        check(check_material(transition,reversed_motion,0.2,0.02,transition.material_work_budget).permitted_adjacent_pairs>0,
              "alternating parallel lane direction rejected");
        auto unrelated_raster=raster;
        unrelated_raster.insert(unrelated_raster.begin(),CouponTrack{{0,0},{2,0}});
        auto unrelated_motion=make_coupon(machine,transition,unrelated_raster);
        reject([&]{check_material(transition,unrelated_motion,0.2,0.02,transition.material_work_budget);},"prior material");
        unrelated_raster=raster;
        unrelated_raster.insert(unrelated_raster.begin()+1,CouponTrack{{-3,-3},{-1,-3}});
        unrelated_motion=make_coupon(machine,transition,unrelated_raster);
        reject([&]{check_material(transition,unrelated_motion,0.2,0.02,transition.material_work_budget);},"adjacent raster spacing");
        std::vector<CouponTrack> rectangle={{{-8,-3},{8,-3},1,false,false},{{8,-3},{8,3},1,true,false},
                                             {{8,3},{-8,3},1,true,false},{{-8,3},{-8,-3},1,true,true}};
        auto perimeter=make_coupon(machine,transition,rectangle);
        std::vector<CouponTrack> dense_wall={{{-2,-1.5},{2,-1.5},1,false,false,true},
            {{2,-1.5},{2,1.5},1,true,false,true},{{2,1.5},{-2,1.5},1,true,false,true},
            {{-2,1.5},{-2,-1.5},1,true,true,true}};
        for(int j=0;j<9;++j) dense_wall.push_back({{-1.6+0.4*j,-1.2},{-1.6+0.4*j,1.2},1,false,false,false,true,true});
        auto dense_wall_motion=make_coupon(machine,transition,dense_wall);
        auto dense_wall_stats=check_material(transition,dense_wall_motion,0.2,0.02,transition.material_work_budget);
        check(dense_wall_stats.tracks==312 && dense_wall_stats.permitted_adjacent_pairs>0 &&
              dense_wall_stats.permitted_wall_side_pairs>0,"combined dense/wall contact not exercised");
        auto dense_wall_bad=dense_wall_motion;
        for(auto& frame:dense_wall_bad.frames) frame.source.adjacent=false;
        reject([&]{check_material(transition,dense_wall_bad,0.2,0.02,transition.material_work_budget);},"unique perpendicular wall contact");
        dense_wall_bad=dense_wall_motion;
        for(auto& frame:dense_wall_bad.frames) if(frame.source.fill_id==1) frame.source.wall_path_id=99999;
        reject([&]{check_material(transition,dense_wall_bad,0.2,0.02,transition.material_work_budget);},"completed same-layer wall");
        auto too_close=dense_wall; too_close[4].start[0]=too_close[4].end[0]=-1.9;
        auto too_close_motion=make_coupon(machine,transition,too_close);
        reject([&]{check_material(transition,too_close_motion,0.2,0.02,transition.material_work_budget);},"unique perpendicular wall contact");
        too_close=dense_wall; too_close[4].start[0]=too_close[4].end[0]=-1.75;
        too_close_motion=make_coupon(machine,transition,too_close);
        reject([&]{check_material(transition,too_close_motion,0.2,0.02,transition.material_work_budget);},"unique perpendicular wall contact");
        dense_wall_bad=dense_wall_motion;
        for(auto& frame:dense_wall_bad.frames) if(frame.source.kind=="extrusion" && frame.source.wall_path_id==frame.source.path_id && frame.source.path_id>0) {
            frame.source.adjacent=true; break;
        }
        reject([&]{check_material(transition,dense_wall_bad,0.2,0.02,transition.material_work_budget);},"unbound adjacent contact marker");
        auto perimeter_stats=check_material(transition,perimeter,0.2,0.02,transition.material_work_budget);
        check(perimeter_stats.tracks==96,"perimeter legs lost");
        check(perimeter_stats.permitted_corner_pairs>0 && perimeter_stats.permitted_seam_pairs>0,"joint contact gates not exercised");
        auto mixed=rectangle;
        for(auto& leg:mixed) leg.wall=true;
        for(double x:{-4.0,0.0,4.0}) mixed.push_back({{x,-2.7},{x,2.7},1,false,false,false,true});
        auto mixed_motion=make_coupon(machine,transition,mixed);
        auto mixed_stats=check_material(transition,mixed_motion,0.2,0.02,transition.material_work_budget);
        check(mixed_stats.tracks==168 && mixed_stats.permitted_wall_pairs>0,"bounded wall endpoint contact not exercised");
        auto mixed_bad=mixed_motion;
        for(auto& frame:mixed_bad.frames) if(frame.source.fill_id>0) {frame.source.fill_id=0; frame.source.wall_path_id=0;}
        reject([&]{check_material(transition,mixed_bad,0.2,0.02,transition.material_work_budget);},"prior material");
        mixed_bad=mixed_motion;
        for(auto& frame:mixed_bad.frames) if(frame.source.fill_id==1) frame.source.wall_path_id=99999;
        reject([&]{check_material(transition,mixed_bad,0.2,0.02,transition.material_work_budget);},"completed same-layer wall");
        mixed_bad=mixed_motion;
        for(auto& frame:mixed_bad.frames) if(frame.source.fill_id==1) frame.source.layer=2;
        reject([&]{check_material(transition,mixed_bad,0.2,0.02,transition.material_work_budget);},"completed same-layer wall");
        mixed_bad=mixed_motion;
        for(auto& frame:mixed_bad.frames) if(frame.source.fill_id==1 && frame.source.kind=="lift") {frame.source.tip[0]+=0.01; break;}
        reject([&]{check_material(transition,mixed_bad,0.2,0.02,transition.material_work_budget);},"invalid wall-contact landing");
        mixed_bad=mixed_motion;
        bool passed_second_fill=false;
        for(auto& frame:mixed_bad.frames) {
            passed_second_fill=passed_second_fill || frame.source.fill_id==2;
            if(passed_second_fill && frame.source.fill_id==0) {
                frame.source.fill_id=1; frame.source.wall_path_id=1; frame.source.layer=1; break;
            }
        }
        reject([&]{check_material(transition,mixed_bad,0.2,0.02,transition.material_work_budget);},"cannot be reacquired");
        mixed_bad=mixed_motion;
        bool entered_fill=false;
        for(auto& frame:mixed_bad.frames) if(frame.source.fill_id==1 && frame.source.kind=="extrusion") {
            if(entered_fill) {frame.source.fill_id=0; frame.source.wall_path_id=0; break;}
            entered_fill=true;
        }
        reject([&]{check_material(transition,mixed_bad,0.2,0.02,transition.material_work_budget);},"infill identity changed");
        auto open_wall=mixed; open_wall[3].close_loop=false;
        reject([&]{make_coupon(machine,transition,open_wall);},"one rectangular wall");
        auto early_fill=mixed; early_fill[0].wall=false;
        reject([&]{make_coupon(machine,transition,early_fill);},"inconsistent wall role");
        auto crossed_mixed=mixed;
        crossed_mixed.push_back({{-7.7,0},{7.7,0},1,false,false,false,true});
        auto crossed_mixed_motion=make_coupon(machine,transition,crossed_mixed);
        reject([&]{check_material(transition,crossed_mixed_motion,0.2,0.02,transition.material_work_budget);},"prior material");
        for(double y:{-3.1,-2.95}) {
            auto invalid_mixed=mixed; invalid_mixed[4].start[1]=y;
            auto invalid_motion=make_coupon(machine,transition,invalid_mixed);
            reject([&]{check_material(transition,invalid_motion,0.2,0.02,transition.material_work_budget);},
                   y<-3?"outside wall":"unique perpendicular wall contact");
        }
        auto corner_fill=mixed; corner_fill[4].start[0]=corner_fill[4].end[0]=7.7;
        auto corner_fill_motion=make_coupon(machine,transition,corner_fill);
        reject([&]{check_material(transition,corner_fill_motion,0.2,0.02,transition.material_work_budget);},"unique perpendicular wall contact");
        auto bad_identity=perimeter;
        for(auto& frame:bad_identity.frames) if(frame.source.path_id==1 && frame.source.leg_id==2) {
            frame.source.leg_id=3; break;
        }
        reject([&]{check_material(transition,bad_identity,0.2,0.02,transition.material_work_budget);},"consecutive right-angle");
        bad_identity=perimeter;
        for(auto& frame:bad_identity.frames) if(frame.source.path_id==2) frame.source.path_id=1;
        reject([&]{check_material(transition,bad_identity,0.2,0.02,transition.material_work_budget);},"joined path start");
        bad_identity=perimeter;
        for(auto& frame:bad_identity.frames) if(frame.source.path_id==1 && frame.source.leg_id==1) {
            frame.source.closing_leg=true; break;
        }
        reject([&]{check_material(transition,bad_identity,0.2,0.02,transition.material_work_budget);},"joined path start");
        reject([&]{check_material(transition,perimeter,0.5,0.02,transition.material_work_budget);},"contact radius");
        auto no_seam=perimeter;
        for(auto& frame:no_seam.frames) frame.source.closing_leg=false;
        reject([&]{check_material(transition,no_seam,0.2,0.02,transition.material_work_budget);},"prior material");
        auto bad_rectangle=rectangle; bad_rectangle[0].start[0]=7.5;
        reject([&]{make_coupon(machine,transition,bad_rectangle);},"leg is too short");
        bad_rectangle=rectangle; bad_rectangle[1].start[1]+=0.01;
        reject([&]{make_coupon(machine,transition,bad_rectangle);},"contiguous right-angle");
        auto quantum=CouponLayers(size_t(transition.layers),rectangle);
        for(auto& leg:quantum[1]) {leg.start[1]+=1e-6; leg.end[1]+=1e-6;}
        check(!make_coupon_layers(machine,transition,quantum).frames.empty(),"native source-grid allowance rejected");
        quantum=CouponLayers(size_t(transition.layers),rectangle);
        for(auto& leg:quantum[1]) {leg.start[1]+=3e-6; leg.end[1]+=3e-6;}
        reject([&]{make_coupon_layers(machine,transition,quantum);},"centerline support");
        std::vector<CouponTrack> crossing={{{-8,-3},{8,-3},1,false,false},{{8,-3},{8,3},1,true,false},
            {{8,3},{-4,3},1,true,false},{{-4,3},{-4,-4},1,true,false},{{-4,-4},{4,-4},1,true,false},
            {{4,-4},{4,2},1,true,false}};
        auto crossing_motion=make_coupon(machine,transition,crossing);
        reject([&]{check_material(transition,crossing_motion,0.2,0.02,transition.material_work_budget);},"prior material");
        auto changed=make_coupon(machine,transition);
        size_t first=0;
        while(changed.frames.at(first).source.kind!="extrusion") ++first;
        changed.frames[first].source.layer=0;
        reject([&]{check_material(transition,changed,0.2,0.02,transition.material_work_budget);},"explicit layer metadata");
        changed.frames[first].source.layer=2;
        reject([&]{check_material(transition,changed,0.2,0.02,transition.material_work_budget);},"configured curved layer");
        std::vector<CouponTrack> source={{{-8,-3},{8,-3}},{{8,3},{-8,3}}};
        auto imported=make_coupon(machine,transition,source);
        auto imported_stats=check_material(transition,imported,0.2,0.02,transition.material_work_budget);
        check(imported_stats.tracks==48,"imported paths not repeated over all layers");
        CouponLayers nested(size_t(transition.layers),source);
        for(size_t k=0;k<nested.size();++k) for(auto& t:nested[k]) {
            t.start[0]*=1-0.005*k; t.end[0]*=1-0.005*k;
        }
        auto nested_motion=make_coupon_layers(machine,transition,nested);
        check(check_material(transition,nested_motion,0.2,0.02,transition.material_work_budget).tracks==48,
              "nested per-layer source paths rejected");
        auto fewer=nested; fewer.back().pop_back();
        check(check_material(transition,make_coupon_layers(machine,transition,fewer),0.2,0.02,
                             transition.material_work_budget).tracks==47,"layer path count change was lost");
        auto unsupported=nested; unsupported[1][0].start[1]+=0.1; unsupported[1][0].end[1]+=0.1;
        reject([&]{make_coupon_layers(machine,transition,unsupported);},"centerline support");
        unsupported=nested; unsupported[1][0].start[0]=-9;
        reject([&]{make_coupon_layers(machine,transition,unsupported);},"centerline support");
        unsupported=nested; unsupported.pop_back();
        reject([&]{make_coupon_layers(machine,transition,unsupported);},"source layer count");
        auto scaled=source; for(auto& track:scaled) track.volume_scale=0.8;
        auto scaled_motion=make_coupon(machine,transition,scaled);
        check(check_material(transition,scaled_motion,0.2,0.02,transition.material_work_budget).tracks==48,
              "source flow scale rejected");
        check(std::abs(scaled_motion.volume-0.8*imported.volume)<=
              scaled_motion.volume_error_bound+0.8*imported.volume_error_bound,"source flow scale not applied to dose");
        auto invalid_scale=source; invalid_scale[0].volume_scale=0;
        reject([&]{make_coupon(machine,transition,invalid_scale);},"source flow scale");
        invalid_scale[0].volume_scale=2;
        reject([&]{make_coupon(machine,transition,invalid_scale);},"source flow scale");
        size_t scaled_first=0;
        while(scaled_motion.frames.at(scaled_first).source.kind!="extrusion") ++scaled_first;
        scaled_motion.frames[scaled_first].source.volume_scale=0;
        reject([&]{check_material(transition,scaled_motion,0.2,0.02,transition.material_work_budget);},"source flow scale");
        scaled_motion.frames[scaled_first].source.volume_scale=0.9;
        reject([&]{check_material(transition,scaled_motion,0.2,0.02,transition.material_work_budget);},"E disagrees");
        scaled_motion.frames[scaled_first].source.volume_scale=0.8;
        for(size_t i=scaled_first+1;i<scaled_motion.frames.size();++i)
            if(scaled_motion.frames[i].source.kind=="extrusion" && scaled_motion.frames[i-1].source.kind=="extrusion") {
                scaled_motion.frames[i].source.volume_scale=0.7;
                reject([&]{check_material(transition,scaled_motion,0.2,0.02,transition.material_work_budget);},"source flow change");
                break;
            }
        std::vector<CouponTrack> diagonal={{{-8,-3},{-4,-2}},{{4,3},{8,2}}};
        auto diagonal_motion=make_coupon(machine,transition,diagonal);
        check(check_material(transition,diagonal_motion,0.2,0.02,transition.material_work_budget).tracks==48,
              "diagonal source paths rejected");
        diagonal={{{-8,-3},{8,1}},{{8,3},{-8,-1}}};
        auto unresolved=make_coupon(machine,transition,diagonal);
        reject([&]{check_material(transition,unresolved,0.2,0.02,transition.material_work_budget);},"prior material");
        reject([&]{make_coupon(machine,transition,{});},"source track count");
        auto invalid=source; invalid[0].end=invalid[0].start;
        reject([&]{make_coupon(machine,transition,invalid);},"zero-length source track");
        invalid=source; invalid[0].start[0]=transition.x_min-1;
        reject([&]{make_coupon(machine,transition,invalid);},"outside coupon domain");
        invalid=source; invalid[1]=invalid[0];
        auto duplicate=make_coupon(machine,transition,invalid);
        reject([&]{check_material(transition,duplicate,0.2,0.02,transition.material_work_budget);},"prior material");
        c.curvature_x=c.curvature_y=0; c.bed_lift=0;
        double e_per_mm=c.bead_width*c.layer_height/(3.14159265358979323846*c.filament_diameter*c.filament_diameter/4);
        std::vector<Sample> path;
        auto add=[&](const std::string& kind,Vec3 point,double e,Pose pose=Pose{}) {
            path.push_back({10.0*path.size(),kind,point,e,pose});
        };
        auto motion=[&] {
            CouponResult result; result.samples=path; result.frames=simulate(machine,path);
            result.position_bounds.assign(path.size(),0);
            return result;
        };
        auto run=[&] {return check_material(c,motion(),0.2,0.02);};
        // Contiguous monotone deposition, stationary retraction and vertical departure.
        add("travel",{-2,0,2.2},0);
        add("extrusion",{0,0,2.2},2*e_per_mm);
        add("extrusion",{2,0,2.2},4*e_per_mm);
        add("retract",{2,0,2.2},4*e_per_mm-0.8);
        add("lift",{2,0,4},4*e_per_mm-0.8);
        add("travel",{0,2,4},4*e_per_mm-0.8);
        stats=run(); check(stats.tracks==1 && stats.deposited_cells==2,"valid fresh-track chronology");
        path.resize(4);
        add("travel",{1,0,2.2},4*e_per_mm-0.8);
        reject(run,"prior material"); // retraction does not erase the previous bead
        path.resize(3);
        add("transition",{2,0,2.2},4*e_per_mm,{0,1,0});
        auto tilted=motion(); tilted.position_bounds.back()=0.01;
        reject([&]{check_material(c,tilted,0.2,0.02);},"prior material");
        path.resize(2);
        add("extrusion",{-1,0,2.2},3*e_per_mm);
        reject(run,"reversal/turn");
        path.resize(2);
        add("extrusion",{0,1,2.2},3*e_per_mm);
        reject(run,"reversal/turn");
        // Same geometric crossing before the track exists passes; after deposition fails.
        path.clear();
        add("travel",{0,-2,2.1},0);
        add("travel",{0,2,2.1},0);
        add("lift",{0,2,4},0);
        add("travel",{-2,0,4},0);
        add("lift",{-2,0,2.2},0);
        add("extrusion",{2,0,2.2},4*e_per_mm);
        add("retract",{2,0,2.2},4*e_per_mm-0.8);
        add("lift",{2,0,4},4*e_per_mm-0.8);
        add("travel",{0,-2,4},4*e_per_mm-0.8);
        add("lift",{0,-2,2.1},4*e_per_mm-0.8);
        stats=run(); check(stats.tracks==1,"future track affected earlier empty-space travel");
        add("travel",{0,2,2.1},4*e_per_mm-0.8);
        reject(run,"prior material"); // both endpoints clear; interior crosses the bead
        // An unrelated perpendicular extrusion crossing the old track is not exempt.
        path.resize(9); path.back().tip={0,-2,4};
        add("lift",{0,-2,2.2},4*e_per_mm-0.8);
        add("transition",{0,-2,2.2},4*e_per_mm);
        add("extrusion",{0,2,2.2},8*e_per_mm);
        reject(run,"prior material");
        // Next layer clears the prior layer without any blanket contact exemption.
        path.clear();
        add("travel",{-2,0,2.2},0); add("extrusion",{2,0,2.2},4*e_per_mm);
        add("retract",{2,0,2.2},4*e_per_mm-0.8); add("lift",{2,0,4},4*e_per_mm-0.8);
        add("travel",{-2,0,4},4*e_per_mm-0.8); add("lift",{-2,0,2.4},4*e_per_mm-0.8);
        add("transition",{-2,0,2.4},4*e_per_mm); add("extrusion",{2,0,2.4},8*e_per_mm);
        stats=run(); check(stats.tracks==2,"valid layer-to-layer clearance rejected");
        path[5].tip[2]=path[6].tip[2]=path[7].tip[2]=2.2;
        reject(run,"prior material"); // returning to a completed layer is not fresh contact
        path.clear(); add("travel",{0,0,2.2},0); add("transition",{0,0,2.2},0.1);
        reject(run,"priming/blob");
        path.clear(); add("travel",{-2,0,2.2},0); add("extrusion",{2,0,2.2},1);
        reject(run,"E disagrees");
        path.clear(); add("travel",{-2,0,2.2},0); add("retract",{-2,0,2.2},-0.8);
        add("extrusion",{2,0,2.2},4*e_per_mm-0.8); reject(run,"recovered E");
        path.clear(); add("travel",{0,0,4},0); add("retract",{0,0,4},-0.8);
        add("travel",{1,0,4},0); reject(run,"moving recovery");
        std::cout<<checks<<" chronological material checks passed\n";
        return 0;
    } catch(const std::exception& e) {std::cerr<<"FAIL: "<<e.what()<<'\n'; return 1;}
}
