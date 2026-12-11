#include "libslic3r/Fill/FillRectilinear.hpp"
#include "libslic3r/Surface.hpp"
#include "scene.hpp"
#include "fit.hpp"
#include "object_source.hpp"
#include "motion_csv.hpp"
#include "adaptive.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

int main(int argc,char** argv) {
    try {
        if(argc<4) throw std::invalid_argument("usage: kinexis-native-infill MACHINE COUPON SCENE [--object | --object-outline | --object-joined | --object-mixed | --object-dense | --object-dense-wall | --object-solid | --object-solid-stack | --object-solid-volume | --object-adaptive-check | --stl INPUT.stl] [--outline | --joined-infill | --mixed | --dense | --dense-wall | --solid | --solid-stack | --solid-volume] [--adaptive-check] [--adaptive-top] [--fit FIT_CONFIG PLANAR_GCODE] [--csv NEW_FILE]");
        bool connected=false,fit_requested=false,object_mode=false,perimeters=false,alternate=false,taper=false,outline=false,joined=false,mixed=false,dense=false,dense_wall=false,solid=false,solid_stack=false,solid_volume=false,adaptive=false;
        std::string fit_path,gcode_path,stl_path,csv_path;
        bool adaptive_check=false,adaptive_top=false;
        for(int i=4;i<argc;++i) {
            std::string flag=argv[i];
            if(flag=="--connected" && !connected) connected=true;
            else if(flag=="--object" && !object_mode) object_mode=true;
            else if(flag=="--object-perimeters" && !object_mode) object_mode=perimeters=true;
            else if(flag=="--object-alternate" && !object_mode) object_mode=alternate=true;
            else if(flag=="--object-taper" && !object_mode) object_mode=taper=true;
            else if(flag=="--object-outline" && !object_mode) object_mode=outline=true;
            else if(flag=="--object-joined" && !object_mode) object_mode=joined=true;
            else if(flag=="--object-mixed" && !object_mode) object_mode=mixed=true;
            else if(flag=="--object-dense" && !object_mode) object_mode=dense=true;
            else if(flag=="--object-dense-wall" && !object_mode) object_mode=dense_wall=true;
            else if(flag=="--object-solid" && !object_mode) object_mode=solid=true;
            else if(flag=="--object-solid-stack" && !object_mode) object_mode=solid_stack=true;
            else if(flag=="--object-solid-volume" && !object_mode) object_mode=solid_volume=true;
            else if(flag=="--solid-volume" && !solid_volume) solid_volume=true;
            else if(flag=="--object-solid-adaptive" && !object_mode) object_mode=adaptive=true;
            else if(flag=="--object-adaptive-check" && !object_mode) object_mode=adaptive=adaptive_check=true;
            else if(flag=="--adaptive-check" && !adaptive_check) adaptive=adaptive_check=true;
            else if(flag=="--adaptive-top" && !adaptive_top) adaptive_top=true;
            else if(flag=="--solid-stack" && !solid_stack) solid_stack=true;
            else if(flag=="--solid" && !solid) solid=true;
            else if(flag=="--dense-wall" && !dense_wall) dense_wall=true;
            else if(flag=="--dense" && !dense) dense=true;
            else if(flag=="--mixed" && !mixed) mixed=true;
            else if(flag=="--outline" && !outline) outline=true;
            else if(flag=="--joined-infill" && !joined) joined=true;
            else if(flag=="--stl" && !object_mode && i+1<argc) {
                object_mode=true; stl_path=argv[++i];
                if(stl_path.empty()) throw std::invalid_argument("input STL path must not be empty");
            }
            else if(flag=="--fit" && !fit_requested && i+2<argc) {
                fit_requested=true; fit_path=argv[++i]; gcode_path=argv[++i];
            } else if(flag=="--csv" && csv_path.empty() && i+1<argc) {
                csv_path=argv[++i];
                if(csv_path.empty()) throw std::invalid_argument("motion CSV path must not be empty");
            } else throw std::invalid_argument("unknown, repeated or incomplete native option");
        }
        if(connected && object_mode) throw std::invalid_argument("connected object mode is unsupported");
        if(adaptive_top && !adaptive_check) throw std::invalid_argument("adaptive-top requires adaptive preflight mode");
        if(adaptive_check && !object_mode)
            throw std::invalid_argument("adaptive preflight requires object/STL input");
        if(adaptive_check && !csv_path.empty() && !adaptive_top)
            throw std::invalid_argument("middle-only adaptive preflight cannot write motion CSV; requires --adaptive-top");
        if(adaptive) {
            if(solid_volume) throw std::invalid_argument("adaptive control cannot combine solid-volume");
            solid_volume=true;
        }
        if(solid_volume) {
            if(!object_mode || solid || solid_stack || dense || dense_wall || mixed || outline || joined || perimeters || alternate || taper)
                throw std::invalid_argument("solid-volume requires a separate unmodified object source");
            solid=true;
        }
        if(solid_stack) {
            if(!object_mode || solid || dense || dense_wall || mixed || outline || joined || perimeters || alternate || taper)
                throw std::invalid_argument("solid-stack requires a separate unmodified object source");
            solid=true;
        }
        if(solid && (!object_mode || dense || dense_wall || mixed || outline || joined || perimeters || alternate || taper))
            throw std::invalid_argument("solid profile requires a separate unmodified object source");
        if(dense_wall) {
            if(!object_mode || dense || mixed || outline || joined || perimeters || alternate || taper)
                throw std::invalid_argument("dense-wall requires a separate unmodified object source");
            dense=mixed=true;
        }
        if(dense && !dense_wall && (!object_mode || outline || joined || mixed || perimeters || alternate || taper))
            throw std::invalid_argument("dense raster requires a separate unmodified object source");
        if((outline || joined || mixed) && !object_mode) throw std::invalid_argument("outline/joined/mixed profile requires an object source");
        if(mixed && (outline || joined)) throw std::invalid_argument("mixed profile cannot combine other path profiles");
        if(outline && joined) throw std::invalid_argument("mixed perimeter/infill contact is unsupported");
        if(!csv_path.empty() && !fit_requested) throw std::invalid_argument("native motion CSV export requires --fit");
        const auto machine=kinexis::read_machine(argv[1]);
        const auto config=kinexis::read_coupon(argv[2]);
        // Validate the domain and schedule before passing dimensions into native scaled geometry.
        kinexis::make_coupon(machine,config);
        using namespace Slic3r;
        std::vector<kinexis::CouponTrack> tracks;
        kinexis::CouponLayers layers;
        if(object_mode) layers=object_layers(config,perimeters,alternate,taper,stl_path,outline,joined,mixed,dense,solid,solid_stack,solid_volume,adaptive,adaptive_check);
        else {
            Polygon polygon;
            for(const auto& p:std::vector<Vec2d>{{config.x_min,config.y_min},{config.x_max,config.y_min},
                                              {config.x_max,config.y_max},{config.x_min,config.y_max}})
                polygon.points.emplace_back(scale_(p.x()),scale_(p.y()));
            Surface surface(stInternal,ExPolygon(polygon));
            FillAlignedRectilinear fill;
            fill.layer_id=0; fill.z=config.layer_height; fill.spacing=config.bead_width;
            fill.overlap=0; fill.angle=0;
            fill.bounding_box=polygon.bounding_box();
            FillParams params;
            params.density=0.2f;
            if(!connected) {params.anchor_length=0; params.anchor_length_max=0;}
            for(const auto& path:fill.fill_surface(&surface,params)) {
                if(path.points.size()<2 || (!connected && path.points.size()!=2)) throw std::invalid_argument("native path turns/joins are unsupported");
                for(size_t j=1;j<path.points.size();++j) {
                    const auto& a=path.points[j-1]; const auto& b=path.points[j];
                    tracks.push_back({{unscale<double>(a.x()),unscale<double>(a.y())},
                                      {unscale<double>(b.x()),unscale<double>(b.y())},1,j>1,
                                      connected && path.points.size()>2 && j+1==path.points.size() && path.points.front()==path.points.back()});
                }
            }
            layers=kinexis::CouponLayers(size_t(config.layers),tracks);
        }
        tracks=layers.front();
        if(adaptive_check) {
            const auto scene=kinexis::read_scene(argv[3]);
            const auto planned=kinexis::plan_adaptive_sequence(machine,config,layers,scene.tip_radius,scene.clearance_margin,adaptive_top);
            const auto geometry=kinexis::check_scene_geometry(machine,config,planned.combined,scene);
            std::vector<double> part_dose(101,0);
            const double filament_area=3.14159265358979323846*config.filament_diameter*config.filament_diameter/4;
            int parts=0;
            for(size_t i=1;i<planned.deposition.size();++i) {
                int part=planned.deposition[i].adaptive_part;parts=std::max(parts,part);
                part_dose.at(size_t(part))+=(planned.deposition[i].extrusion-planned.deposition[i-1].extrusion)*filament_area;
            }
            std::vector<double> top_dose(layers[2].size(),0);size_t top_intervals=0;
            int fill_base=0;
            for(const auto& lane:planned.checked.continuation.completed) fill_base=std::max(fill_base,lane.fill_id);
            for(size_t i=1;i<planned.top.frames.size();++i) if(planned.top.frames[i].source.kind=="extrusion") {
                const auto& a=planned.top.frames[i-1].source;const auto& b=planned.top.frames[i].source;
                top_dose.at(size_t(b.fill_id-fill_base-1))+=(b.extrusion-a.extrusion)*filament_area;++top_intervals;
            }
            if(fit_requested) {
                const auto fit=kinexis::read_fit(fit_path);
                std::ifstream in(gcode_path,std::ios::binary);
                if(!in) throw std::invalid_argument("cannot open planar substrate G-code");
                const std::string bytes((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
                const auto checked=kinexis::check_substrate_fit(config,planned.history,kinexis::decode_gcode(bytes,fit.home),fit);
                if(!checked.passed_fit()) throw std::invalid_argument("adaptive first-interface fit failed or unresolved");
            }
            // Output is created only after complete replay, static scene and actual substrate fit pass.
            // The writer exclusively creates a new file and removes partial writes on failure.
            if(!csv_path.empty()) write_motion_csv_new(csv_path,machine,config,planned.combined,true);
            std::cout<<std::setprecision(17)<<"{\"source\":\"libslic3r::PrintObject\",\"adaptive_preflight\":true,\"stl_imported\":"
                     <<(!stl_path.empty()?"true":"false")<<",\"native_segments\":"<<layers[1].size()
                     <<",\"samples\":"<<planned.combined.samples.size()<<",\"deposition_intervals\":"<<planned.checked.intervals
                     <<",\"local_contacts\":"<<planned.checked.local_pairs<<",\"neighbor_contacts\":"<<planned.checked.neighbor_pairs
                     <<",\"top_source_support_checks\":"<<planned.top_source_support_checks
                     <<",\"scene_intervals\":"<<geometry.intervals_checked<<",\"tip_radius_mm\":"<<scene.tip_radius
                     <<",\"first_interface_fit_checked\":"<<(fit_requested?"true":"false")
                     <<",\"source_adaptive\":[";
            for(size_t i=0;i<layers[1].size();++i) {
                if(i) std::cout<<',';const auto& leg=layers[1][i];
                std::cout<<'['<<leg.start[0]<<','<<leg.start[1]<<','<<leg.end[0]<<','<<leg.end[1]<<','
                         <<leg.source_width<<','<<leg.volume_scale<<','<<leg.adaptive_part<<','<<leg.adaptive_segment<<']';
            }
            std::cout<<"],\"part_dose_mm3\":[";
            for(int part=1;part<=parts;++part) {if(part>1) std::cout<<',';std::cout<<part_dose[size_t(part)];}
            std::cout<<"],\"source_top\":[";
            for(size_t i=0;i<layers[2].size();++i) {
                if(i) std::cout<<',';const auto& lane=layers[2][i];
                std::cout<<'['<<lane.start[0]<<','<<lane.start[1]<<','<<lane.end[0]<<','<<lane.end[1]<<','
                         <<lane.source_width<<','<<lane.volume_scale<<']';
            }
            std::cout<<"],\"top_path_dose_mm3\":[";
            for(size_t i=0;i<top_dose.size();++i) {if(i) std::cout<<',';std::cout<<top_dose[i];}
            std::cout<<"],\"top_deposition_intervals\":"<<top_intervals
                     <<",\"top_support_replay_checks\":"<<planned.top_checked.solid_strip_support_checks
                     <<",\"top_layer_deposited\":"<<(planned.top_layer_deposited?"true":"false")
                     <<",\"motion_csv_written\":"<<(!csv_path.empty()?"true":"false")
                     <<",\"firmware_exported\":false,\"printer_safe\":false}\n";
            return 0;
        }
        // Preserve every path, its direction and native order. No filtering or fabricated rows.
        const auto motion=kinexis::make_coupon_layers(machine,config,layers);
        const auto checked=kinexis::check_scene(machine,config,motion,kinexis::read_scene(argv[3]));
        if(fit_requested) {
            auto fit=kinexis::read_fit(fit_path);
            std::ifstream in(gcode_path,std::ios::binary);
            if(!in) throw std::invalid_argument("cannot open planar substrate G-code");
            std::string bytes((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
            auto report=kinexis::check_substrate_fit(config,motion,kinexis::decode_gcode(bytes,fit.home),fit);
            if(!report.passed_fit()) throw std::invalid_argument("native first-interface fit failed or unresolved: failed="+
                std::to_string(report.failed)+", uncertain="+std::to_string(report.uncertain));
        }
        if(!csv_path.empty()) write_motion_csv_new(csv_path,machine,config,motion);
        std::cout<<std::setprecision(17)<<"{\"source\":\""<<(object_mode?"libslic3r::PrintObject":"libslic3r::FillAlignedRectilinear")
            <<"\",\"stl_imported\":"<<(!stl_path.empty()?"true":"false")
            <<",\"input_mesh_repaired\":false,\"source_paths\":[";
        for(size_t i=0;i<tracks.size();++i) {
            if(i) std::cout<<',';
            const auto& t=tracks[i];
            std::cout<<'['<<t.start[0]<<','<<t.start[1]<<','<<t.end[0]<<','<<t.end[1]<<']';
        }
        std::cout<<"],\"source_flow_scales\":[";
        for(size_t i=0;i<tracks.size();++i) {if(i) std::cout<<','; std::cout<<tracks[i].volume_scale;}
        std::cout<<"],\"source_layers\":[";
        for(size_t k=0;k<layers.size();++k) {
            if(k) std::cout<<','; std::cout<<'[';
            for(size_t i=0;i<layers[k].size();++i) {
                if(i) std::cout<<','; const auto& t=layers[k][i];
                std::cout<<'['<<t.start[0]<<','<<t.start[1]<<','<<t.end[0]<<','<<t.end[1]<<','<<t.volume_scale
                         <<','<<t.join_previous<<','<<t.close_loop<<','<<t.wall<<','<<t.wall_contact<<','<<t.adjacent<<','<<t.solid_role<<','<<t.source_width<<']';
            }
            std::cout<<']';
        }
        std::cout<<"],\"centerline_support_checked\":true,\"physical_bead_support_validated\":false"
            <<",\"native_planar_flow_preserved\":"<<(object_mode?"true":"false")<<",\"warped_tracks\":[";
        size_t run=0;
        for(size_t i=1;i<motion.samples.size();++i) if(motion.samples[i].kind=="extrusion") {
            const auto& a=motion.samples[i-1];
            size_t j=i;
            while(j+1<motion.samples.size() && motion.samples[j+1].kind=="extrusion" &&
                  motion.samples[j+1].leg_id==motion.samples[i].leg_id) ++j;
            const auto& b=motion.samples[j];
            if(run++) std::cout<<',';
            std::cout<<'['<<b.layer;
            for(double v:a.tip) std::cout<<','<<v;
            for(double v:b.tip) std::cout<<','<<v;
            std::cout<<','<<b.extrusion-a.extrusion<<']';
            i=j;
        }
        std::cout<<"],\"layers\":"<<config.layers<<",\"material_tracks\":"<<checked.material.tracks
            <<",\"samples\":"<<motion.samples.size()<<",\"volume_mm3\":"<<motion.volume
            <<",\"volume_error_bound_mm3\":"<<motion.volume_error_bound
            <<",\"deposited_filament_mm\":"<<motion.deposited_filament
            <<",\"position_error_bound_mm\":"<<motion.max_position_error_bound
            <<",\"alignment_error_bound_deg\":"<<motion.max_alignment_error_bound_deg
            <<",\"travel_clearance_lower_bound_mm\":"<<motion.travel_clearance_lower_bound
            <<",\"planned_interlayer_gap_lower_mm\":"<<motion.minimum_interlayer_gap
            <<",\"planned_interlayer_gap_upper_mm\":"<<motion.maximum_interlayer_gap
            <<",\"scene_collision_checked\":true,\"tip_vs_prior_tracks_checked\":true"
            <<",\"first_interface_fit_checked\":"<<(fit_requested?"true":"false")
            <<",\"outline_profile\":"<<(outline?"true":"false")
            <<",\"joined_infill_profile\":"<<(joined || connected?"true":"false")
            <<",\"mixed_profile\":"<<(mixed?"true":"false")
            <<",\"dense_raster_profile\":"<<(dense?"true":"false")
            <<",\"dense_wall_profile\":"<<(dense_wall?"true":"false")
            <<",\"solid_profile\":"<<(solid?"true":"false")
            <<",\"solid_stack_profile\":"<<(solid_stack?"true":"false")
            <<",\"solid_volume_profile\":"<<(solid_volume?"true":"false")
            <<",\"solid_strip_centerline_support_checked\":"<<((solid_stack || solid_volume)?"true":"false")
            <<",\"solid_support_contraction_mm\":"<<((solid_stack || solid_volume)?2*config.position_tolerance+2e-6:0)
            <<",\"solid_strip_support_checks\":"<<checked.material.solid_strip_support_checks
            <<",\"permitted_wall_side_pairs\":"<<checked.material.permitted_wall_side_pairs
            <<",\"permitted_adjacent_pairs\":"<<checked.material.permitted_adjacent_pairs
            <<",\"permitted_corner_pairs\":"<<checked.material.permitted_corner_pairs
            <<",\"permitted_seam_pairs\":"<<checked.material.permitted_seam_pairs
            <<",\"permitted_wall_pairs\":"<<checked.material.permitted_wall_pairs
            <<",\"motion_csv_written\":"<<(!csv_path.empty()?"true":"false")
            <<",\"firmware_exported\":false,\"printer_safe\":false}\n";
    } catch(const std::exception& e) {std::cerr<<"Native infill rejected: "<<e.what()<<'\n'; return 1;}
}
