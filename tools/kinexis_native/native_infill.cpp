#include "libslic3r/Fill/FillRectilinear.hpp"
#include "libslic3r/Surface.hpp"
#include "scene.hpp"
#include "fit.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

int main(int argc,char** argv) {
    try {
        bool connected=argc==5 && std::string(argv[4])=="--connected";
        bool fit_requested=argc==7 && std::string(argv[4])=="--fit";
        if(argc!=4 && !connected && !fit_requested)
            throw std::invalid_argument("usage: kinexis-native-infill MACHINE COUPON SCENE [--connected | --fit FIT_CONFIG PLANAR_GCODE]");
        const auto machine=kinexis::read_machine(argv[1]);
        const auto config=kinexis::read_coupon(argv[2]);
        // Validate the domain and schedule before passing dimensions into native scaled geometry.
        kinexis::make_coupon(machine,config);
        using namespace Slic3r;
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
        auto paths=fill.fill_surface(&surface,params);
        std::vector<kinexis::CouponTrack> tracks;
        for(const auto& path:paths) {
            if(path.points.size()!=2) throw std::invalid_argument("native path turns/joins are unsupported");
            const auto& a=path.points.front(); const auto& b=path.points.back();
            tracks.push_back({{unscale<double>(a.x()),unscale<double>(a.y())},
                              {unscale<double>(b.x()),unscale<double>(b.y())}});
        }
        // Preserve every path, its direction and native order. No filtering or fabricated rows.
        const auto motion=kinexis::make_coupon(machine,config,tracks);
        const auto checked=kinexis::check_scene(machine,config,motion,kinexis::read_scene(argv[3]));
        if(fit_requested) {
            auto fit=kinexis::read_fit(argv[5]);
            std::ifstream in(argv[6],std::ios::binary);
            if(!in) throw std::invalid_argument("cannot open planar substrate G-code");
            std::string bytes((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
            auto report=kinexis::check_substrate_fit(config,motion,kinexis::decode_gcode(bytes,fit.home),fit);
            if(!report.passed_fit()) throw std::invalid_argument("native first-interface fit failed or unresolved");
        }
        std::cout<<std::setprecision(17)<<"{\"source\":\"libslic3r::FillAlignedRectilinear\",\"source_paths\":[";
        for(size_t i=0;i<tracks.size();++i) {
            if(i) std::cout<<',';
            const auto& t=tracks[i];
            std::cout<<'['<<t.start[0]<<','<<t.start[1]<<','<<t.end[0]<<','<<t.end[1]<<']';
        }
        std::cout<<"],\"warped_tracks\":[";
        size_t run=0;
        for(size_t i=1;i<motion.samples.size();++i) if(motion.samples[i].kind=="extrusion") {
            const auto& a=motion.samples[i-1];
            size_t j=i;
            while(j+1<motion.samples.size() && motion.samples[j+1].kind=="extrusion") ++j;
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
            <<",\"planned_interlayer_gap_lower_mm\":"<<motion.minimum_interlayer_gap
            <<",\"planned_interlayer_gap_upper_mm\":"<<motion.maximum_interlayer_gap
            <<",\"scene_collision_checked\":true,\"tip_vs_prior_tracks_checked\":true"
            <<",\"first_interface_fit_checked\":"<<(fit_requested?"true":"false")
            <<",\"firmware_exported\":false,\"printer_safe\":false}\n";
    } catch(const std::exception& e) {std::cerr<<"Native infill rejected: "<<e.what()<<'\n'; return 1;}
}
