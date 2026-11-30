#include "object_source.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include <cmath>
#include <functional>
#include <stdexcept>

namespace {
void require(bool value,const char* message) {if(!value) throw std::invalid_argument(message);}
bool close(double a,double b) {return std::abs(a-b)<=1e-6;}
}
std::vector<kinexis::CouponTrack> object_tracks(const kinexis::CouponConfig& c,bool perimeters,bool alternate) {
    using namespace Slic3r;
    auto config=DynamicPrintConfig::full_print_config_with({
        {"layer_height",c.layer_height},{"first_layer_height",c.layer_height},
        {"extrusion_width",c.bead_width},{"infill_extrusion_width",c.bead_width},
        {"first_layer_extrusion_width",c.bead_width},{"perimeters",perimeters?1:0},
        {"top_solid_layers",0},{"bottom_solid_layers",0},
        {"top_solid_min_thickness",0.0},{"bottom_solid_min_thickness",0.0},
        {"fill_density","20%"},{"fill_pattern",alternate?"rectilinear":"alignedrectilinear"},
        {"fill_angle",0.0},{"infill_anchor",0.0},{"infill_anchor_max",0.0},
        {"skirts",0},{"brim_width",0.0},{"elefant_foot_compensation",0.0},
        {"ensure_vertical_shell_thickness","disabled"}
    });
    Model model;
    auto mesh=make_cube(c.x_max-c.x_min,c.y_max-c.y_min,c.layers*c.layer_height);
    mesh.translate(float(c.x_min),float(c.y_min),0);
    auto* model_object=model.add_object(); model_object->add_volume(mesh);
    model_object->add_instance()->set_offset(Vec3d(100,100,0));
    Print print;
    print.set_status_silent(); print.auto_assign_extruders(model_object);
    print.apply(model,config);
    auto error=print.validate(); require(error.empty(),error.c_str());
    print.process();
    require(print.objects().size()==1,"native object count is unsupported");
    const auto& object=*print.objects().front();
    require(object.instances().size()==1 && object.instances().front().shift-object.center_offset()==Point(scale_(100.),scale_(100.)),
            "native object registration is unsupported");
    require(object.support_layers().empty(),"native support paths are unsupported");
    require(object.layers().size()==size_t(c.layers),"native layer count differs from schedule");
    std::vector<kinexis::CouponTrack> reference;
    size_t k=0;
    for(const auto* layer:object.layers()) {
        ++k;
        require(close(layer->height,c.layer_height) && close(layer->print_z,k*c.layer_height),
                "native variable-height layers are unsupported");
        std::vector<kinexis::CouponTrack> tracks;
        std::function<void(const ExtrusionEntity&)> visit=[&](const ExtrusionEntity& entity) {
            if(const auto* collection=dynamic_cast<const ExtrusionEntityCollection*>(&entity)) {
                for(const auto* child:collection->entities) visit(*child);
                return;
            }
            const auto* path=dynamic_cast<const ExtrusionPath*>(&entity);
            require(path && path->role()==ExtrusionRole::InternalInfill,"native extrusion role is unsupported");
            require(path->polyline.points.size()==2,"native path turns/joins are unsupported");
            require(close(path->width(),c.bead_width) && close(path->height(),c.layer_height),
                    "native source width/height differs from bead model");
            const double expected=c.bead_width*c.layer_height-(1-3.14159265358979323846/4)*c.layer_height*c.layer_height;
            require(c.bead_width>=c.layer_height && close(path->mm3_per_mm(),expected),
                    "native source flow is unsupported");
            const auto a=path->polyline.points.front()+object.center_offset();
            const auto b=path->polyline.points.back()+object.center_offset();
            tracks.push_back({{unscale<double>(a.x()),unscale<double>(a.y())},
                              {unscale<double>(b.x()),unscale<double>(b.y())},
                              path->mm3_per_mm()/(c.bead_width*c.layer_height)});
        };
        for(const auto* region:layer->regions()) {
            require(close(region->region().config().fill_density.value,20),"native source density differs from fixture");
            require(region->perimeters().empty() && region->thin_fills().empty(),"native perimeter/thin paths are unsupported");
            visit(region->fills());
        }
        require(!tracks.empty(),"native object layer has no paths");
        if(reference.empty()) reference=tracks;
        else {
            require(tracks.size()==reference.size(),"native layer path layout changes");
            for(size_t i=0;i<tracks.size();++i)
                require(tracks[i].start==reference[i].start && tracks[i].end==reference[i].end &&
                        close(tracks[i].volume_scale,reference[i].volume_scale),"native layer path layout/flow changes");
        }
    }
    return reference;
}
