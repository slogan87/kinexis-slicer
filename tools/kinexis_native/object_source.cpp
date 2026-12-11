#include "object_source.hpp"
#include "stl_source.hpp"
#include "adaptive.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <sstream>
#include <stdexcept>

namespace {
void require(bool value,const char* message) {if(!value) throw std::invalid_argument(message);}
bool close(double a,double b) {return std::abs(a-b)<=1e-6;}
}
kinexis::CouponLayers object_layers(const kinexis::CouponConfig& c,bool perimeters,bool alternate,bool taper,const std::string& stl_path,bool outline,bool joined,bool mixed,bool dense,bool solid,bool solid_stack,bool solid_volume,bool adaptive,bool adaptive_check) {
    using namespace Slic3r;
    if(solid_volume) require(c.layers==3 && c.curvature_x==0 && c.curvature_y==0 && c.bead_width>=0.38,
                            "solid-volume profile requires exactly three planar layers and width envelope >= 0.38 mm");
    else if(solid_stack) require(c.layers==2 && c.curvature_x==0 && c.curvature_y==0 && c.bead_width>=0.38,
                           "solid-stack profile requires exactly two planar layers and width envelope >= 0.38 mm");
    else if(solid) require(c.layers==1 && c.curvature_x==0 && c.curvature_y==0 && c.bead_width>=0.38,
                          "solid profile requires one planar layer and width envelope >= 0.38 mm");
    auto config=DynamicPrintConfig::full_print_config_with({
        {"layer_height",c.layer_height},{"first_layer_height",c.layer_height},
        {"extrusion_width",c.bead_width},{"infill_extrusion_width",c.bead_width},
        {"first_layer_extrusion_width",c.bead_width},{"perimeters",perimeters||outline?1:0},
        {"top_solid_layers",0},{"bottom_solid_layers",0},
        {"top_solid_min_thickness",0.0},{"bottom_solid_min_thickness",0.0},
        {"fill_density","20%"},{"fill_pattern",alternate?"rectilinear":"alignedrectilinear"},
        {"fill_angle",0.0},{"infill_anchor",0.0},{"infill_anchor_max",0.0},
        {"skirts",0},{"brim_width",0.0},{"elefant_foot_compensation",0.0},
        {"ensure_vertical_shell_thickness","disabled"}
    });
    if(outline) config.set_deserialize_strict({{"fill_density","0%"},{"perimeter_generator","classic"},
        {"perimeter_extrusion_width",c.bead_width},{"external_perimeter_extrusion_width",c.bead_width}});
    if(joined) config.set_deserialize_strict({{"infill_anchor",1000.0},{"infill_anchor_max",1000.0}});
    if(dense) config.set_deserialize_strict({{"fill_density","90%"},{"fill_angle",90.0},{"solid_infill_below_area",0.0}});
    if(mixed) config.set_deserialize_strict({{"perimeters",1},{"perimeter_generator","classic"},
        {"perimeter_extrusion_width",c.bead_width},{"external_perimeter_extrusion_width",c.bead_width},
        {"fill_density",dense?"90%":"10%"},{"fill_angle",90.0},{"infill_overlap","0%"},{"infill_anchor",0.0},{"infill_anchor_max",0.0}});
    if(solid) config.set_deserialize_strict({{"fill_density","100%"},{"top_solid_layers",1},{"bottom_solid_layers",1},
        {"top_fill_pattern","monotoniclines"},{"bottom_fill_pattern","monotoniclines"},
        {"solid_infill_extrusion_width",0.38},{"top_infill_extrusion_width",0.38},
        {"first_layer_extrusion_width",0.38},{"fill_angle",90.0},{"perimeter_generator","classic"},
        {"solid_infill_below_area",0.0},{"infill_overlap","0%"}});
    if(solid_volume) config.set_deserialize_strict({{"fill_pattern","rectilinear"},{"infill_extrusion_width",0.38},
                                                  {"solid_infill_every_layers",adaptive?1:0}});
    Model model;
    auto mesh=make_cube(c.x_max-c.x_min,c.y_max-c.y_min,c.layers*c.layer_height);
    mesh.translate(float(c.x_min),float(c.y_min),0);
    if(taper) {
        const double center=(c.x_min+c.x_max)/2,height=c.layers*c.layer_height;
        for(auto& p:mesh.its.vertices) p.x()=float(center+(p.x()-center)*(1-0.2*p.z()/height));
        mesh=TriangleMesh(std::move(mesh.its));
    }
    if(!stl_path.empty()) mesh=read_bounded_stl(stl_path,c);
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
    kinexis::CouponLayers layers;
    size_t k=0;
    for(const auto* layer:object.layers()) {
        ++k;
        require(close(layer->height,c.layer_height) && close(layer->print_z,k*c.layer_height),
                "native variable-height layers are unsupported");
        std::vector<kinexis::CouponTrack> tracks;
        bool visiting_wall=false;
        std::function<void(const ExtrusionEntity&)> visit=[&](const ExtrusionEntity& entity) {
            if(const auto* collection=dynamic_cast<const ExtrusionEntityCollection*>(&entity)) {
                for(const auto* child:collection->entities) visit(*child);
                return;
            }
            const auto* loop=dynamic_cast<const ExtrusionLoop*>(&entity);
            const auto* path=dynamic_cast<const ExtrusionPath*>(&entity);
            if(const auto* multi=dynamic_cast<const ExtrusionMultiPath*>(&entity)) {
                if(adaptive && k==2) {
                    require(!multi->paths.empty() && multi->paths.size()<=100,"adaptive native part budget exceeded");
                    std::vector<kinexis::CouponTrack> chain;
                    for(size_t part=0;part<multi->paths.size();++part) {
                        const auto& native=multi->paths[part];
                        require(native.role()==ExtrusionRole::SolidInfill && !native.role().is_bridge() && close(native.height(),c.layer_height),
                                "adaptive native role/height is unsupported");
                        require(native.polyline.points.size()>=2 && native.polyline.points.size()<=101,
                                "adaptive native vertex budget exceeded");
                        for(size_t point=1;point<native.polyline.points.size();++point) {
                            require(chain.size()<100,"adaptive native segment budget exceeded");
                            const auto a=native.polyline.points[point-1]+object.center_offset();
                            const auto b=native.polyline.points[point]+object.center_offset();
                            chain.push_back({{unscale<double>(a.x()),unscale<double>(a.y())},
                                             {unscale<double>(b.x()),unscale<double>(b.y())},
                                             native.mm3_per_mm()/(c.bead_width*c.layer_height),!chain.empty(),
                                             false,false,false,false,1,native.width(),int(part+1),int(point)});
                        }
                    }
                    kinexis::check_adaptive_chain(c,chain);
                    require(layers.size()==1,"adaptive source lacks preceding layer");
                    const auto supported=kinexis::check_adaptive_source_support(c,chain,2,layers.back(),1);
                    if(adaptive_check) {
                        require(tracks.empty(),"adaptive diagnostic requires one complete native chain");
                        tracks=chain; return;
                    }
                    std::ostringstream message;
                    message<<"native variable-width/multi-path motion is unsupported at layer 2: geometry checked ("
                           <<multi->paths.size()<<" parts, "<<chain.size()
                           <<" segments); preceding-layer source support checked ("<<supported
                           <<" segments); chronological adaptive contact validation is pending";
                    throw std::invalid_argument(message.str());
                }
                std::ostringstream message;
                message<<"native variable-width/multi-path entity is unsupported at layer "<<k<<" ("<<multi->paths.size()<<" parts)";
                for(size_t j=0;j<std::min(size_t(3),multi->paths.size());++j)
                    message<<" width="<<multi->paths[j].width()<<" vertices="<<multi->paths[j].polyline.points.size();
                throw std::invalid_argument(message.str());
            }
            if(loop) {
                require((outline || visiting_wall) && loop->paths.size()==1,"native multi-flow perimeter loop is unsupported");
                path=&loop->paths.front();
            }
            const bool accepted_role=path && ((outline || visiting_wall)?(path->role()==ExtrusionRole::ExternalPerimeter || path->role()==ExtrusionRole::Perimeter):
                        solid?((solid_volume && k==2)?path->role()==ExtrusionRole::InternalInfill:
                               (path->role()==ExtrusionRole::SolidInfill || path->role()==ExtrusionRole::TopSolidInfill)):
                               path->role()==ExtrusionRole::InternalInfill);
            if(!accepted_role) {
                std::ostringstream message;
                message<<"native extrusion role is unsupported at layer "<<k;
                if(path) message<<": "<<gcode_extrusion_role_to_string(extrusion_role_to_gcode_extrusion_role(path->role()))
                                <<" bridge="<<path->role().is_bridge()<<" width="<<path->width()<<" height="<<path->height();
                throw std::invalid_argument(message.str());
            }
            if(solid && path->polyline.points.size()!=2) {
                std::ostringstream message;
                message<<"native solid polyline needs connector support ("<<path->polyline.points.size()<<" vertices):";
                for(size_t j=0;j<std::min(size_t(12),path->polyline.points.size());++j) {
                    const auto p=path->polyline.points[j]+object.center_offset();
                    message<<' '<<unscale<double>(p.x())<<','<<unscale<double>(p.y());
                }
                throw std::invalid_argument(message.str());
            }
            require((outline || visiting_wall)?(loop && path->polyline.points.size()>=5 && path->polyline.points.front()==path->polyline.points.back()):
                            (joined?path->polyline.points.size()>=2:path->polyline.points.size()==2),"native path turns/joins are unsupported");
            require((solid?(path->width()>=c.layer_height && path->width()<=c.bead_width):close(path->width(),c.bead_width)) && close(path->height(),c.layer_height),
                    "native source width/height differs from bead model");
            const double expected=(solid?path->width():c.bead_width)*c.layer_height-(1-3.14159265358979323846/4)*c.layer_height*c.layer_height;
            require(c.bead_width>=c.layer_height && close(path->mm3_per_mm(),expected),
                    "native source flow is unsupported");
            for(size_t j=1;j<path->polyline.points.size();++j) {
                const auto a=path->polyline.points[j-1]+object.center_offset();
                const auto b=path->polyline.points[j]+object.center_offset();
                tracks.push_back({{unscale<double>(a.x()),unscale<double>(a.y())},
                                  {unscale<double>(b.x()),unscale<double>(b.y())},
                                  path->mm3_per_mm()/(c.bead_width*c.layer_height),j>1,
                                  j+1==path->polyline.points.size() && path->polyline.points.front()==path->polyline.points.back(),
                                  mixed && visiting_wall,mixed && !visiting_wall,(dense || solid) && !visiting_wall,
                                  solid?(path->role()==ExtrusionRole::InternalInfill?3:path->role()==ExtrusionRole::TopSolidInfill?2:1):0,solid?path->width():0});
            }
        };
        for(const auto* region:layer->regions()) {
            require(close(region->region().config().fill_density.value,solid?100:dense?90:mixed?10:outline?0:20),"native source density differs from fixture");
            require(region->thin_fills().empty(),"native thin paths are unsupported");
            if(mixed) {
                visiting_wall=true; visit(region->perimeters()); visiting_wall=false; visit(region->fills());
            } else if(outline) {
                require(region->fills().empty(),"outline profile contains unsupported infill");
                visit(region->perimeters());
            } else {
                require(region->perimeters().empty(),"native perimeter/thin paths are unsupported");
                visit(region->fills());
            }
        }
        require(!tracks.empty(),"native object layer has no paths");
        layers.push_back(std::move(tracks));
    }
    return layers;
}
