#include "material.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

namespace kinexis {
namespace {
constexpr double pi=3.14159265358979323846, epsilon=1e-9;
struct Bounds {Vec3 minimum,maximum;};
struct Cell {Bounds box; size_t track,interval; int wall_path=0;};
void need(bool ok,const std::string& why) {if(!ok) throw std::invalid_argument(why);}
double square(double n) {return n*n;}
double slope(double n) {return std::tan(n*pi/180);}
bool close(double a,double b) {return std::abs(a-b)<=epsilon;}
bool same_pose(Pose a,Pose b) {return close(a.lift,b.lift) && close(a.pitch,b.pitch) && close(a.roll,b.roll);}
double min_z(const CouponConfig& c,const Sample& a,const Sample& b,bool deposition) {
    if(!deposition) return std::min(a.tip[2],b.tip[2]);
    return coupon_minimum_z(c,a,b);
}
bool overlap(const Bounds& a,const Bounds& b) {
    for(size_t j=0;j<3;++j) if(a.maximum[j]<b.minimum[j] || b.maximum[j]<a.minimum[j]) return false;
    return true;
}
void finite(const Bounds& b) {
    for(size_t j=0;j<3;++j) need(std::isfinite(b.minimum[j]) && std::isfinite(b.maximum[j]) &&
                               b.minimum[j]<=b.maximum[j],"invalid material interval bound");
}
}
static MaterialResult material_impl(const CouponConfig& c,const CouponResult& motion,double radius,double margin,size_t budget,
                                   const MaterialContinuation* prior) {
    for(double n:{c.curvature_x,c.curvature_y,c.layer_height,c.bead_width,c.filament_diameter,
                  c.substrate_thickness,c.bed_lift,radius,margin}) need(std::isfinite(n),"non-finite material parameter");
    need(c.curvature_x>=0 && c.curvature_y>=0 && c.layer_height>0 && c.bead_width>0 &&
         c.filament_diameter>0 && c.substrate_thickness>=0 && radius>0 && margin>=1e-5 && c.layers>0,
         "invalid material parameters");
    need(budget>0,"material work budget exhausted");
    need(!motion.frames.empty() && motion.frames.size()==motion.position_bounds.size(),"invalid material replay");
    need(close(motion.frames.front().source.extrusion,0),"material replay requires initial E=0");
    for(const auto& frame:motion.frames)
        need(frame.source.adaptive_part==0 && frame.source.adaptive_segment==0,
             "adaptive material replay awaits chronological contact validation");
    MaterialResult result;
    if(prior) {result.work=prior->work;result.deposited_material=prior->cells;result.completed_solid_lanes=prior->completed;}
    auto spend=[&] {need(result.work<budget,"material work budget exhausted"); ++result.work;};
    std::vector<Cell> history;
    std::vector<size_t> seen;
    std::map<std::array<int,3>,std::vector<size_t>> grid;
    const double bin_size=std::max({0.5,c.bead_width,2*radius});
    need(std::isfinite(bin_size),"material index scale overflow");
    auto bins=[&](const Bounds& box,const auto& visit) {
        finite(box);
        int lo[3],hi[3]; long long cells=1;
        for(size_t j=0;j<3;++j) {
            double a=std::floor(box.minimum[j]/bin_size),b=std::floor(box.maximum[j]/bin_size);
            need(std::isfinite(a) && std::isfinite(b) && a>=-1000000 && b<=1000000,"material index range exhausted");
            lo[j]=static_cast<int>(a); hi[j]=static_cast<int>(b);
            cells*=hi[j]-lo[j]+1; need(cells<=4096,"material index query too large");
        }
        for(int x=lo[0];x<=hi[0];++x) for(int y=lo[1];y<=hi[1];++y) for(int z=lo[2];z<=hi[2];++z)
            {spend(); visit(std::array<int,3>{x,y,z});}
    };
    bool in_track=false,departure=false;
    size_t track=0,last_track=0;
    Vec3 direction{},last_tip{}; Pose last_pose{};
    double track_layer=0,track_scale=1,debt=0;
    int path_id=0,leg_id=0,max_path_id=0;
    size_t previous_leg=0,first_leg=0;
    double leg_length=0;
    Vec3 corner{},origin{},first_direction{};
    bool closing=false,closed_path=false;
    struct WallLeg {Vec3 start,end; size_t track;};
    struct Wall {int layer; std::vector<WallLeg> legs;};
    struct Contact {Vec3 point; size_t track=0;};
    struct Fill {
        int wall=0,layer=0; size_t begin=0,end=0; Vec3 start{},finish{};
        bool validated=false; Contact first,last;
        size_t track=0,neighbor=0;
        double scale=1,offset=0;
        int along=0;
        bool adjacent=false;
        Vec3 neighbor_start{},neighbor_finish{};
        std::vector<WallLeg> sides;
        int solid_role=0;
        double width=0;
    };
    std::map<int,Wall> walls;
    std::map<int,Fill> fills;
    std::map<int,int> last_raster;
    std::map<int,std::vector<CouponTrack>> completed_solid;
    std::set<int> used_fill_markers;
    int previous_marker=0,current_layer=0;
    bool wall_role=false;
    Vec3 leg_start{};
    std::vector<WallLeg> wall_legs;
    if(prior) {
        need(c.layers==3 && c.curvature_x==0 && c.curvature_y==0 && prior->cells.size()<=100000 &&
             prior->completed.size()<=200 && std::isfinite(prior->retraction_debt) && prior->retraction_debt>=0,
             "invalid planar material continuation");
        debt=prior->retraction_debt;
        for(const auto& cell:prior->cells) {
            need(cell.layer>=1 && cell.layer<3,"continuation contains future material");
            Bounds box{cell.minimum,cell.maximum};finite(box);
            size_t id=history.size();history.push_back({box,0,0,0});seen.push_back(0);
            bins(box,[&](const auto& key) {grid[key].push_back(id);});
        }
        for(const auto& lane:prior->completed) {
            need(lane.layer>=1 && lane.layer<3 && std::isfinite(lane.completed_time) &&
                 lane.completed_time<=motion.frames.front().source.time,"continuation contains future support");
            need(completed_solid[lane.layer].size()<100,"continuation support lane budget exhausted");
            completed_solid[lane.layer].push_back(lane.source);
            if(lane.fill_id>0) need(used_fill_markers.insert(lane.fill_id).second,"continuation reused fill identity");
        }
    }
    // Discover complete straight runs before considering any landing contact.
    // No future wall is authorized here; walls enter the registry only on closure.
    for(size_t i=1;i<motion.frames.size();++i) {
        const auto& a=motion.frames[i-1].source; const auto& b=motion.frames[i].source;
        if(b.kind!="extrusion" || b.fill_id<=0) continue;
        need(b.path_id==0 && b.leg_id==0 && !b.closing_leg && b.wall_path_id>=0,
             "wall contact requires an independent straight infill run");
        if(a.kind!="extrusion") {
            Fill fill; fill.wall=b.wall_path_id; fill.layer=b.layer; fill.begin=fill.end=i;
            fill.scale=b.volume_scale;
            fill.adjacent=b.adjacent;
            fill.solid_role=b.solid_role; fill.width=b.source_width;
            fill.start=a.tip; fill.finish=b.tip;
            need(fills.emplace(b.fill_id,fill).second,"infill identity was reused");
        } else {
            need(a.fill_id==b.fill_id && a.wall_path_id==b.wall_path_id && a.adjacent==b.adjacent &&
                 a.solid_role==b.solid_role && close(a.source_width,b.source_width),"infill identity changed during deposition");
            auto found=fills.find(b.fill_id); need(found!=fills.end(),"invalid infill start");
            need(found->second.layer==b.layer,"infill layer changed during deposition");
            found->second.end=i; found->second.finish=b.tip;
        }
    }
    const double joint_radius=2*c.bead_width;
    // Half of the native rounded-rectangle bead spacing. This is slightly
    // smaller than half the nominal width; the finite contact disk is unchanged.
    const double wall_endpoint_min=(c.bead_width-(1-pi/4)*c.layer_height)/2;
    auto near_joint=[&](const Bounds& box,const Vec3& point) {
        double x=std::max(std::abs(box.minimum[0]-point[0]),std::abs(box.maximum[0]-point[0]));
        double y=std::max(std::abs(box.minimum[1]-point[1]),std::abs(box.maximum[1]-point[1]));
        return x*x+y*y<=joint_radius*joint_radius;
    };
    auto finish_leg=[&](const Vec3& endpoint,bool final) {
        if(path_id==0) return;
        need(leg_length+epsilon>=4*c.bead_width,"joined material leg is too short");
        if(wall_role) wall_legs.push_back({leg_start,endpoint,track});
        if(closing) {
            need(final && leg_id>=4 && close(endpoint[0],origin[0]) && close(endpoint[1],origin[1]) &&
                 std::abs(direction[0]*first_direction[0]+direction[1]*first_direction[1])<=epsilon,
                 "invalid material closing seam");
            closed_path=true;
        }
        if(final) need(leg_id>=2,"joined material path has only one leg");
        if(final && wall_role) {
            need(closing && leg_id==4 && wall_legs.size()==4,"wall contact requires a completed rectangular wall");
            need(walls.emplace(path_id,Wall{current_layer,wall_legs}).second,"wall identity was reused");
        }
    };
    for(size_t i=0;i<motion.frames.size();++i) {
        spend(); ++result.intervals_checked;
        const auto& a=motion.frames[i?i-1:0].source; const auto& b=motion.frames[i].source;
        if(prior) need(b.layer==3,"solid continuation must stay in top layer");
        std::string where="material interval "+std::to_string(i)+": ";
        for(const auto* sample:{&a,&b}) {
            for(double n:sample->tip) need(std::isfinite(n),where+"non-finite tip");
            for(double n:{sample->time,sample->extrusion,sample->pose.lift,sample->pose.pitch,sample->pose.roll})
                need(std::isfinite(n),where+"non-finite material state");
        }
        need(b.time>=0 && (i==0 || b.time>a.time),where+"invalid chronology");
        double error=motion.position_bounds[i]; need(std::isfinite(error) && error>=0,where+"invalid position bound");
        bool deposit=i>0 && b.kind=="extrusion";
        double dx=b.tip[0]-a.tip[0],dy=b.tip[1]-a.tip[1],length=std::hypot(dx,dy);
        double de=b.extrusion-a.extrusion;
        need(std::isfinite(length) && std::isfinite(de),where+"non-finite material motion");
        bool stationary=close(dx,0) && close(dy,0) && close(a.tip[2],b.tip[2]) && same_pose(a.pose,b.pose);
        int layer_id=deposit?coupon_layer(c,b):0;
        double fraction=coupon_fraction(c,layer_id);
        double gap_max=deposit?std::max(coupon_spacing(c,layer_id,a.tip[0],a.tip[1]),
                                      coupon_spacing(c,layer_id,b.tip[0],b.tip[1])):0;
        if(in_track && !deposit && a.fill_id>0 && a.adjacent) {
            auto& completed=fills.at(a.fill_id); completed.track=track;
            last_raster[a.layer]=a.fill_id;
            if(completed.solid_role) {
                need(completed_solid[a.layer].size()<100,where+"solid support lane budget exhausted");
                completed_solid[a.layer].push_back({
                {completed.start[0],completed.start[1]},{completed.finish[0],completed.finish[1]},completed.scale,
                false,false,false,false,true,completed.solid_role,completed.width});
                result.completed_solid_lanes.push_back({completed_solid[a.layer].back(),a.layer,a.fill_id,b.time});
            }
        }
        need(b.fill_id>=0 && b.wall_path_id>=0,where+"negative wall-contact metadata");
        need(!b.adjacent || b.fill_id>0,where+"unbound adjacent contact marker");
        need(b.solid_role>=0 && b.solid_role<=3 && std::isfinite(b.source_width),where+"invalid solid role or width");
        if(b.solid_role) {
            need(c.layers<=3 && c.curvature_x==0 && c.curvature_y==0 && b.layer>=1 && b.layer<=c.layers && b.adjacent &&
                 b.fill_id>0 && b.wall_path_id==0 && b.path_id==0 && b.source_width>=c.layer_height && b.source_width<=c.bead_width,
                 where+"solid contact requires at most three bounded planar layers");
        } else need(b.source_width==0,where+"unbound source width");
        if(b.solid_role==3) need(c.layers==3 && b.layer==2,where+"full-density internal role requires the middle of three layers");
        if(b.fill_id!=previous_marker && b.fill_id>0)
            need(used_fill_markers.insert(b.fill_id).second,where+"wall endpoint contact cannot be reacquired");
        previous_marker=b.fill_id;
        Fill* active_fill=nullptr;
        if(b.fill_id>0) {
            auto found=fills.find(b.fill_id); need(found!=fills.end(),where+"unknown infill contact identity");
            active_fill=&found->second;
            auto wall=walls.find(b.wall_path_id);
            need(b.wall_path_id==active_fill->wall && b.layer==active_fill->layer && b.adjacent==active_fill->adjacent &&
                 b.solid_role==active_fill->solid_role && close(b.source_width,active_fill->width) &&
                 (active_fill->wall==0 || (wall!=walls.end() && wall->second.layer==active_fill->layer)),
                 where+"infill contact needs a completed same-layer wall");
            auto& fill=*active_fill;
            if(!fill.validated) {
                if(fill.layer>1 && !completed_solid[fill.layer-1].empty())
                    need(fill.solid_role>0,where+"solid stack cannot drop upper role metadata");
                double fx=fill.finish[0]-fill.start[0],fy=fill.finish[1]-fill.start[1],fl=std::hypot(fx,fy);
                need(std::isfinite(fl) && fl>=4*c.bead_width && std::min(std::abs(fx),std::abs(fy))<=(fill.solid_role?2e-6:epsilon),where+"invalid wall-contact infill geometry");
                fill.along=std::abs(fx)>=std::abs(fy)?0:1;
                if(fill.solid_role && fill.layer>1) {
                    CouponTrack upper{{fill.start[0],fill.start[1]},{fill.finish[0],fill.finish[1]},fill.scale,
                                      false,false,false,false,true,fill.solid_role,fill.width};
                    need(solid_centerline_supported(c,upper,completed_solid[fill.layer-1]),
                         where+"solid replay lacks completed preceding-layer strip support");
                    ++result.solid_strip_support_checks;
                }
                need(fill.wall>0 || fill.adjacent,where+"raster requires explicit adjacent contact role");
                if(fill.adjacent) {
                    const int along=fill.along,normal=1-along;
                    auto previous=last_raster.find(fill.layer);
                    if(previous!=last_raster.end()) {
                        const auto& old=fills.at(previous->second);
                        const double offset=fill.start[normal]-old.start[normal];
                        const double minimum_pitch=fill.solid_role?
                            std::max(fill.width,old.width)-(1-pi/4)*c.layer_height:2*wall_endpoint_min;
                        need(old.track==last_track && old.wall==fill.wall && old.along==along &&
                             old.solid_role==fill.solid_role && close(fill.scale,old.scale) &&
                             std::abs(std::min(fill.start[along],fill.finish[along])-std::min(old.start[along],old.finish[along]))<=2e-6 &&
                             std::abs(std::max(fill.start[along],fill.finish[along])-std::max(old.start[along],old.finish[along]))<=2e-6 &&
                             minimum_pitch>0 && std::abs(offset)>=minimum_pitch-2e-6 &&
                             std::abs(offset)<=c.bead_width+2e-6 && (old.offset==0 || old.offset*offset>0),
                             where+"invalid adjacent raster spacing, span, order or flow");
                        fill.neighbor=old.track; fill.offset=offset;
                        fill.neighbor_start=old.start; fill.neighbor_finish=old.finish;
                    }
                }
                if(fill.wall>0) {
                    double xmin=wall->second.legs.front().start[0],xmax=xmin,ymin=wall->second.legs.front().start[1],ymax=ymin;
                    for(const auto& leg:wall->second.legs) {
                        xmin=std::min(xmin,leg.start[0]); xmax=std::max(xmax,leg.start[0]);
                        ymin=std::min(ymin,leg.start[1]); ymax=std::max(ymax,leg.start[1]);
                    }
                    auto endpoint=[&](const Vec3& p) {
                        need(p[0]>xmin && p[0]<xmax && p[1]>ymin && p[1]<ymax,where+"infill endpoint lies outside wall");
                        Contact contact; int matches=0;
                        for(const auto& leg:wall->second.legs) {
                            double wx=leg.end[0]-leg.start[0],wy=leg.end[1]-leg.start[1],wl=std::hypot(wx,wy);
                            if(std::abs(fx*wx+fy*wy)>epsilon*fl*wl) continue;
                            double along=((p[0]-leg.start[0])*wx+(p[1]-leg.start[1])*wy)/wl;
                            double away=std::abs((p[0]-leg.start[0])*wy-(p[1]-leg.start[1])*wx)/wl;
                            const double corner_clearance=fill.adjacent?2*wall_endpoint_min:joint_radius;
                            if(along<corner_clearance || along>wl-corner_clearance || wall_endpoint_min<=0 ||
                               away<wall_endpoint_min-epsilon || away>c.bead_width+epsilon) continue;
                            ++matches; contact.track=leg.track;
                            contact.point={leg.start[0]+along*wx/wl,leg.start[1]+along*wy/wl,0};
                        }
                        need(matches==1,where+"infill endpoint has no unique perpendicular wall contact at "+
                             std::to_string(p[0])+","+std::to_string(p[1])+" within "+std::to_string(xmin)+","+
                             std::to_string(ymin)+" to "+std::to_string(xmax)+","+std::to_string(ymax));
                        return contact;
                    };
                    fill.first=endpoint(fill.start); fill.last=endpoint(fill.finish);
                    need(fill.first.track!=fill.last.track,where+"infill endpoints must contact opposite wall legs");
                    if(fill.adjacent) for(const auto& leg:wall->second.legs) {
                        const int along=fill.along,normal=1-along;
                        if(!close(leg.start[normal],leg.end[normal])) continue;
                        const double away=std::abs(fill.start[normal]-leg.start[normal]);
                        if(away>=2*wall_endpoint_min-2e-6 && away<=c.bead_width+2e-6)
                            fill.sides.push_back(leg);
                    }
                }
                fill.validated=true;
            }
            const Sample& begin=motion.frames[fill.begin-1].source;
            const Sample& end=motion.frames[fill.end].source;
            if(i<fill.begin) {
                need((b.kind=="lift" || b.kind=="transition") && close(a.tip[0],fill.start[0]) && close(b.tip[0],fill.start[0]) &&
                     close(a.tip[1],fill.start[1]) && close(b.tip[1],fill.start[1]) && same_pose(a.pose,b.pose) && same_pose(b.pose,begin.pose) &&
                     b.tip[2]<=a.tip[2]+epsilon && b.tip[2]>=fill.start[2]-epsilon,where+"invalid wall-contact landing");
            } else if(i<=fill.end) need(deposit && (b.fill_id==a.fill_id || i==fill.begin),where+"interrupted infill contact run");
            else need((b.kind=="retract" || b.kind=="lift") && close(a.tip[0],fill.finish[0]) && close(b.tip[0],fill.finish[0]) &&
                      close(a.tip[1],fill.finish[1]) && close(b.tip[1],fill.finish[1]) && same_pose(a.pose,b.pose) && same_pose(b.pose,end.pose) &&
                      b.tip[2]>=a.tip[2]-epsilon && a.tip[2]>=fill.finish[2]-epsilon,where+"invalid wall-contact departure");
        } else need(b.wall_path_id==0 || (deposit && b.path_id==b.wall_path_id),where+"unbound wall-contact reference");
        if(deposit) {
            need(b.path_id>=0 && b.leg_id>=0 &&
                 (b.path_id>0 || (b.leg_id==0 && !b.closing_leg)),where+"invalid joined path metadata");
            need(std::isfinite(b.volume_scale) && b.volume_scale>0 && b.volume_scale<=1,where+"invalid source flow scale");
            if(b.solid_role) need(std::abs(b.volume_scale-(b.source_width-(1-pi/4)*c.layer_height)/c.bead_width)<=1e-6,
                                 where+"solid native width and flow disagree");
            need(de>0 && length>0 && debt<=epsilon,where+"deposition requires recovered E and nonzero XY motion");
            double layer=layer_id*c.layer_height;
            need(close(a.tip[2],coupon_surface(c,layer_id,a.tip[0],a.tip[1])) &&
                 close(b.tip[2],coupon_surface(c,layer_id,b.tip[0],b.tip[1])),
                 where+"deposition leaves the configured curved layer");
            for(const auto* s:{&a,&b}) {
                need(close(slope(s->pose.pitch),-2*fraction*c.curvature_x*s->tip[0]) &&
                     close(slope(s->pose.roll),-2*fraction*c.curvature_y*s->tip[1]) && close(s->pose.lift,c.bed_lift),
                     where+"deposition pose does not match the surface normal");
            }
            if(b.path_id>0 || b.fill_id>0) {
                double mx=std::max(std::abs(c.x_min),std::abs(c.x_max)),my=std::max(std::abs(c.y_min),std::abs(c.y_max));
                double gs=std::hypot(2*c.curvature_x*mx,2*c.curvature_y*my);
                double depth=coupon_spacing(c,c.transition_layers?2:1,mx,my);
                need(std::isfinite(c.position_tolerance) && c.position_tolerance>0 && error<=c.position_tolerance &&
                     std::sqrt(2.0)*(c.bead_width/2+depth*gs+2*c.position_tolerance+radius+margin+c.bead_width/4)<=joint_radius,
                     where+"joined contact radius cannot cover configured tool/bounds");
                need(length<=c.bead_width/4+epsilon && (b.solid_role || std::abs(dx)<=epsilon || std::abs(dy)<=epsilon),
                     where+"joined material requires short axis-aligned cells");
            }
            if(!in_track) {
                if(b.path_id>0) need(b.path_id>max_path_id && b.leg_id==1 && !b.closing_leg,
                                    where+"invalid joined path start");
                track=++result.tracks; direction={dx/length,dy/length,0}; track_layer=layer; track_scale=b.volume_scale;
                path_id=b.path_id; leg_id=b.leg_id; max_path_id=std::max(max_path_id,path_id);
                wall_role=b.path_id>0 && b.wall_path_id==b.path_id; current_layer=layer_id; wall_legs.clear(); leg_start=a.tip;
                leg_length=0; previous_leg=0; first_leg=track; origin=a.tip; first_direction=direction;
                closing=b.closing_leg; closed_path=false;
            } else {
                need(close(layer,track_layer) && close(b.volume_scale,track_scale) && b.path_id==path_id &&
                     a.fill_id==b.fill_id && a.wall_path_id==b.wall_path_id && a.adjacent==b.adjacent,
                     where+"track layer or source flow change is unsupported");
                if(b.leg_id!=leg_id) {
                    finish_leg(a.tip,false);
                    need(path_id>0 && b.leg_id==leg_id+1 &&
                         std::abs(dx*direction[0]+dy*direction[1])<=epsilon*length,
                         where+"joined material requires consecutive right-angle legs");
                    previous_leg=track; corner=a.tip; track=++result.tracks;
                    direction={dx/length,dy/length,0}; leg_id=b.leg_id; closing=b.closing_leg; leg_length=0;
                    leg_start=a.tip;
                    need(!closing || leg_id>=4,where+"premature closing seam");
                }
                need(b.closing_leg==closing && dx*direction[0]+dy*direction[1]>0 &&
                     std::abs(dx*direction[1]-dy*direction[0])<=epsilon,
                     where+"track reversal/turn, layer or source flow change is unsupported");
            }
            leg_length+=length;
            double gx=fraction*c.curvature_x*(a.tip[0]+b.tip[0]),gy=fraction*c.curvature_y*(a.tip[1]+b.tip[1]);
            double midpoint_gap=coupon_spacing(c,layer_id,(a.tip[0]+b.tip[0])/2,(a.tip[1]+b.tip[1])/2);
            double estimate=b.volume_scale*c.bead_width*midpoint_gap*std::hypot(length,gx*dx+gy*dy)/std::sqrt(1+gx*gx+gy*gy);
            double grad_delta=fraction*std::hypot(2*c.curvature_x*dx,2*c.curvature_y*dy);
            double full_gradient=std::max(std::hypot(2*c.curvature_x*a.tip[0],2*c.curvature_y*a.tip[1]),
                                          std::hypot(2*c.curvature_x*b.tip[0],2*c.curvature_y*b.tip[1]));
            double delta_fraction=fraction-coupon_fraction(c,layer_id-1);
            double uncertainty=b.volume_scale*c.bead_width*(delta_fraction*full_gradient*length*length*std::sqrt(2.0)+
                gap_max*length*grad_delta*(1+std::sqrt(2.0)))/4;
            double volume=de*pi*square(c.filament_diameter)/4;
            need(std::isfinite(volume) && std::isfinite(uncertainty) &&
                 std::abs(volume-estimate)<=uncertainty+1e-9*std::max(1.0,estimate),where+"E disagrees with bead envelope");
        } else {
            if(in_track) finish_leg(a.tip,true);
            if(de<0) debt-=de;
            else if(de>0) {
                need(stationary && debt>0 && de<=debt+epsilon,where+"unmodeled priming/blob or moving recovery");
                debt=std::max(0.0,debt-de);
            }
        }
        need(std::isfinite(debt),where+"retraction ledger overflow");
        bool endpoint_departure=!deposit && departure && close(a.tip[0],last_tip[0]) && close(a.tip[1],last_tip[1]) &&
            close(b.tip[0],last_tip[0]) && close(b.tip[1],last_tip[1]) && a.tip[2]>=last_tip[2]-epsilon &&
            b.tip[2]>=a.tip[2]-epsilon && same_pose(a.pose,last_pose) && same_pose(b.pose,last_pose);
        if(!deposit && !endpoint_departure) departure=false;
        size_t contact_track=deposit?track:endpoint_departure?last_track:0;
        double sn=std::max(std::hypot(slope(a.pose.pitch),slope(a.pose.roll)),
                           std::hypot(slope(b.pose.pitch),slope(b.pose.roll)));
        need(std::isfinite(sn) && sn<=1+epsilon,where+"pose leaves supported slope domain");
        double zspread=radius*sn/std::sqrt(1+sn*sn);
        Bounds tip;
        for(size_t j=0;j<2;++j) {
            tip.minimum[j]=std::min(a.tip[j],b.tip[j])-error-radius-margin;
            tip.maximum[j]=std::max(a.tip[j],b.tip[j])+error+radius+margin;
        }
        tip.minimum[2]=min_z(c,a,b,deposit)-error-zspread-margin;
        tip.maximum[2]=std::max(a.tip[2],b.tip[2])+error+zspread+margin;
        std::vector<size_t> candidates;
        bins(tip,[&](const auto& key) {
            auto found=grid.find(key); if(found==grid.end()) return;
            for(size_t id:found->second) {
                spend();
                if(seen[id]!=i+1) {seen[id]=i+1; candidates.push_back(id);}
            }
        });
        for(size_t id:candidates) {
            spend(); ++result.candidate_pairs;
            const auto& old=history[id]; if(!overlap(tip,old.box)) continue;
            if(contact_track!=0 && old.track==contact_track) {++result.permitted_contact_pairs; continue;}
            if(contact_track && path_id>0 && old.track==previous_leg && near_joint(tip,corner) && near_joint(old.box,corner)) {
                ++result.permitted_contact_pairs; ++result.permitted_corner_pairs; continue;
            }
            if(contact_track && path_id>0 && (deposit?closing:closed_path) && old.track==first_leg &&
               near_joint(tip,origin) && near_joint(old.box,origin)) {
                ++result.permitted_contact_pairs; ++result.permitted_seam_pairs; continue;
            }
            if(active_fill && active_fill->wall>0 && old.wall_path==active_fill->wall &&
               ((old.track==active_fill->first.track && near_joint(tip,active_fill->first.point) && near_joint(old.box,active_fill->first.point)) ||
                (old.track==active_fill->last.track && near_joint(tip,active_fill->last.point) && near_joint(old.box,active_fill->last.point)))) {
                ++result.permitted_contact_pairs; ++result.permitted_wall_pairs; continue;
            }
            auto near_parallel=[&](const Vec3& start,const Vec3& finish) {
                Vec3 projection=start;
                const int along=active_fill->along;
                projection[along]=std::clamp((a.tip[along]+b.tip[along])/2,
                    std::min(start[along],finish[along]),std::max(start[along],finish[along]));
                return near_joint(tip,projection) && near_joint(old.box,projection);
            };
            if(active_fill && active_fill->adjacent && active_fill->neighbor>0 && active_fill->neighbor==old.track &&
               near_parallel(active_fill->neighbor_start,active_fill->neighbor_finish)) {
                ++result.permitted_contact_pairs; ++result.permitted_adjacent_pairs; continue;
            }
            bool side_contact=false;
            if(active_fill && active_fill->adjacent && old.wall_path==active_fill->wall)
                for(const auto& side:active_fill->sides) if(old.track==side.track && near_parallel(side.start,side.end)) side_contact=true;
            if(side_contact) {
                ++result.permitted_contact_pairs; ++result.permitted_wall_pairs; ++result.permitted_wall_side_pairs; continue;
            }
            throw std::invalid_argument(where+"tip clearance from prior material not established (track "+
                                        std::to_string(old.track)+", interval "+std::to_string(old.interval)+")");
        }
        if(deposit) {
            double gs=fraction*std::max(std::hypot(2*c.curvature_x*a.tip[0],2*c.curvature_y*a.tip[1]),
                                        std::hypot(2*c.curvature_x*b.tip[0],2*c.curvature_y*b.tip[1]));
            need(std::isfinite(gs) && gs<=1+epsilon,where+"bead leaves supported gradient domain");
            double pad=c.bead_width/2+gap_max*gs+error;
            Bounds bead;
            for(size_t j=0;j<2;++j) {
                bead.minimum[j]=std::min(a.tip[j],b.tip[j])-pad;
                bead.maximum[j]=std::max(a.tip[j],b.tip[j])+pad;
            }
            bead.minimum[2]=min_z(c,a,b,true)-gap_max-c.bead_width*gs/2-error;
            bead.maximum[2]=std::max(a.tip[2],b.tip[2])+c.bead_width*gs/2+error;
            finite(bead);
            need(history.size()<100000,"material history size exhausted");
            size_t id=history.size(); history.push_back({bead,track,i,wall_role?path_id:0}); seen.push_back(0);
            result.deposited_material.push_back({bead.minimum,bead.maximum,layer_id});
            bins(bead,[&](const auto& key) {grid[key].push_back(id);});
            ++result.deposited_cells;
            in_track=true; departure=true; last_track=track; last_tip=b.tip; last_pose=b.pose;
        } else in_track=false;
    }
    if(in_track) finish_leg(motion.frames.back().source.tip,true);
    result.retraction_debt=debt;
    return result;
}
MaterialResult check_material(const CouponConfig& c,const CouponResult& motion,double radius,double margin,size_t budget) {
    return material_impl(c,motion,radius,margin,budget,nullptr);
}
MaterialResult detail::check_material_continuation(const CouponConfig& c,const CouponResult& motion,double radius,double margin,
                                                 size_t budget,const MaterialContinuation& prior) {
    return material_impl(c,motion,radius,margin,budget,&prior);
}
}
