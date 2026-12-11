#pragma once
#include "bed.hpp"

namespace kinexis {
struct CouponConfig {
    double curvature_x, curvature_y;
    double x_min, x_max, y_min, y_max;
    int rows, layers;
    double layer_height, bead_width, filament_diameter;
    double bed_lift, clearance_z, clearance_margin, retract;
    double print_speed, travel_speed;
    double position_tolerance, alignment_tolerance_deg, pose_step_deg, volume_error_per_mm;
    int point_budget;
    double substrate_thickness=0;
    int transition_layers=0;
    double minimum_layer_gap=0,maximum_layer_gap=0;
    size_t material_work_budget=2000000;
};
struct CouponResult {
    std::vector<Sample> samples;
    std::vector<Frame> frames;
    // One incoming segment bound per frame; first frame has bound zero.
    std::vector<double> position_bounds;
    double volume=0, volume_error_bound=0, max_position_error_bound=0;
    double max_alignment_error_bound_deg=0, travel_clearance_lower_bound=0;
    double deposited_filament=0;
    double minimum_interlayer_gap=0,maximum_interlayer_gap=0;
};
// Bed-local planar straight path, with constant relative flow within the path.
struct CouponTrack {
    std::array<double,2> start,end;
    double volume_scale=1;
    // Continue deposition from the preceding leg; optionally close this path.
    bool join_previous=false,close_loop=false;
    // A completed rectangular wall, or an independent infill leg contacting it.
    bool wall=false,wall_contact=false;
    bool adjacent=false;
    int solid_role=0; // 1: solid, 2: top solid, 3: native 100%-density internal infill.
    double source_width=0;
    // Native MultiPath provenance for geometry inspection; motion rejects it
    // until chronological adaptive contact validation is implemented.
    int adaptive_part=0;
    // One-based segment within its native part; zero on non-adaptive paths.
    int adaptive_segment=0;
};
using CouponLayers=std::vector<std::vector<CouponTrack>>;
// Full centerline coverage by contracted native-width planar strips; no end caps.
bool solid_centerline_supported(const CouponConfig& config,const CouponTrack& upper,
                                const std::vector<CouponTrack>& lower);
// Arbitrary straight upper segment against eligible independent planar strips.
// Does not establish that the supplied strips have actually been deposited.
bool planar_strip_centerline_supported(const CouponConfig& config,
    const std::array<double,2>& start,const std::array<double,2>& end,
    const std::vector<CouponTrack>& lower);
double coupon_fraction(const CouponConfig& config,int layer);
double coupon_surface(const CouponConfig& config,int layer,double x,double y);
double coupon_spacing(const CouponConfig& config,int layer,double x,double y);
int coupon_layer(const CouponConfig& config,const Sample& sample);
double coupon_minimum_z(const CouponConfig& config,const Sample& a,const Sample& b);
CouponConfig read_coupon(const std::string& path);
CouponResult make_coupon(const Machine& machine,const CouponConfig& config);
CouponResult make_coupon(const Machine& machine,const CouponConfig& config,
                         const std::vector<CouponTrack>& tracks);
// Ordinary upper centerlines require one collinear preceding path; solid lanes
// require full coverage by contracted preceding-layer native-width strips.
// This is a virtual path-support gate, not physical bead coverage validation.
CouponResult make_coupon_layers(const Machine& machine,const CouponConfig& config,
                                const CouponLayers& layers);
}
