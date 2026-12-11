#pragma once
#include "coupon.hpp"

namespace kinexis {
struct CompletedSolidLane {
    CouponTrack source;
    int layer=0,fill_id=0;
    double completed_time=0;
    int adaptive_part=0,adaptive_segment=0,path_id=0,leg_id=0;
};
struct DepositedMaterialCell {
    Vec3 minimum,maximum;
    int layer=0;
};
// Internal continuation state from a successfully checked predecessor. Public
// adaptive orchestration revalidates that predecessor before using this state.
struct MaterialContinuation {
    std::vector<DepositedMaterialCell> cells;
    std::vector<CompletedSolidLane> completed;
    size_t work=0;
    double retraction_debt=0;
};
struct MaterialResult {
    size_t intervals_checked=0, deposited_cells=0, tracks=0;
    size_t candidate_pairs=0, permitted_contact_pairs=0, work=0;
    size_t permitted_corner_pairs=0,permitted_seam_pairs=0;
    size_t permitted_wall_pairs=0;
    size_t permitted_adjacent_pairs=0;
    size_t permitted_wall_side_pairs=0;
    size_t solid_strip_support_checks=0;
    // Published only after the complete material replay succeeds. A lane enters
    // on departure from deposition, never from a future/unfinished run.
    std::vector<CompletedSolidLane> completed_solid_lanes;
    std::vector<DepositedMaterialCell> deposited_material;
    double retraction_debt=0;
};
// Generated quadratic-coupon trajectories only. Bounded local-tangent beads,
// chronological insertion, straight legs and bounded orthogonal joints/seams.
MaterialResult check_material(const CouponConfig& coupon,const CouponResult& motion,
                              double tip_radius,double separation_margin,
                              size_t work_budget=2000000);
namespace detail {
MaterialResult check_material_continuation(const CouponConfig& coupon,const CouponResult& motion,
    double tip_radius,double separation_margin,size_t work_budget,const MaterialContinuation& prior);
}
}
