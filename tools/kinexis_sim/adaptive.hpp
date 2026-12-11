#pragma once
#include "coupon.hpp"

namespace kinexis {
struct AdaptiveChain {
    std::vector<CouponTrack> legs;
    // Pairwise permission candidates, not collision exemptions: 1 local, 2 lateral.
    std::vector<std::vector<unsigned char>> contacts;
};
AdaptiveChain check_adaptive_chain(const CouponConfig& config,const std::vector<CouponTrack>& legs);
// Source planning gate against the immediately preceding supplied layer.
// No assertion about completed deposition or chronological contact is made.
size_t check_adaptive_source_support(const CouponConfig& config,const std::vector<CouponTrack>& legs,
    int layer,const std::vector<CouponTrack>& preceding,int preceding_layer);
// Deposition-only replay: an initial anchor followed by extrusion samples.
// Checks source fidelity, not support, contact, machine rates or export safety.
size_t check_adaptive_replay(const CouponConfig& config,const std::vector<CouponTrack>& legs,
                             const std::vector<Sample>& samples);
// Replays the supplied prior material history before using completed layer-1
// lanes. History must end before the adaptive anchor; no contact is authorized.
size_t check_adaptive_completed_support(const CouponConfig& config,const std::vector<CouponTrack>& legs,
    const std::vector<Sample>& samples,const CouponResult& history,double tip_radius,
    double separation_margin,size_t work_budget=2000000);
struct AdaptiveContactResult {
    size_t intervals=0,candidate_pairs=0,same_leg_pairs=0,local_pairs=0,neighbor_pairs=0,work=0;
    size_t landing_intervals=0,departure_intervals=0;
};
// Deposition span only. Uses actual prior bead boxes and chronological adaptive
// cells; grants no landing/departure, tool-body or machine-rate acceptance.
AdaptiveContactResult check_adaptive_contacts(const CouponConfig& config,const std::vector<CouponTrack>& legs,
    const std::vector<Sample>& samples,const CouponResult& history,double tip_radius,
    double separation_margin,size_t work_budget=2000000);
// Includes bounded vertical landing and retract/lift departure. Shared endpoints
// appear in both phase vectors; all contact and support checks remain mandatory.
// Replays combined machine limits/rates; no tool-body or firmware acceptance.
AdaptiveContactResult check_adaptive_sequence(const Machine& machine,const CouponConfig& config,const std::vector<CouponTrack>& legs,
    const std::vector<Sample>& landing,const std::vector<Sample>& deposition,const std::vector<Sample>& departure,
    const CouponResult& history,double tip_radius,double separation_margin,size_t work_budget=2000000);
struct AdaptiveSequence {
    CouponResult history,combined;
    std::vector<Sample> landing,deposition,departure;
    AdaptiveContactResult checked;
    size_t top_source_support_checks=0;
};
// Bounded diagnostic planner; does not export firmware or deposit the top layer.
AdaptiveSequence plan_adaptive_sequence(const Machine& machine,const CouponConfig& config,
    const CouponLayers& layers,double tip_radius,double separation_margin);
}
