#pragma once
#include "coupon.hpp"

// Restricted native source; preserve all entities in order or reject the layout.
kinexis::CouponLayers object_layers(const kinexis::CouponConfig& config,
                                    bool perimeters,bool alternate,bool taper,const std::string& stl_path="",bool outline=false,bool joined=false,bool mixed=false,bool dense=false,bool solid=false,bool solid_stack=false,bool solid_volume=false,bool adaptive=false,bool adaptive_check=false);
