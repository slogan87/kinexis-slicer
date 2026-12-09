#include "adaptive.hpp"
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
int checks=0;
void check(bool value,const char* why) {++checks; if(!value) throw std::runtime_error(why);}
void rejects(const std::function<void()>& run) {
    bool rejected=false;
    try {run();} catch(const std::invalid_argument&) {rejected=true;}
    check(rejected,"malformed adaptive chain accepted");
}
}
int main() {
    using namespace kinexis;
    try {
        auto c=read_coupon(std::string(FIXTURE_DIR)+"/solid-volume-coupon.cfg");
        // Rounded coordinates recorded from native Ensuring output. The native
        // integration separately checks the original scaled coordinates/flow.
        const std::vector<std::array<double,2>> points={
            {3.91574,-1.91573},{-3.91573,-1.91573},{-3.83146,-1.66292},
            {3.83146,-1.66292},{3.83146,-1.32584},{-3.83146,-1.32584},
            {-3.83146,-.988761},{3.83146,-.988761},{3.83146,-.651682},
            {-3.83146,-.651682},{-3.83146,-.314603},{3.83146,-.314603},
            {3.83146,.022476},{-3.83146,.022476},{-3.83146,.359555},
            {3.83146,.359555},{3.83146,.696634},{-3.83146,.696634},
            {-3.83146,1.03371},{3.83146,1.03371},{3.83146,1.37079},
            {-3.83146,1.37079},{-3.83146,1.70787},{3.83146,1.70787},
            {3.85394,1.85394},{-3.85394,1.85394}};
        std::vector<CouponTrack> legs;
        for(size_t i=1;i<points.size();++i) {
            int part=i<=2?1:(i<=23?2:3);
            double width=part==2?.379999:.38292;
            legs.push_back({points[i-1],points[i],(width-(1-3.14159265358979323846/4)*c.layer_height)/c.bead_width,
                            i>1,false,false,false,false,1,width,part});
        }
        auto result=check_adaptive_chain(c,legs);
        check(result.legs.size()==25,"lost native segments");
        check(result.contacts.size()==25,"incomplete contact matrix");
        for(size_t i=0;i<legs.size();++i) {
            check(result.legs[i].start==legs[i].start && result.legs[i].end==legs[i].end &&
                  result.legs[i].source_width==legs[i].source_width && result.legs[i].volume_scale==legs[i].volume_scale &&
                  result.legs[i].adaptive_part==legs[i].adaptive_part,"geometry or provenance changed");
            for(size_t j=i;j<legs.size();++j) check(result.contacts[i][j]==0,"future/self contact authorized");
        }
        check((result.contacts[1][0]&1)!=0,"lost immediate connector candidate");
        check((result.contacts[2][0]&2)!=0,"lost neighboring lane candidate");
        check(result.contacts[6][0]==0,"non-neighboring lane received blanket permission");
        auto bad=[&](const std::function<void(std::vector<CouponTrack>&)>& mutate) {
            auto copy=legs; mutate(copy); rejects([&]{check_adaptive_chain(c,copy);});
        };
        bad([](auto& x){x[2].start[0]+=.001;});
        bad([](auto& x){x[0].adaptive_part=2;});
        bad([](auto& x){x[2].adaptive_part=3;});
        bad([](auto& x){x[3].adaptive_part=1;});
        bad([](auto& x){x[3].source_width+=.001;});
        bad([](auto& x){x[3].volume_scale+=.001;});
        bad([](auto& x){x[0].source_width=.5;});
        bad([](auto& x){x[0].source_width=.2;});
        bad([](auto& x){x[0].end=x[0].start;});
        bad([](auto& x){x[0].start[0]=std::numeric_limits<double>::quiet_NaN();});
        bad([](auto& x){x[0].volume_scale=std::numeric_limits<double>::infinity();});
        bad([](auto& x){x[0].join_previous=true;});
        bad([](auto& x){x[1].join_previous=false;});
        bad([](auto& x){x[1].solid_role=3;});
        bad([](auto& x){x[1].adjacent=true;});
        bad([](auto& x){x[1].wall=true;});
        bad([](auto& x){x[1].close_loop=true;});
        bad([](auto& x){std::swap(x[0].start,x[0].end);x[1].start=x[0].end;});
        bad([](auto& x){x[3].end[1]=x[4].start[1]=x[2].start[1];});
        bad([](auto& x){x[2].end[1]+=.001;x[3].start=x[2].end;});
        bad([](auto& x){x[2].start[0]-=.3;x[1].end=x[2].start;});
        bad([](auto& x){x.resize(2);});
        bad([](auto& x){x.resize(101,x.back());});
        for(int layers:{1,2,4}) {auto copy=c;copy.layers=layers;rejects([&]{check_adaptive_chain(copy,legs);});}
        auto curved=c;curved.curvature_x=.001;rejects([&]{check_adaptive_chain(curved,legs);});
        auto invalid=c;invalid.layer_height=0;rejects([&]{check_adaptive_chain(invalid,legs);});
        // Geometry validation alone must never enable motion production.
        auto m=read_machine(std::string(FIXTURE_DIR)+"/virtual-bed.machine");
        rejects([&]{make_coupon_layers(m,c,{legs,legs,legs});});
        std::cout<<checks<<" adaptive geometry checks passed\n";
        return 0;
    } catch(const std::exception& e) {std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
