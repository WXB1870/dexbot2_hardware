#pragma once
#include "ipc_protocol.hpp"
#include <fstream>
#include <string>
#include <algorithm>
#include <cstdio>

namespace robot_ipc {
constexpr uint16_t POS_HAND=0x22, IMP_HAND=0x33, FORCE_HAND=0x44;
struct HoldAxis {
    int zero{}, contact{}, stop{}, lead_cdeg{}, resume{};
};
struct HoldProfile {
    std::array<HoldAxis,30> axis{};
    std::array<int,10> cutoff{};
    uint16_t mode=IMP_HAND;
    int plan_ms{};
    bool valid{};
    bool read(std::istream& in) {
        valid=false;
        cutoff.fill(0);
        plan_ms=0;
        std::string name;
        if(!(in>>name)) return false;
        if(mode==FORCE_HAND || mode==POS_HAND){
            if(name!=(mode==FORCE_HAND?"DEXHAND_FORCE_V1":"DEXHAND_POSITION_V1") ||
               !(in>>plan_ms) || plan_ms<(mode==POS_HAND?1:0) || plan_ms>65535) return false;
        }else return false;
        for(int j=0;j<30;++j){
            auto& a=axis[j]; a={};
            if(mode==FORCE_HAND && j%3==0){
                auto& v=cutoff[j/3];
                if(!(in>>name>>v) || name!="finger" || v<1 || v>4096) return false;
            }
            if(!(in>>name) || name!=NAMES[18+j]) return false;
            if(!(in>>a.zero) || a.zero<0 || a.zero>4096) return false;
            if(mode==FORCE_HAND && (!(in>>a.resume)||a.resume<0)) return false;
            if(!(in>>a.contact>>a.stop>>a.lead_cdeg)||a.contact<=a.resume||
               a.contact>=a.stop||a.stop>std::max(a.zero,4096-a.zero)||
               a.lead_cdeg<=0||a.lead_cdeg>=150) return false;
        }
        in>>std::ws;
        valid=in.eof() && !in.bad();
        return valid;
    }
};
inline unsigned mode_bit(unsigned code) noexcept {
    return code==POS_HAND?1u:code==IMP_HAND?2u:code==FORCE_HAND?4u:0u;
}
struct HandProfiles {
    HoldProfile position{},impedance{},force{},none{};
    unsigned mask{};
    const HoldProfile& get(unsigned code) const noexcept {
        switch(code){
            case POS_HAND:return position;
            case IMP_HAND:return impedance;
            case FORCE_HAND:return force;
            default:return none;
        }
    }
    bool load(const std::string& directory) {
        // 0x33 uses the firmware defaults, even if old profile files exist.
        impedance={};
        impedance.valid=true;
        mask=mode_bit(IMP_HAND);
        auto load_one=[&](HoldProfile& p,uint16_t mode,const char* name){
            p={}; p.mode=mode;
            const auto path=directory+"/"+name+".profile";
            std::ifstream in(path);
            if(!in) return;
            if(p.read(in)) mask|=mode_bit(mode);
            else fprintf(stderr,"V18 0x%02X 未提供有效标定 %s，该模式禁用。\n",mode,path.c_str());
        };
        load_one(position,POS_HAND,"position");

        load_one(force,FORCE_HAND,"force");
        return mask!=0;
    }
};
using Effort = std::array<int16_t,30>;
}
