#pragma once
#include "hand_position_pose.hpp"
#include "hold_profile.hpp"

namespace robot_ipc {
// Keep ABI5 layouts. Bit 63 selects the streaming protocol for the session.
// Bits 62..55 carry the requested vendor code. Bits 54..10 count samples. Bits 9..2 are trigger depth (0..255). Bit 1 leases a grasp. Bit 0 requests recovery after a short stop.
constexpr uint64_t STREAM = uint64_t{1} << 63;
constexpr uint64_t STREAM_TAG = 0x48414e4455503500ULL;
inline unsigned supported_modes(const Region& r) noexcept {
    return (r.reserved[1]&~7ULL)==STREAM_TAG ? r.reserved[1]&7 : 0;
}
inline bool streaming_available(const Region& r) noexcept { return supported_modes(r)!=0; }
inline unsigned requested_mode(const std::array<uint64_t,2>& ids) noexcept {
    unsigned mode=0;
    for(auto id:ids) if(id){
        const unsigned code=(id>>55)&255u;
        if(!(id&STREAM)||!mode_bit(code)||(mode && mode!=code)) return 0;
        mode=code;
    }
    return mode;
}
inline int readback(const Feedback& fb,int h) noexcept {
    const auto code=fb.mode[18+15*h];
    if(code>0xffffu) return -1;
    for(int f=1;f<5;++f) if(fb.mode[18+15*h+3*f]!=code) return -1;
    return static_cast<int>(code);
}

class HandDriver : public HandPositionPose {
    struct Side {
        uint64_t since{}, updated{}, moved{}, fresh_at{}, lag_since{}, changed{};
        uint16_t frame{};
        unsigned echoes{};
        bool failed{}, holding{}, isolated{}, disabled_ack{};
        HandResult previous_result{HandResult::None};
        const char* issue{};
        uint64_t lease{}, inside_since{}, progress_at{};
        double best_error{};
        std::array<bool,5> contact{};
        std::array<double,15> cap{};
        std::array<unsigned,5> unloaded{};
        std::array<double,15> request{}, anchor{};
    };
    std::array<Side,2> side{};
    bool streaming = false;
    uint16_t selected=IMP_HAND;
    void stop(int h, uint64_t now, HandResult r) noexcept {
        phase[h]=HandPhase::Stopping;
        result[h]=r;
        side[h].since=now;
        if(!side[h].isolated) side[h].disabled_ack=false;
        side[h].lease=0;
        side[h].holding=false;
        side[h].failed=r!=HandResult::Reached;
    }
    // V18 shared-flexion pose. Yaw is measured/latched on the right.
    // Check the final flexion request as well as tracking error: a quiet
    // intermediate waypoint during an input gap is not an open hand.
    void check_open(int h,uint64_t now,const std::array<double,N>& q,bool fresh) noexcept {
        auto& s=side[h];
        constexpr uint64_t NS=1000000000ULL;
        constexpr double thumb=2., finger=4.; // deg, offline settings
        bool terminal=true;
        double excess=0.;
        for(int j=0;j<15;++j){
            if(j%3==2) continue; // yaw is not grip flexion
            const double home=j<3 ? 1.5 : (j%3==0 ? 1.38 : .53);
            if(std::abs(s.request[j]/RAD-home)>.005)
                terminal=false;
            const double limit=j<3 ? thumb : finger;
            excess=std::max(excess,std::abs(q[18+15*h+j]-s.request[j])/RAD-limit);
        }
        const bool near=terminal && excess<=1e-9;
        if(fresh){
            if(!near) s.inside_since=0;
            else if(!s.inside_since) s.inside_since=now;
            if(!s.progress_at || excess<=s.best_error-.1){
                s.progress_at=now;
                s.best_error=excess;
            }
            if(near && now-s.changed>=600000000ULL && now-s.inside_since>=100000000ULL){
                stop(h,now,HandResult::Reached);
                return;
            }
        }
        const bool stalled=s.progress_at && now-s.progress_at>=1200000000ULL;
        if(now-s.since>=8*NS || (now-s.since>=4*NS && stalled && !near))
            stop(h,now,HandResult::Timeout);
    }
    // Only the per-hand PDO outputs are inhibited. The existing StoppedShort
    // receipt blocks held targets until a distinct recovery/open request.
    void isolate(int h,uint64_t now,const char* why,bool standby) noexcept {
        auto& s=side[h];
        if(s.isolated) return;
        s.disabled_ack=standby && !enabled(h) && phase[h]!=HandPhase::Stopping;
        s.previous_result=phase[h]==HandPhase::Done ? result[h] : HandResult::None;
        s.isolated=true; s.issue=why;
        // Keep the original standby deadline if already disabling.
        stop(h,phase[h]==HandPhase::Stopping ? s.since : now,HandResult::StoppedShort);
    }
public:
    bool manages_feedback() const noexcept { return streaming && selected==IMP_HAND; }
    unsigned isolated_mask() const noexcept {
        return unsigned(side[0].isolated) | (unsigned(side[1].isolated)<<1);
    }
    const char* issue(int h) const noexcept { return side[h].issue; }
    void publish(Feedback& f) const noexcept {
        HandPositionPose::publish(f);
        for(int h=0;h<2;++h) if(side[h].holding) f.hand_phase[h]=5;
    }
    uint16_t run_mode() const noexcept { return streaming ? selected : MODE; }
    Error step(uint64_t now,const Command& c,const std::array<double,N>& q,
               const std::array<uint16_t,10>& modes,const std::array<uint16_t,2>& frames,
               const HoldProfile& profile={},const Effort& effort={},unsigned faults=0) noexcept {
        const auto& ids=c.hand_action;
        if(((ids[0]|ids[1])&STREAM) && requested_mode(ids)!=profile.mode) return Error::Invalid;
        if (!streaming) {
            if (!faults && !((ids[0]|ids[1])&STREAM)) return HandPositionPose::step(now,c,q,modes,frames);
            if (action[0] || action[1] || c.arm_mode!=2) return Error::Invalid;
            if(!profile.valid) return Error::Invalid;
            streaming=true;
            selected=profile.mode; plan_ms=profile.plan_ms;
            for(int h=0;h<2;++h) {
                side[h].fresh_at=now;
                side[h].frame=frames[h];
                std::copy_n(q.begin()+18+15*h,15,target[h].begin());
            }
        }
        if(!profile.valid || profile.mode!=selected) return Error::Invalid;
        for(int h=0;h<2;++h) {
            auto& s=side[h];
            const int off=18+15*h;
            const bool fresh=frames[h]!=s.frame;
            if(now<s.fresh_at) return reject("手部时钟倒退",off,Error::Feedback,true);
            const bool stale=now-s.fresh_at>100000000ULL;
            if(fresh){s.frame=frames[h]; s.fresh_at=now;}
            bool standby=true,position=true;
            const char* bad=nullptr;
            if(stale) bad="整手反馈超时";
            if(faults & (1u<<h)) bad="手指故障状态";
            for(int f=0;f<5;++f){
                const auto m=modes[5*h+f];
                if(m && m!=run_mode()) bad="手指模式异常";
                standby &= !m; position &= m==run_mode();
            }
            for(int j=0;j<15;++j){
                const auto& a=profile.axis[h*15+j];
                if(!std::isfinite(q[off+j]) || (selected!=IMP_HAND && std::abs(q[off+j]-target[h][j])>6*RAD))
                    return reject("手指超出反馈窗口",off+j);
                if(effort[h*15+j]<0 || effort[h*15+j]>4096) bad="手指反馈值越界";
                if(selected!=IMP_HAND && std::abs(int(effort[h*15+j])-a.zero)>=a.stop)
                    return reject("手指原始力矩超限",off+j);
            }
            const bool invalid=(ids[h] && !(ids[h]&STREAM)) ||
                bool(ids[h]&2)!=bool((ids[h]>>2)&255) || ids[h]<action[h] ||
                (ids[h] && ids[h]==action[h] &&
                 !std::equal(s.request.begin(),s.request.end(),c.position.begin()+off));
            if(!enabled(h) && phase[h]!=HandPhase::Stopping && !standby) bad="闲置手指模式异常";
            if(enabled(h) && phase[h]!=HandPhase::Arming && !position) bad="运动中手指模式不匹配";
            const bool arm_timeout=phase[h]==HandPhase::Arming && now-s.since>1500000000ULL;
            if(arm_timeout) bad="手指模式确认超时";
            if(invalid || bad){
                if(selected!=IMP_HAND) return reject(bad ? bad : "手部指令异常",off,
                    invalid ? Error::Invalid : arm_timeout ? Error::ModeTimeout : Error::Feedback,true);
                isolate(h,now,bad ? bad : "手部指令异常",standby);
            }
            if(phase[h]==HandPhase::Stopping){
                // A mode read before the disable output cannot acknowledge it.
                if(!s.disabled_ack && now-s.since>500000000ULL)
                    return reject("整手待机超时",off,Error::ModeTimeout,true);
                if(s.disabled_ack && fresh && !standby)
                    return reject("禁用后手指重新使能",off,Error::Feedback,true);
                if(now>s.since && fresh && standby) s.disabled_ack=true;
                if(fresh && standby && !bad && !invalid && s.disabled_ack){
                    // Reject, never execute, a target queued while isolated.
                    if(s.isolated && ids[h]>action[h]){
                        action[h]=ids[h];
                        std::copy_n(c.position.begin()+off,15,s.request.begin());
                    }else if(s.isolated && s.previous_result!=HandResult::None){
                        result[h]=s.previous_result;
                        s.failed=result[h]!=HandResult::Reached;
                    }
                    phase[h]=action[h] ? HandPhase::Done : HandPhase::Idle;
                    if(!action[h]){result[h]=HandResult::None;s.failed=false;}
                    s.isolated=false;
                }
                continue;
            }
            if(s.lease && now-s.lease>=TIMEOUT_NS){
                stop(h,now,HandResult::StoppedShort);continue;
            }
            if(ids[h]!=action[h] && c.arm_mode==2){
                if(s.failed && (!(ids[h]&1) || (selected==IMP_HAND && (ids[h]&2)))) continue;
                if(!enabled(h)){
                    phase[h]=HandPhase::Arming;
                    result[h]=HandResult::None;
                    s.since=now; s.echoes=0; s.failed=false; s.lag_since=0;
                    s.progress_at=s.inside_since=0;
                    for(int j=0;j<15;++j)
                        target[h][j]=std::clamp(q[off+j],(j%3==2?-15.:0.)*RAD,
                                                 (j%3==0?60.:j%3==1?75.:15.)*RAD);
                }
                const bool held=ids[h]&2;
                if(!held || !s.lease) s.contact.fill(false);
                if(!std::equal(s.request.begin(),s.request.end(),c.position.begin()+off) ||
                   bool(s.lease)!=held) {
                    if(s.holding || (selected==IMP_HAND && s.lease && !held)) s.since=now;
                    s.holding=false;
                    s.changed=now;
                    s.progress_at=s.inside_since=0;
                }
                s.lease=held ? now : 0;

                action[h]=ids[h];
                std::copy_n(c.position.begin()+off,15,s.request.begin());
            }
            if(!enabled(h)) continue;
            if(c.arm_mode!=2){stop(h,now,HandResult::StoppedShort);continue;}
            if(phase[h]==HandPhase::Arming){
                if(!position) s.echoes=0;
                else if(fresh) ++s.echoes;
                if(s.echoes<20) continue;
                phase[h]=HandPhase::Moving;
                s.since=s.moved=now; s.updated=now;
                std::copy_n(q.begin()+off,15,s.anchor.begin());
            }
            if(!position) return reject("运动中手指模式不匹配",off);
            if(selected==IMP_HAND){
                // Orin already shapes the trigger trajectory. A loaded finger
                // can remain away from equilibrium throughout a valid lease.
                if(fresh) target[h]=s.request;
                if(s.lease){
                    s.holding=now-s.changed>=600000000ULL;
                }else{
                    check_open(h,now,q,fresh);
                }
                continue;
            }
            // Preserve the four-second motion deadline. A stationary grasp
            // has a separate, input-renewed lease and independent load limits.
            if(!s.holding && now-s.since>=4000000000ULL){
                bool near=true;
                for(int j=0;j<15;++j)
                    near &= std::abs(q[off+j]-(s.contact[j/3]?s.cap[j]:s.request[j]))<1.5*RAD;
                if(!near){stop(h,now,HandResult::Timeout);continue;}
                if(!s.lease){stop(h,now,HandResult::Reached);continue;}
                s.holding=true;
            }
            if(!fresh || now-s.updated<20000000ULL) continue;
            s.updated=now;
            // Anchor the contact envelope to the first measured pose.
            for(int f=0;f<5 && s.lease;++f) {
                if(s.contact[f]){
                    if(selected!=FORCE_HAND) continue;
                    bool free=true;
                    for(int k=f*3;k<f*3+3;++k){
                        const auto& a=profile.axis[h*15+k];
                        free &= std::abs(int(effort[h*15+k])-a.zero)<=a.resume;
                        free &= std::abs(q[off+k]-target[h][k])<=.3*RAD;
                    }
                    s.unloaded[f]=free ? s.unloaded[f]+1 : 0;
                    if(s.unloaded[f]<3) continue;
                    s.contact[f]=false;
                }
                for(int j=3*f;j<3*f+2;++j) {
                    const auto& a=profile.axis[h*15+j];
                    if(std::abs(int(effort[h*15+j])-a.zero)<a.contact ||
                       target[h][j]<=q[off+j] || s.request[j]<target[h][j]) continue;
                    s.contact[f]=true; s.unloaded[f]=0;
                    for(int k=3*f;k<3*f+3;++k) {
                        const double lead=profile.axis[h*15+k].lead_cdeg*.01*RAD;
                        s.cap[k]=k%3==2 ? target[h][k] : std::min(target[h][k],q[off+k]+lead);
                    }
                    break;
                }
            }
            bool reached=true,lag=false;
            for(int j=0;j<15;++j){
                double x=q[off+j], goal=s.request[j];
                if(s.contact[j/3]){
                    if(j%3==2) goal=s.cap[j];
                    else goal=std::min(goal,s.cap[j]);
                }
                const double desired=goal;
                if(std::abs(x-s.anchor[j])>.3*RAD){s.moved=now;s.anchor[j]=x;}
                // Keep the measured per-hand thumb clearance gate in RT too.
                if(j<2 && goal>x && goal>1.5*RAD &&
                   (q[off+4]+q[off+7]+q[off+10]+q[off+13])*.25<20*RAD) goal=target[h][j];
                const double gap=target[h][j]-x;
                lag |= std::abs(gap)>=1.5*RAD;
                const double change=std::clamp(goal-target[h][j],-.5*RAD,.5*RAD);
                if(std::abs(gap+change)<=2.*RAD || gap*change<0)
                    target[h][j]+=change;
                reached &= std::abs(desired-x)<1.5*RAD &&
                           std::abs(target[h][j]-desired)<1e-8;
            }
            if(!reached && s.holding){s.holding=false;s.since=now;}
            if(!lag) s.lag_since=0;
            else if(!s.lag_since) s.lag_since=now;
            if(s.lag_since && now-s.lag_since>=150000000ULL)
                stop(h,now,HandResult::StoppedShort);
            else if(reached && now-std::max(s.moved,s.changed)>=600000000ULL)
            {
                if(s.lease) s.holding=true;
                else stop(h,now,HandResult::Reached);
            }
        }
        return Error::None;
    }
};
}
