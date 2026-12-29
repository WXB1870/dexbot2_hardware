#pragma once
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
#include "hand_position_pose.hpp"

namespace robot_ipc {
// Single writer. Retain the fault-cycle values before shutdown feedback overwrites
// them. Only called on stop; rendering and file access happen after ec_close.
struct StopRecord {
    const char *source = nullptr;
    Error error{};
    uint64_t cycle{}, sample{};
    std::array<uint64_t,N> status{}, mode{};
    std::array<double,N> actual{};
    HandPositionPose pose{};
    void capture(const char *where, Error code, const Feedback& f, const std::array<double,N>& q,
                 const HandPositionPose& hand, uint64_t accepted) noexcept {
        if (source) return;
        source = where; error = code; cycle = f.cycle_count; sample = accepted;
        status = f.status; mode = f.mode; actual = q; pose = hand;
    }
    void report(FILE *out, const char *detail) const {
        if (!source) return;
        fprintf(out, "V18 RT 首次停止 error=%llu source=%s last_published_cycle=%llu accepted=%llu\n",
                (unsigned long long)error, source, (unsigned long long)cycle, (unsigned long long)sample);
        if (*detail) fprintf(out,"Hand stop cause: %s\n",detail);
        if (pose.reason) fprintf(out,"Hand check: %s %s\n",pose.reason,
                pose.whole_hand ? (pose.axis==18?"left":"right") : NAMES[pose.axis]);
        for (int h=0;h<2;h++) {
            fprintf(out,"%s action=%llu phase=%llu\n",h?"right":"left",
                    (unsigned long long)pose.action[h],(unsigned long long)pose.phase[h]);
            for (int f=0;f<5;f++) {
                int i=18+h*15+f*3;
                fprintf(out,"%s state=0x%04llx mode=0x%04llx deg=%.2f/%.2f/%.2f\n",
                        NAMES[i],(unsigned long long)status[i],(unsigned long long)mode[i],
                        actual[i]/RAD,actual[i+1]/RAD,actual[i+2]/RAD);
            }
        }
        for(int i=0;i<18;i++)
            fprintf(out,"%s status=0x%04llx mode=%llu deg=%.3f\n",NAMES[i],
                    (unsigned long long)status[i],(unsigned long long)mode[i],actual[i]/RAD);
    }
    void finish(const char *detail) const {
        if (!source) return;
        report(stderr,detail);
        char path[]="/var/tmp/v18-stop-XXXXXX";
        const int fd=mkstemp(path);
        if (fd<0) { perror("V18 stop log"); return; }
        FILE *out=fdopen(fd,"w");
        if (!out) { close(fd); unlink(path); perror("V18 fdopen"); return; }
        report(out,detail);
        const bool failed=ferror(out) || fflush(out)!=0;
        const char *owner=getenv("SUDO_UID");
        if (owner && geteuid()==0) {
            char *end=nullptr;
            const auto uid=strtoul(owner,&end,10);
            if (*owner && !*end && uid<UINT32_MAX && fchown(fd,uid_t(uid),gid_t(-1))!=0)
                perror("V18 stop log owner");
        }
        if (fclose(out)!=0 || failed) fprintf(stderr,"V18 停机记录未完整保存 %s\n",path);
        else fprintf(stderr,"V18 停机记录 %s\n",path);
    }
};
}
