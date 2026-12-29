#pragma once
#include "ipc_protocol.hpp"
#include <cerrno>
#include <cstdlib>
#include <fcntl.h>
#include <stdexcept>
#include <string>
#include <sys/mman.h>
#include <sys/random.h>
#include <sys/stat.h>
#include <unistd.h>

namespace robot_ipc {
inline uint64_t new_token() {
    uint64_t token{};
    if (getrandom(&token, sizeof(token), 0) != sizeof(token) || !token)
        throw std::runtime_error("getrandom failed");
    return token;
}
template<class Layout, uint64_t Magic, std::size_t JointCount>
class SharedMapping {
    int fd_ = -1;
    Layout *region_ = nullptr;
    std::string name_;
    bool owner_ = false;
    void lock(off_t offset) {
        flock l{}; l.l_type = F_WRLCK; l.l_whence = SEEK_SET; l.l_start = offset; l.l_len = 1;
        if (fcntl(fd_, F_SETLK, &l) == -1) throw std::runtime_error("SHM role already owned by another process");
    }
public:
    SharedMapping() = default;
    SharedMapping(const SharedMapping&) = delete;
    SharedMapping& operator=(const SharedMapping&) = delete;
    ~SharedMapping() { close(); }
    void close() noexcept {
        if (region_) munmap(region_, sizeof(Layout));
        if (owner_) shm_unlink(name_.c_str()); // only our exclusively-created object
        if (fd_ >= 0) ::close(fd_);
        region_ = nullptr; fd_ = -1; owner_ = false;
    }
    void open(const std::string& name, bool create_rt) {
        if (fd_ >= 0 || name.size() < 2 || name[0] != '/' || name.find('/', 1) != std::string::npos)
            throw std::runtime_error("invalid SHM name or mapping already open");
        name_ = name;
        fd_ = shm_open(name.c_str(), O_RDWR | O_CLOEXEC | (create_rt ? O_CREAT | O_EXCL : 0), 0600);
        if (fd_ < 0) throw std::runtime_error("shm_open " + name + ": " + strerror(errno));
        owner_ = create_rt;
        try {
            lock(create_rt ? 0 : 1);
            if (create_rt) {
                if (ftruncate(fd_, sizeof(Layout)) != 0) throw std::runtime_error("ftruncate failed");
                // A sudo-launched RT owner permits the invoking user, never world write.
                const char *uid = getenv("SUDO_UID"), *gid = getenv("SUDO_GID");
                if (geteuid() == 0 && uid && gid) {
                    char *uend{}, *gend{};
                    unsigned long u = strtoul(uid, &uend, 10), g = strtoul(gid, &gend, 10);
                    if (!*uid || !*gid || *uend || *gend || u > UINT32_MAX || g > UINT32_MAX ||
                        fchown(fd_, uid_t(u), gid_t(g)) != 0) throw std::runtime_error("SHM owner change failed");
                }
                if (fchmod(fd_, 0600) != 0) throw std::runtime_error("fchmod failed");
            }
            struct stat st{};
            if (fstat(fd_, &st) || st.st_size != sizeof(Layout)) throw std::runtime_error("SHM size mismatch");
            void *p = mmap(nullptr, sizeof(Layout), PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
            if (p == MAP_FAILED) throw std::runtime_error("mmap failed");
            region_ = static_cast<Layout *>(p);
            if (create_rt) {
                new (region_) Layout{};
                region_->version = VERSION; region_->bytes = sizeof(Layout);
                region_->joints = JointCount; region_->session = new_token();
                __atomic_store_n(&region_->magic, Magic, __ATOMIC_RELEASE);
                // Allocate/touch/lock before starting the real-time thread.
                if (mlock(region_, sizeof(Layout)) != 0) throw std::runtime_error("SHM mlock failed");
            } else if (__atomic_load_n(&region_->magic, __ATOMIC_ACQUIRE) != Magic ||
                       region_->version != VERSION || region_->bytes != sizeof(Layout) ||
                       region_->joints != JointCount || !region_->session) {
                throw std::runtime_error("SHM ABI mismatch/not initialized; start RT first");
            }
        } catch (...) { close(); throw; }
    }
    Layout *get() const noexcept { return region_; }
};
using Mapping = SharedMapping<Region, MAGIC, N>;
} // namespace robot_ipc
