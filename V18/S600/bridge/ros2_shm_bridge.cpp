#include "ipc_mapping.hpp"
#include "feedback_lease.hpp"
#include "command_receipts.hpp"
#include "simulation_restart.hpp"
#include "hand_stream.hpp"
#include "right_arm_pdo.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <soem_shm_control/msg/robot_command.hpp>
#include <soem_shm_control/msg/right_arm_pdo.hpp>
#include <soem_shm_control/msg/robot_feedback.hpp>
#include <soem_shm_control/msg/control_feedback.hpp>
#include <algorithm>
#include <iomanip>
#include <sstream>

using namespace robot_ipc;
// ROS wall clocks on different PCs need bounded skew tolerance. The local
// monotonic 200 ms command/feedback watchdogs below remain unchanged.
static constexpr int64_t FUTURE_TOLERANCE_NS = 100000000;
class Bridge final : public rclcpp::Node {
    Mapping map_;
    RightArmPdoMapping right_arm_pdo_;
    uint64_t last_pdo_timestamp_ns_ = 0;
    rclcpp::Publisher<soem_shm_control::msg::RightArmPdo>::SharedPtr right_arm_pdo_pub_;
    rclcpp::TimerBase::SharedPtr right_arm_pdo_timer_;
    Limits limits_;
    Command cached_{};
    uint64_t sample_ = 0;
    int64_t last_stamp_ = 0;
    bool last_write_enabled_ = false;
    bool pause_latched_ = false, pause_pending_ = false;
    int64_t resume_stamp_ = 0;
    FeedbackLease feedback_lease_;
    CommandReceipts receipts_;
    rclcpp::Publisher<soem_shm_control::msg::ControlFeedback>::SharedPtr control_feedback_;
    // Only retain evidence for comparison, never a queue for execution.
    struct AcceptedPoint {
        int64_t stamp = 0;
        uint64_t cutoff = 0;
        std::array<double, N> position{};
        std::array<uint64_t, 2> hand_action{};
        bool matches(const Command& c, uint64_t deadline) const {
            return cutoff == deadline && hand_action == c.hand_action && position == c.position;
        }
    };
    std::array<AcceptedPoint, 12> recent_{};
    size_t cursor_ = 0;
    rmw_gid_t source_{};
    uint64_t sequence_ = 0;
    uint64_t ignored_ = 0;
    static uint64_t sequence(const rclcpp::MessageInfo& info) {
#ifdef RMW_MESSAGE_INFO_SEQUENCE_NUMBER_UNSUPPORTED
        auto n = info.get_rmw_message_info().publication_sequence_number;
        return n == RMW_MESSAGE_INFO_SEQUENCE_NUMBER_UNSUPPORTED ? 0 : n;
#else
        (void)info;
        return 0;
#endif
    }
    bool same_source(const rmw_gid_t& gid) const {
        return gid.implementation_identifier && source_.implementation_identifier &&
            std::strcmp(gid.implementation_identifier, source_.implementation_identifier) == 0 &&
            std::any_of(std::begin(gid.data), std::end(gid.data), [](uint8_t x){return x != 0;}) &&
            std::memcmp(gid.data, source_.data, sizeof(gid.data)) == 0;
    }
    bool same_control(const Command& c) const {
        return cached_.arm_mode == 2 && c.arm_mode == 2 && c.arm_kp == cached_.arm_kp &&
            c.arm_kd == cached_.arm_kd;
    }
    bool redundant(const Command& c, const rclcpp::MessageInfo& info,
                   int64_t stamp, uint64_t cutoff, uint64_t now) const {
        const auto& f = feedback_lease_.last;
        if (cached_.enable != 1 || now < cached_.received_ns ||
            now >= cached_.valid_until_ns || pause_pending_ ||
            !same_source(info.get_rmw_message_info().publisher_gid) ||
            f.session != cached_.session ||
            !f.ready || f.error || !f.hand_reset_ready ||
            !f.timestamp_ns || f.timestamp_ns > now || now-f.timestamp_ns > TIMEOUT_NS ||
            sub_->get_publisher_count() != 1 || get_parameter("use_sim_time").as_bool()) return false;
        // A feedback cycle can lag the accepted command at capture or
        // ZERO -> CSP transition. Match the full point including both hand
        // IDs. Ignoring it cannot enable, acknowledge or renew it.
        const bool active = f.state == uint64_t(State::Active);
        if (stamp == last_stamp_) {
            const auto& last = recent_[(cursor_ + recent_.size() - 1) % recent_.size()];
            return (active || f.state == uint64_t(State::Waiting)) &&
                (f.arm_mode == 0 || f.arm_mode == 2) &&
                (c.arm_mode == 0 || c.arm_mode == 2) && c.arm_mode == cached_.arm_mode &&
                c.arm_kp == cached_.arm_kp && c.arm_kd == cached_.arm_kd &&
                last.stamp == stamp && last.matches(c, cutoff);
        }
        if (!last_write_enabled_ || !active || f.arm_mode != 2 || !same_control(c)) return false;
        for (const auto& old : recent_) {
            if (old.stamp == stamp)
                return old.matches(c, cutoff);
        }
        // An unseen late sample needs independent DDS ordering evidence.
        const auto n = sequence(info);
        return !c.hand_action[0] && !c.hand_action[1] && c.hand_action == cached_.hand_action &&
            stamp < last_stamp_ && n && sequence_ && n < sequence_;
    }
    rclcpp::Subscription<soem_shm_control::msg::RobotCommand>::SharedPtr sub_;
    rclcpp::Publisher<soem_shm_control::msg::RobotFeedback>::SharedPtr feedback_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr states_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr stream_control_;
    void reject(const char *reason) {
        cached_.enable = 0;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Command rejected: %s", reason);
    }
    void receive(const soem_shm_control::msg::RobotCommand& msg, const rclcpp::MessageInfo& info) {
        if (pause_latched_) return; // late queued motion cannot undo an explicit pause
        if (msg.name.size() != N || msg.position.size() != N) {
            reject("need exactly 48 named positions"); return;
        }
        const int64_t stamp = int64_t(msg.header.stamp.sec) * 1000000000LL + msg.header.stamp.nanosec;
        const auto received = monotonic_ns();
        const auto wall_now = get_clock()->now().nanoseconds();
        const auto age = wall_now - stamp;
        if (msg.header.stamp.nanosec >= 1000000000U || stamp <= 0 || stamp <= resume_stamp_ ||
            age < -FUTURE_TOLERANCE_NS || (stamp > last_stamp_ && age > int64_t(TIMEOUT_NS))) {
            cached_.enable = 0;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                "Command stamp rejected: age_ms=%.3f (allowed -100..200); stamp=%lld last=%lld resume=%lld; stamp must be positive and newer than last/resume",
                double(age) / 1e6, (long long)stamp, (long long)last_stamp_, (long long)resume_stamp_);
            return;
        }
        std::array<double, N> q{};
        // Canonical wire order is the common case. Only arbitrary orders
        // need a permutation check. Never use a previous packet's mapping.
        if (std::equal(msg.name.begin(), msg.name.end(), NAMES.begin())) {
            std::copy(msg.position.begin(), msg.position.end(), q.begin());
        } else {
            std::array<bool, N> seen{};
            for (std::size_t k = 0; k < N; ++k) {
                const auto it = msg.name[k] == NAMES[k] ? NAMES.begin() + k
                    : std::find_if(NAMES.begin(), NAMES.end(),
                    [&](const char *name) { return msg.name[k] == name; });
                if (it == NAMES.end()) { reject("unknown joint name"); return; }
                const auto i = std::size_t(it - NAMES.begin());
                if (seen[i]) { reject("duplicate joint name"); return; }
                seen[i] = true; q[i] = msg.position[k];
            }
        }
        if (!limits_.valid(q)) { reject("non-finite or outside commissioning/protocol limits"); return; }
        Command candidate = cached_;
        candidate.position = q; candidate.arm_mode = msg.arm_mode;
        candidate.arm_kp = msg.arm_kp; candidate.arm_kd = msg.arm_kd;
        candidate.hand_action = msg.hand_action;
        if (streaming_available(*map_.get()) && (candidate.hand_action[0] || candidate.hand_action[1]) &&
            !(supported_modes(*map_.get()) & mode_bit(requested_mode(candidate.hand_action)))) {
            reject("invalid or unavailable hand mode");return;
        }
        if (((candidate.hand_action[0] | candidate.hand_action[1]) & STREAM) && !streaming_available(*map_.get())) {
            reject("finger streaming requires matching RT"); return;
        }
        if (!streaming_available(*map_.get()) && !hand_poses_available(*map_.get()) && (candidate.hand_action[0] || candidate.hand_action[1])) {
            reject("hand actions require RT --hand-position-poses"); return;
        }
        if (!gains_valid(candidate)) { reject("invalid arm_mode/gains (mode 2 requires integer drive Kp 1..300 and Kd=0)"); return; }
        const auto& gid = info.get_rmw_message_info().publisher_gid;
        if (stamp <= last_stamp_) {
            if (msg.header.frame_id.empty() && (!msg.valid_until_ns || msg.valid_until_ns > uint64_t(stamp)) &&
                redundant(candidate, info, stamp, msg.valid_until_ns, received)) {
                ++ignored_;
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                    "Ignored duplicate/obsolete ROS command without renewal, total=%llu",
                    (unsigned long long)ignored_);
                return;
            }
            reject("conflicting or unverified command order");
            return;
        }
        candidate.valid_until_ns = command_deadline(stamp, msg.valid_until_ns, wall_now, received);
        if (!candidate.valid_until_ns) { reject("source command expired"); return; }
        if (!cached_.enable || !same_source(gid) || !same_control(candidate) ||
            received >= cached_.valid_until_ns || !msg.header.frame_id.empty()) {
            recent_ = {};
            cursor_ = 0;
        }
        if (!cached_.enable || !same_source(gid)) receipts_.clear();
        source_ = gid;
        sequence_ = sequence(info);
        if (msg.header.frame_id.empty()) {
            recent_[cursor_] = {stamp, msg.valid_until_ns, q, candidate.hand_action};
            cursor_ = (cursor_ + 1) % recent_.size();
        }
        cached_ = candidate;
        cached_.received_ns = received;
        cached_.sample = ++sample_;
        cached_.enable = 1;
        last_stamp_ = stamp;
    }
    void stream_control(bool start, std_srvs::srv::SetBool::Response& response) {
        response.success = false;
        response.message = "Only a healthy auto-arm SIMULATOR supports stop/restart; real RT/faults cannot resume here";
        Feedback f{};
        const bool coherent = map_.get()->feedback.read(f);
        // Sample the receiver time after the seqlock read.  RT can publish
        // between a pre-read clock sample and the read itself; treating that
        // normal race as a future timestamp would spuriously drop authority.
        const auto now = monotonic_ns();
        if (!simulation_restart_available(*map_.get()) || !coherent ||
            f.session != cached_.session || !f.timestamp_ns || f.timestamp_ns > now ||
            now - f.timestamp_ns > TIMEOUT_NS || !f.ready || !f.hand_reset_ready || f.error ||
            get_parameter("use_sim_time").as_bool()) return;
        if (start) {
            if (f.state != uint64_t(State::Disarmed) || sub_->get_publisher_count() != 0) return;
            pause_latched_ = pause_pending_ = false;
            cached_.enable = cached_.received_ns = 0;
            resume_stamp_ = get_clock()->now().nanoseconds();
            response.success = true;
            response.message = "Ready: send a NEW current-pose zero-gain sample";
        } else {
            if ((f.state != uint64_t(State::Active) && f.state != uint64_t(State::Waiting) &&
                 f.state != uint64_t(State::Disarmed)) || sub_->get_publisher_count() != 1 ||
                cached_.enable != 1 || !cached_.received_ns || cached_.received_ns > now ||
                now - cached_.received_ns > TIMEOUT_NS) return;
            pause_latched_ = pause_pending_ = true;
            cached_.enable = SIM_PAUSE_ENABLE; cached_.sample = ++sample_;
            cached_.received_ns = cached_.published_ns = now;
            cached_.valid_until_ns = now + TIMEOUT_NS;
            cached_.arm_mode = 0; cached_.arm_kp.fill(0); cached_.arm_kd.fill(0);
            response.success = true;
            response.message = "Pause requested; wait for receiver Disarmed acknowledgement";
        }
    }
    void publish_right_arm_pdo() {
        RightArmPdo sample{};
        if (!right_arm_pdo_.get()->feedback.read(sample) || sample.session != map_.get()->session ||
            sample.timestamp_ns <= last_pdo_timestamp_ns_) return;
        const auto wall_stamp = get_clock()->now();
        const auto now = monotonic_ns();
        if (sample.timestamp_ns > now) return;
        soem_shm_control::msg::RightArmPdo msg;
        msg.header.stamp = wall_stamp;
        msg.session = sample.session;
        msg.rt_timestamp_ns = sample.timestamp_ns;
        msg.rt_age_ns = now - sample.timestamp_ns;
        msg.cycle = sample.cycle;
        msg.accepted_sample = sample.accepted_sample;
        msg.wkc = sample.wkc;
        msg.expected_wkc = sample.expected_wkc;
        msg.valid_mask = uint8_t(sample.valid_mask);
        msg.statusword = sample.statusword;
        msg.torque_raw = sample.torque_raw;
        msg.position_rad = sample.position_rad;
        msg.velocity_rad_s = sample.velocity_rad_s;
        msg.left_arm_position_rad = sample.left_arm_position_rad;
        msg.body_position_rad = sample.body_position_rad;
        msg.right_hand_position_rad = sample.right_hand_position_rad;
        last_pdo_timestamp_ns_ = sample.timestamp_ns;
        right_arm_pdo_pub_->publish(msg);
    }
    void tick() {
        Command out = cached_;
        Feedback snapshot{};
        const bool coherent = map_.get()->feedback.read(snapshot);
        // The timestamp in a coherent snapshot was committed before read()
        // returned.  Take "now" afterwards so a fresh RT write can never look
        // a few microseconds into the future and disable a healthy command.
        const auto now = monotonic_ns();
        out.published_ns = now;
        const bool alive = feedback_lease_.observe(coherent ? &snapshot : nullptr, now, out.session);
        const auto& fb = feedback_lease_.last;
        const bool pause_ack = pause_pending_ && coherent && alive && fb.state == uint64_t(State::Disarmed);
        if (pause_ack) {
            pause_pending_ = false;
            cached_.enable = out.enable = 0;
        }
        if (!alive || !out.received_ns || now >= out.valid_until_ns || now < out.received_ns ||
            sub_->get_publisher_count() != 1 ||
            get_parameter("use_sim_time").as_bool()) {
            // This sample lost permission. Only a new valid ROS packet can
            // restore enable, even if a publisher reappears inside TIMEOUT_NS.
            cached_.enable = out.enable = 0;
        }
        if (pause_ack) {
            RCLCPP_INFO(get_logger(), "Simulation pause acknowledged; waiting for an explicit fresh start");
        } else if (last_write_enabled_ && !out.enable) {
            RCLCPP_WARN(get_logger(), "Command stream disabled: coherent=%d alive=%d state=%llu feedback_age_ms=%.3f upstream_age_ms=%.3f publishers=%zu",
                coherent, alive, (unsigned long long)fb.state,
                (double(now) - double(fb.timestamp_ns)) / 1e6,
                (double(now) - double(out.received_ns)) / 1e6, sub_->get_publisher_count());
        }
        last_write_enabled_ = out.enable != 0;
        // The snapshot predates this write. It cannot acknowledge this new
        // command, even if a restarted writer happens to reuse its number.
        const auto accepted_stamp = coherent && alive ? receipts_.lookup(out, fb) : 0;
        map_.get()->command.write(out);
        receipts_.written(out, last_stamp_);
        if (!coherent) return; // never publish cached angles with a fresh ROS stamp
        soem_shm_control::msg::RobotFeedback observation;
        auto& js = observation.joints;
        const auto ros_stamp = get_clock()->now();
        const auto stamp_mono = monotonic_ns();
        const bool measured = alive && fb.ready && feedback_positions_measured(fb);
        if (alive)
            js.header.stamp = ros_stamp - rclcpp::Duration::from_nanoseconds(stamp_mono - fb.timestamp_ns);
        if (measured) {
            js.name.assign(NAMES.begin(), NAMES.end());
            js.position.assign(fb.position.begin(), fb.position.end());
            if (fb.velocity_mask) {
                js.velocity.assign(N, NAN);
                for (std::size_t i = 0; i < HAND_BEGIN; ++i)
                    if (fb.velocity_mask & (uint64_t{1} << i)) js.velocity[i] = fb.velocity[i];
            }
            if (states_) states_->publish(js);
        }
        const auto held_mask = hand_feedback_held_mask(fb);
        const bool stream = streaming_available(*map_.get());
        const auto hand_pose = stream || hand_poses_available(*map_.get());
        if (feedback_) {
            observation.rt_ns = fb.timestamp_ns;
            observation.session = fb.session;
            observation.writer = out.writer;
            observation.alive = alive;
            observation.ready = fb.ready;
            observation.hand_reset = fb.hand_reset_ready;
            observation.hand_pose = hand_pose;
            observation.hand_held_mask = held_mask;
            observation.state = fb.state;
            observation.error = fb.error;
            observation.write_enable = out.enable == 1;
            observation.arm_mode = fb.arm_mode;
            observation.accepted = fb.accepted_sample;
            observation.upstream_sample = out.sample;
            observation.upstream_stamp_ns = last_stamp_;
            observation.right_hand = {fb.hand_action[1], fb.hand_phase[1], fb.hand_result[1]};
            observation.wkc = fb.wkc;
            observation.expected_wkc = fb.expected_wkc;
            if (measured) {
                for (std::size_t i = 0; i < ARM_N; ++i)
                    if (fb.mode[i] == 8 && (fb.status[i] & 0x006f) == 0x0027)
                        observation.arm_csp_mask |= uint64_t{1} << i;
                observation.csp_reference.assign(fb.command.begin(), fb.command.begin() + HAND_BEGIN);
                if (drive_csp_feedback_available(*map_.get())) {
                    if (fb.arm_mode == 2)
                        observation.drive_csp_kp.assign(fb.arm_kp.begin(), fb.arm_kp.end());
                    else observation.drive_csp_kp.assign(ARM_N, 0.0);
                }
            }
            feedback_->publish(observation);
            if (control_feedback_->get_subscription_count()) {
                soem_shm_control::msg::ControlFeedback frame;
                frame.feedback = std::move(observation);
                frame.accepted_stamp_ns = accepted_stamp;
                const auto profile = drive_profile(*map_.get());
                frame.arm_speed_rad_s = has_arm_profile(profile) ? profile_speed(profile) * RAD : -1.;
                frame.arm_accel_rad_s2 = has_arm_profile(profile) ? profile_accel(profile) * RAD : -1.;
                control_feedback_->publish(frame);
            }
        }
        if (!status_) return;
        std_msgs::msg::String report;
        std::ostringstream s;
        s << "alive=" << alive << " state=" << fb.state << " error=" << fb.error
          << " ready=" << fb.ready << " hand_reset=" << fb.hand_reset_ready
          << " hand_held_mask=" << held_mask
          << " sim_restart=" << simulation_restart_available(*map_.get())
          << " hand_pose=" << hand_pose << " hand_stream=" << (stream?5:0) << " hand_hold=" << stream
          << " hand_modes=" << supported_modes(*map_.get())
          << " hand_l_mode=" << readback(fb,0) << " hand_r_mode=" << readback(fb,1)
          << " hand_l_action=" << fb.hand_action[0] << " hand_l_phase=" << fb.hand_phase[0]
          << " hand_l_result=" << fb.hand_result[0]
          << " hand_r_action=" << fb.hand_action[1] << " hand_r_phase=" << fb.hand_phase[1]
          << " hand_r_result=" << fb.hand_result[1]
          << " accepted=" << fb.accepted_sample << " upstream_sample=" << out.sample
          << " write_enable=" << out.enable << " WKC=" << fb.wkc << '/' << fb.expected_wkc
          << " arm_mode=" << fb.arm_mode << " kp0=" << fb.arm_kp[0]
          << " kd0=" << fb.arm_kd[0] << " tau0=" << fb.impedance_tau[0]
          << " max_period_ns=" << fb.max_period_ns << " max_work_ns=" << fb.max_work_ns
          << " periods_over_1p5ms=" << fb.overrun_count << " work_over_1ms=" << fb.work_overrun_count;
        report.data = s.str(); status_->publish(report);
    }
public:
    Bridge() : Node("soem_shm_bridge") {
        const auto name = declare_parameter<std::string>("shm_name", DEFAULT_SHM);
        const auto command_topic = declare_parameter<std::string>("command_topic", "/robot/joint_position_command");
        const auto state_topic = declare_parameter<std::string>("state_topic", "/robot/joint_states");
        const auto status_topic = declare_parameter<std::string>("status_topic", "/robot/shm_status");
        const double hz = declare_parameter<double>("write_hz", 100.0);
        if (!std::isfinite(hz) || hz < 10 || hz > 500 || get_parameter("use_sim_time").as_bool())
            throw std::runtime_error("write_hz must be 10..500; use_sim_time must be false");
        map_.open(name, false); // attach only: never truncate/create/reset the RT region
        cached_.session = map_.get()->session; cached_.writer = new_token();
        const auto right_arm_pdo_topic = declare_parameter<std::string>("right_arm_pdo_topic", "");
        if (!right_arm_pdo_topic.empty()) {
            right_arm_pdo_.open(name + RIGHT_ARM_PDO_SUFFIX, false);
            right_arm_pdo_pub_ = create_publisher<soem_shm_control::msg::RightArmPdo>(
                right_arm_pdo_topic, rclcpp::SensorDataQoS());
            right_arm_pdo_timer_ = create_wall_timer(std::chrono::milliseconds(4),
                [this] { publish_right_arm_pdo(); });
        }
        // Latest-only, volatile, best-effort subscriber accepts either publisher reliability.
        sub_ = create_subscription<soem_shm_control::msg::RobotCommand>(command_topic,
            rclcpp::SensorDataQoS().keep_last(1),
            [this](soem_shm_control::msg::RobotCommand::ConstSharedPtr p, const rclcpp::MessageInfo& info) { receive(*p, info); });
        const auto feedback_topic = declare_parameter<std::string>("feedback_topic", "/robot/feedback");
        if (!feedback_topic.empty()) {
            feedback_ = create_publisher<soem_shm_control::msg::RobotFeedback>(
                feedback_topic, rclcpp::SensorDataQoS().keep_last(1));
            control_feedback_ = create_publisher<soem_shm_control::msg::ControlFeedback>(
                feedback_topic + "/confirmed", rclcpp::SensorDataQoS().keep_last(1));
        }
        if (declare_parameter<bool>("legacy_feedback", feedback_topic.empty())) {
            states_ = create_publisher<sensor_msgs::msg::JointState>(state_topic, rclcpp::SensorDataQoS());
            status_ = create_publisher<std_msgs::msg::String>(status_topic, 1);
        }
        stream_control_ = create_service<std_srvs::srv::SetBool>(command_topic + "/stream_control",
            [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                   std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
                stream_control(request->data, *response);
            });
        timer_ = create_wall_timer(std::chrono::nanoseconds(int64_t(1e9 / hz)), [this] { tick(); });
        RCLCPP_INFO(get_logger(), "Attached %s; %zu channels in radians; %.1f Hz; stamp age=-100..200 ms; local RT 'shm arm' required",
                    name.c_str(), N, hz);
    }
    ~Bridge() override {
        if (map_.get()) { cached_.enable = 0; cached_.published_ns = monotonic_ns(); map_.get()->command.write(cached_); }
    }
};
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int result = 0;
    try { rclcpp::spin(std::make_shared<Bridge>()); }
    catch (const std::exception& e) { fprintf(stderr, "ROS2 SHM bridge: %s\n", e.what()); result = 1; }
    rclcpp::shutdown();
    return result;
}
