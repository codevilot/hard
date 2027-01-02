#include "hard.h"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <cmath>
#include <cstring>
#include <set>
#include <memory>
#include <random>
#include <map>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <dynamixel_interfaces/msg/dynamixel_state.hpp>
#include <cstdio>
#include <unordered_map>
#include <unistd.h>

// Shared with hard/src/ros.rs. Each isolated HARD worker owns one configuration.
namespace {
struct Config {
    const char *topic, *controller, *bus, *joint, *action;
    const uint8_t *motors;
    uint32_t count, axes;
    uint8_t optional[2];
    double lower, upper, step, speed;
    const char *const *members;
    uint32_t member_count;
    const uint32_t *register_table;
    const int32_t *signal_ids;
    uint32_t signal_count;
};
std::string topic_name, controller, bus, joint, action_path;
std::set<int32_t> body, with_grippers;
std::set<std::string> expected_joints;
std::vector<int32_t> register_signals[256];
uint32_t axes;
double lower, upper, step, speed;
}

extern "C" int32_t hard_ros_configure_v3(const Config *c) {
    if (!c || !c->topic || !*c->topic || !topic_name.empty()) return 1;
    try {
        topic_name = c->topic;
        if (!c->axes) return 0;
        controller = c->controller;
        bus = c->bus;
        action_path = c->action;
        joint = c->joint;
        axes = c->axes;
        if (c->signal_count>32 || !c->register_table || !c->signal_ids) return 2;
        for (unsigned raw=1;raw<256;++raw) {
            auto &signals=register_signals[raw];
            // Keep mandatory DYNAMIXEL diagnostics even for legacy definitions.
            std::set<int32_t> decoded;
            if (raw&4) decoded.insert(20);
            if (raw&32) decoded.insert(21);
            if (raw&~36u) decoded.insert(5);
            for (unsigned i=0;i<c->signal_count;++i)
                if (c->register_table[raw] & (1u<<i)) decoded.insert(c->signal_ids[i]);
            signals.assign(decoded.begin(),decoded.end());
        }
        if (c->member_count) {
            if (!c->members || c->member_count!=axes) return 2;
            expected_joints.insert(c->members,c->members+c->member_count);
            if (expected_joints.size()!=axes || !expected_joints.count(joint)) return 2;
        }
        body.insert(c->motors, c->motors+c->count);
        with_grippers = body;
        if (c->optional[0]) with_grippers.insert({c->optional[0], c->optional[1]});
        lower = c->lower;
        upper = c->upper;
        step = c->step;
        speed = c->speed;
        if (body.empty() || controller.empty() || action_path.empty() || bus.empty() || joint.empty()) return 2;
        return 0;
    } catch (...) { return 3; }
}

uint32_t hard_abi() { return 1; }

int32_t hard_read_v1(const char *const *names, uint32_t count, double *out) {
    // The controller manager remains the sole owner of the DYNAMIXEL bus.
    try {
        if (topic_name.empty()) return 2;
        rclcpp::init(0, nullptr);
        auto node = std::make_shared<rclcpp::Node>(
            "hard_read_" + std::to_string(getpid()),
            rclcpp::NodeOptions().start_parameter_services(false)
              .start_parameter_event_publisher(false).enable_rosout(false));
        sensor_msgs::msg::JointState sample;
        const bool received = rclcpp::wait_for_message(
            sample, node, topic_name,
            std::chrono::seconds(4), rclcpp::SensorDataQoS().keep_last(1));
        node.reset();
        rclcpp::shutdown();
        if (!received) return 3;
        if (sample.name.size() != sample.position.size()) return 4;
        std::unordered_map<std::string, double> values;
        for (size_t i=0; i<sample.name.size(); ++i)
            if (!values.emplace(sample.name[i], sample.position[i]).second) return 5;
        for (uint32_t i=0; i<count; ++i) {
            auto v=values.find(names[i]);
            if (v==values.end() || !std::isfinite(v->second)) return 6;
            out[i]=v->second;
        }
        return 0;
    } catch(const std::exception &e) {
        std::fprintf(stderr, "ROS JointState: %s\n", e.what());
    } catch(...) {}
    return 7;
}

#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <action_msgs/msg/goal_status_array.hpp>

namespace {
using namespace std::chrono_literals;
using Follow = control_msgs::action::FollowJointTrajectory;
using State = control_msgs::msg::JointTrajectoryControllerState;
using Status = action_msgs::msg::GoalStatusArray;


using Dxl = dynamixel_interfaces::msg::DynamixelState;
using Clock = std::chrono::steady_clock;
using Code = rclcpp::FutureReturnCode;

// This session owns no power switch or bus. Never run a register service in
// the control loop. A false or unknown torque bit is never permission to move.
using Diagnostics=diagnostic_msgs::msg::DiagnosticArray;
using Event=std_msgs::msg::String;
std::string fault_topic, supervisor;
uint32_t startup_ms;
std::string session_name() {
    std::random_device rng;
    return "hard_session_"+std::to_string(getpid())+"_"+std::to_string(rng())+"_"+std::to_string(rng());
}

int classify(const std::string &text) {
    static const std::map<std::string,int> codes{
        {"MOTOR_OVERHEATED",20},{"MOTOR_OVERLOADED",21},
        {"MOTOR_MULTITURN_BATTERY_FAULT",22},{"MOTOR_MULTITURN_POSITION_LOST",23},
        {"MOTOR_POSITION_FOLLOWING_ERROR",24},{"MOTOR_POSITION_OR_SPEED_LIMIT_EXCEEDED",25},
        {"MOTOR_COMMUNICATION_FAILED",4},{"ROBOT_STATE_UNAVAILABLE",3},
        {"MOTOR_PORT_IN_USE",26},{"MOTOR_STATUS_PACKET_INVALID",27},
        {"DEFAULT_GRIPPER_NOT_DETECTED",28},{"EMERGENCY_STOP",9},
        {"ROBOT_EMERGENCY_STOP_PRESSED",9},{"ROBOT_EMERGENCY_STOP_INPUT_INVALID",9}};
    auto end=text.find(']');
    if (text.empty() || text.front()!='[' || end==std::string::npos || end>80) return 29;
    auto it=codes.find(text.substr(1,end-1));
    return it==codes.end()?29:it->second;
}

struct Monitor {
    rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>(
        session_name(),rclcpp::NodeOptions().start_parameter_services(false)
          .append_parameter_override("start_type_description_service",false));
    rclcpp::executors::SingleThreadedExecutor exec;
    rclcpp_action::Client<Follow>::SharedPtr client;
    rclcpp::Subscription<Dxl>::SharedPtr motor;
    rclcpp::Subscription<State>::SharedPtr state;
    rclcpp::Subscription<Status>::SharedPtr status;
    std::set<int32_t> ids;
    Clock::time_point motor_at{}, state_at{};
    std::chrono::milliseconds age;
    int motor_code=3, state_code=3, component=-1, samples=0;
    double position=NAN;
    bool busy=false, moving=false;
    rclcpp::Subscription<Diagnostics>::SharedPtr authority;
    rclcpp::Subscription<Event>::SharedPtr events;
    Clock::time_point authority_at{};
    int authority_code=12;
    uint64_t reset_ticket=0;
    int64_t reset_after=0;
    bool reset_approved=false;
    int stop_samples=0;
    std::vector<hard_fault> motors, notices;
    // A clean sample during cancellation must not erase a critical signal
    // before the session has applied its manual recovery policy.
    std::map<int,hard_fault> pending_critical;
    int transient=0;
    int bad_id=-1;

    void record(int code, int id=-1) {
        if (code && !transient) { transient=code; bad_id=id; }
    }

    Monitor(uint32_t ms) : age(ms) {
        // Only a trusted external supervisor can attest ownership. A grant
        // must address this session and this controller and be continuously renewed.
        authority=node->create_subscription<Diagnostics>(supervisor,rclcpp::QoS(5),
            [this](const Diagnostics &msg) {
                authority_at=Clock::now();
                auto dt=(node->now()-rclcpp::Time(msg.header.stamp)).nanoseconds();
                int code=12;
                reset_approved=false;
                if (dt>=0 && std::chrono::nanoseconds(dt)<=age && msg.status.size()==1) {
                    const auto &s=msg.status.front();
                    if (s.name==controller && s.hardware_id==node->get_name()) {
                        if (s.level==0 && s.message=="GRANTED") {
                            code=0;
                            if (reset_ticket && rclcpp::Time(msg.header.stamp).nanoseconds()>reset_after) {
                                unsigned count=0;
                                for (const auto &v:s.values) if (v.key=="reset_approval") {
                                    ++count;
                                    reset_approved=(v.value==std::to_string(reset_ticket));
                                }
                                reset_approved=reset_approved && count==1;
                            }
                        }
                        else if (s.message=="EMERGENCY_STOP") code=9;
                        else if (s.level!=0) code=5;
                    }
                    authority_at-=std::chrono::nanoseconds(dt);
                }
                authority_code=code;
                if (code) record(code);
            });
        events=node->create_subscription<Event>(fault_topic,rclcpp::QoS(100),
            [this](const Event &msg) {
                const int code=classify(msg.data);
                if (notices.size()<65) notices.push_back({code,-1,0});
                record(code);
            });

        const auto &action=action_path;
        client=rclcpp_action::create_client<Follow>(node,action);
        status=node->create_subscription<Status>(action+"/_action/status",
            rclcpp::QoS(1).transient_local(), [this](const Status &msg) {
                int active=0;
                for (const auto &s:msg.status_list)
                    if (s.status>=1 && s.status<=3) ++active;
                busy=active>0;
                if (active>1) record(7);
            });
        motor=node->create_subscription<Dxl>(bus,rclcpp::SensorDataQoS(),
            [this](const Dxl &m) {
                motor_at=Clock::now();
                motors.clear();
                component=-1;
                const auto count=m.id.size();
                const std::set<int32_t> reported(m.id.begin(),m.id.end());
                auto dt=(node->now()-rclcpp::Time(m.header.stamp)).nanoseconds();
                if (dt>0 && std::chrono::nanoseconds(dt)<=age)
                    motor_at-=std::chrono::nanoseconds(dt);
                if (m.comm_state) {
                    motor_code=4;
                    motors.push_back({4,-1,m.comm_state});
                    pending_critical.emplace(4,motors.back());
                }
                else if (dt<0 || std::chrono::nanoseconds(dt)>age) motor_code=3;
                else if (count!=reported.size() || m.torque_state.size()!=count ||
                    m.dxl_hw_state.size()!=count || (reported!=body && reported!=with_grippers) ||
                    (!ids.empty() && reported!=ids)) motor_code=6;
                else {
                    ids=reported;
                    motor_code=0;
                    for (size_t i=0;i<count;++i) {
                        int raw=m.dxl_hw_state[i], id=m.id[i];
                        if (raw) {
                            if (motor_code!=5) {motor_code=5;component=id;}
                            if (raw<0 || raw>255) motors.push_back({5,id,raw});
                            else for (int signal:register_signals[raw])
                                motors.push_back({signal,id,raw});
                        }
                        if (!m.torque_state[i]) {
                            if (!motor_code) {motor_code=1;component=id;}
                            motors.push_back({1,id,0});
                        }
                    }
                }
                for (const auto &fault:motors)
                    if (fault.signal==20 || fault.signal==21 || fault.signal>=100)
                        pending_critical.emplace(fault.signal,fault);
                record(motor_code,component);
            });
        state=node->create_subscription<State>(controller+"/controller_state",rclcpp::SensorDataQoS(),
            [this](const State &s) {
                state_at=Clock::now();
                const auto n=s.joint_names.size();
                const auto dt=(node->now()-rclcpp::Time(s.header.stamp)).nanoseconds();
                if (dt>0 && std::chrono::nanoseconds(dt)<=age)
                    state_at-=std::chrono::nanoseconds(dt);
                state_code=6;
                position=NAN;
                const std::set<std::string> reported(s.joint_names.begin(),s.joint_names.end());
                if (dt<0 || std::chrono::nanoseconds(dt)>age) state_code=3;
                else if (n==axes && s.feedback.positions.size()==n &&
                    s.reference.positions.size()==n && s.feedback.velocities.size()==n &&
                    reported.size()==n && (expected_joints.empty() || expected_joints==reported)) {
                    state_code=0;
                    for (size_t i=0;i<n;++i) {
                        double p=s.feedback.positions[i];
                        if (!(std::abs(p-s.reference.positions[i])<0.005 &&
                              std::abs(s.feedback.velocities[i])<0.01)) state_code=8;
                        if (s.joint_names[i]==joint) position=p;
                    }
                    if (!(position>=lower && position<=upper)) state_code=6;
                }
                bool still=!state_code;
                for (auto v:s.feedback.velocities) still=still && std::abs(v)<0.001;
                stop_samples=still?std::min(3,stop_samples+1):0;
                if (state_code) samples=0;
                else if (samples<3) ++samples;
                record(state_code);
            });
        exec.add_node(node);
    }

    int check(int &id) {
        id=-1;
        if (transient) {int code=transient; transient=0; id=bad_id; return code;}
        if (motor->get_publisher_count()>1 || state->get_publisher_count()>1 ||
            status->get_publisher_count()>1) return 7;
        if (motor->get_publisher_count()!=1 || motor_at<Clock::now()-age) return 3;
        if (motor_code) {id=component;return motor_code;}
        if (state->get_publisher_count()!=1 || !client->action_server_is_ready() ||
            status->get_publisher_count()!=1) return 2;
        if (state_at<Clock::now()-age) return 3;
        if (state_code) return state_code;
        if (samples<3 || (busy && !moving)) return 8;
        if (authority->get_publisher_count()!=1 || authority_at<Clock::now()-age) return 12;
        if (authority_code) return authority_code;
        return 0;
    }

    // A cancel response only acknowledges a request. Require a terminal
    // result and three fresh stationary feedback samples after that result.
    template<class Handle,class Future>
    int stop(Handle handle, Future &result) {
        auto cancel=client->async_cancel_goal(handle);
        if (exec.spin_until_future_complete(cancel,300ms)!=Code::SUCCESS ||
            !cancel.get() || cancel.get()->return_code!=0 ||
            exec.spin_until_future_complete(result,500ms)!=Code::SUCCESS ||
            result.get().code!=rclcpp_action::ResultCode::CANCELED) return 33;
        stop_samples=0;
        const auto until=Clock::now()+500ms;
        while (Clock::now()<until) {
            exec.spin_once(10ms);
            if (stop_samples>=3 && !busy && state_at>Clock::now()-age &&
                state->get_publisher_count()==1 && status->get_publisher_count()==1) return 32;
        }
        return 33;
    }

    int move(double expected,double target) {
        int id;
        const auto until=Clock::now()+400ms;
        do {
            exec.spin_once(10ms);
            int fault=check(id);
            if (fault) {record(fault,id); return 34;}
            if (!(std::abs(position-expected)<0.0001)) return 34;
        } while (Clock::now()<until);
        Follow::Goal goal;
        goal.trajectory.joint_names = {joint};
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions = {expected};
        point.velocities = {0.0};
        goal.trajectory.points.push_back(point);
        point.positions = {target};
        point.time_from_start.sec = 2;
        goal.trajectory.points.push_back(point);
        control_msgs::msg::JointTolerance tol;
        tol.name = joint;
        tol.position = 0.005;
        goal.path_tolerance.push_back(tol);
        tol.position = 0.001;
        goal.goal_tolerance.push_back(tol);
        goal.goal_time_tolerance.nanosec = 300000000;
        moving=true;
        auto ack=client->async_send_goal(goal);
        int blocked=0, blocked_id=-1;
        auto ack_deadline=Clock::now()+500ms;
        while (exec.spin_until_future_complete(ack,10ms)!=Code::SUCCESS) {
            if (!blocked) blocked=check(blocked_id);
            if (Clock::now()>=ack_deadline) {
                // Keep the client alive to catch a late acceptance. Never resend.
                if (exec.spin_until_future_complete(ack,500ms)!=Code::SUCCESS) return 31;
                if (!blocked) blocked=31;
                break;
            }
        }
        if (!ack.get()) return 30;
        auto result=client->async_get_result(ack.get());
        if (blocked) {record(blocked,blocked_id);return stop(ack.get(),result);}
        const auto deadline=Clock::now()+3s;
        while (true) {
            auto rc=exec.spin_until_future_complete(result,10ms);
            int fault=check(id);
            if (fault || Clock::now()>deadline || rc==Code::INTERRUPTED) {
                record(fault,id);
                return stop(ack.get(),result);
            }
            if (rc==Code::SUCCESS) break;
        }
        auto r=result.get();
        if (r.code!=rclcpp_action::ResultCode::SUCCEEDED || !r.result || r.result->error_code)
            return 15;
        const auto done=Clock::now();
        do {
            exec.spin_once(10ms);
            int fault=check(id);
            if (fault) {record(fault,id);return 14;}
            if (!busy && state_at>done && std::abs(position-target)<=0.0001) return 0;
        } while (Clock::now()<done+age);
        return 14;
    }
};
std::unique_ptr<Monitor> monitor;
}

// Release endpoints and the DDS participant before reporting disconnect.
// Static destruction can otherwise race middleware security plugin teardown.
extern "C" int32_t hard_ros_shutdown_v1() {
    try {
        monitor.reset();
        if (rclcpp::ok()) rclcpp::shutdown();
        return 0;
    } catch (...) {return 16;}
}

// Only the current session's fresh, matching supervisor may attest a reset.
extern "C" int32_t hard_ros_reset_v1(uint64_t ticket) {
    if (!monitor || !ticket) return 0;
    try {
        if (ticket!=monitor->reset_ticket) {
            monitor->reset_ticket=ticket;
            monitor->reset_approved=false;
            monitor->reset_after=monitor->node->now().nanoseconds();
            return 0;
        }
        return monitor->reset_approved && monitor->authority_code==0 &&
            monitor->authority_at>=Clock::now()-monitor->age;
    } catch (...) {return 0;}
}

int32_t hard_setup_v2(uint32_t startup,const char *errors,const char *owner) {
    if (!errors || !*errors || !owner || !*owner || startup<250 || startup>5000 || monitor) return 6;
    try {fault_topic=errors; supervisor=owner; startup_ms=startup;return 0;}
    catch (...) {return 16;}
}

int32_t hard_poll_v2(uint32_t ms,hard_report *report) {
    if (!report || !startup_ms) return 6;
    report->count=0;
    auto out=&report->position;
    auto id=&report->component;
    if (!out || !id || !axes || ms<25 || ms>150) return 6;
    try {
        if (!monitor) {
            rclcpp::init(0,nullptr);
            monitor=std::make_unique<Monitor>(ms);
            const auto deadline=Clock::now()+std::chrono::milliseconds(startup_ms);
            while (Clock::now()<deadline && (monitor->samples<3 ||
                    monitor->motor_at==Clock::time_point{} || !monitor->client->action_server_is_ready()))
                monitor->exec.spin_once(10ms);
        }
        monitor->exec.spin_some(5ms);
        *out=monitor->position;
        const int code=monitor->check(*id);
        for (const auto &entry:monitor->pending_critical)
            report->faults[report->count++]=entry.second;
        monitor->pending_critical.clear();
        for (const auto *list:{&monitor->motors,&monitor->notices}) {
            for (auto fault:*list) {
                bool duplicate=false;
                for (uint32_t i=0;i<report->count;++i) {
                    const auto &old=report->faults[i];
                    if (old.signal==fault.signal && old.component==fault.component && old.raw==fault.raw)
                        {duplicate=true; break;}
                }
                if (duplicate) continue;
                if (report->count>=64) {monitor->notices.clear();return 6;}
                report->faults[report->count++]=fault;
            }
        }
        monitor->notices.clear();
        return code;
    } catch (const std::exception &e) {fprintf(stderr,"ROS session: %s\n",e.what());return 16;}
    catch (...) {return 16;}
}

int32_t hard_move_v2(const char *name,double expected,double target,uint32_t ms) {
    if (!monitor || !name || joint.empty() || joint!=name || ms!=2000 ||
        !(std::abs(target-expected)>0 && std::abs(target-expected)<=step &&
          expected>=lower && expected<=upper && target>=lower && target<=upper &&
          1500.0*std::abs(target-expected)/ms<=speed)) return 10;
    try {
        int result=monitor->move(expected,target);
        monitor->moving=false;
        return result;
    } catch (...) {monitor->moving=false;return 33;}
}
