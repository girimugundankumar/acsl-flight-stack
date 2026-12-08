// SPDX-License-Identifier: BSD-3-Clause
// TEST ONLY. Minimal in-process transport; no ROS, DDS, PX4 or hardware.
#pragma once
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <vector>
struct rmw_qos_profile_t { int history = 0; };
inline rmw_qos_profile_t rmw_qos_profile_sensor_data;
namespace rclcpp {
namespace test {
template<class T> inline std::function<void(typename T::UniquePtr)> callback;
template<class T> inline std::vector<T> messages;
template<class T> void deliver(const T& value) { callback<T>(std::make_unique<T>(value)); }
inline std::vector<std::string> logs;
inline void log(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
inline void log(const char* fmt, ...) {
    char buffer[1024]; va_list args; va_start(args,fmt);
    std::vsnprintf(buffer,sizeof(buffer),fmt,args); va_end(args);
    logs.emplace_back(buffer);
}
}
struct Logger {};
struct QoSInitialization { QoSInitialization(int, int) {} };
struct QoS { QoS(QoSInitialization,rmw_qos_profile_t) {} };
struct Time {
    int64_t nanoseconds() const { return 1000000000LL; }
};
struct Clock { Time now() const { return {}; } };
struct TimerBase {
    using SharedPtr=std::shared_ptr<TimerBase>;
    std::function<void()> callback;
};
template<class T> struct Subscription { using SharedPtr=std::shared_ptr<Subscription<T>>; };
template<class T> struct Publisher {
    using SharedPtr=std::shared_ptr<Publisher<T>>;
    void publish(const T& msg) { test::messages<T>.push_back(msg); }
};
class Node {
public:
    explicit Node(const std::string&) {}
    virtual ~Node() = default;
    Logger get_logger() const { return {}; }
    std::shared_ptr<Clock> get_clock() const { return std::make_shared<Clock>(); }
    template<class T,class F> typename Subscription<T>::SharedPtr create_subscription(const char*,QoS,F cb) {
        test::callback<T> = cb;
        return std::make_shared<Subscription<T>>();
    }
    template<class T> typename Publisher<T>::SharedPtr create_publisher(const char*,int) {
        return std::make_shared<Publisher<T>>();
    }
    template<class D,class F> TimerBase::SharedPtr create_wall_timer(D,F cb) {
        auto timer=std::make_shared<TimerBase>(); timer->callback=cb;
        timers_.push_back(timer); return timer;
    }
    void fire_timers() { for(auto& timer:timers_) timer->callback(); }
private:
    std::vector<TimerBase::SharedPtr> timers_;
};
}
#define RCLCPP_INFO(logger, ...) ::rclcpp::test::log(__VA_ARGS__)
#define RCLCPP_ERROR(logger, ...) ::rclcpp::test::log(__VA_ARGS__)
