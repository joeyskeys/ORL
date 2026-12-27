#pragma once

#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace ORL
{

// Collects one viewport-click timeline and prints it when the pick and the
// following UI refresh have finished.
class PickTiming {
public:
    static PickTiming& instance()
    {
        static PickTiming timing;
        return timing;
    }

    bool active() const { return active_; }
    bool awaiting_ui() const { return active_ && awaiting_ui_; }

    void begin_click(double x, double y, std::size_t object_count)
    {
        active_ = true;
        awaiting_ui_ = false;
        pick_frames_ = 0;
        click_x_ = x;
        click_y_ = y;
        object_count_ = object_count;
        result_.clear();
        events_.clear();
        start_ = clock::now();
        add("click_received", 0.0);
        std::cout << "Click pick: begin x=" << x << " y=" << y
                  << " objects=" << object_count << '\n';
        std::cout.flush();
    }

    void add(std::string_view name, double duration_ms)
    {
        if (!active_) {
            return;
        }
        events_.push_back(Event{
            std::string{name},
            duration_ms,
            elapsed_ms(start_, clock::now())});
    }

    void note(std::string_view name)
    {
        add(name, 0.0);
    }

    void selection_applied(std::string_view result)
    {
        if (!active_) {
            return;
        }
        result_ = std::string{result};
        add("selection_applied", 0.0);
        awaiting_ui_ = true;
    }

    void abort(std::string_view reason)
    {
        if (!active_) {
            return;
        }
        result_ = std::string{reason};
        add("aborted", 0.0);
        finish();
    }

    void begin_pick_frame()
    {
        if (!active_) {
            return;
        }
        ++pick_frames_;
    }

    void note_frame_ui(
        double scene_inputs_ms,
        double node_graph_ms,
        double hierarchy_ms,
        double property_ms)
    {
        if (!active_ || pick_frames_ <= 0) {
            return;
        }
        const std::string prefix = "frame" + std::to_string(pick_frames_);
        add(prefix + "_ui_scene_inputs", scene_inputs_ms);
        add(prefix + "_ui_node_graph", node_graph_ms);
        add(prefix + "_ui_hierarchy", hierarchy_ms);
        add(prefix + "_ui_property", property_ms);
    }

    void note_begin_frame(
        double begin_frame_ms,
        double fence_wait_ms,
        double acquire_ms,
        double image_fence_wait_ms)
    {
        if (!active_) {
            return;
        }
        if (pick_frames_ <= 0) {
            ++pick_frames_;
        }
        const std::string prefix = "frame" + std::to_string(pick_frames_);
        add(prefix + "_begin_frame", begin_frame_ms);
        add(prefix + "_fence_wait", fence_wait_ms);
        add(prefix + "_acquire", acquire_ms);
        add(prefix + "_image_fence_wait", image_fence_wait_ms);
    }

    void note_frame(double viewport_update_ms, double end_frame_ms, double whole_frame_ms)
    {
        if (!active_) {
            return;
        }
        if (pick_frames_ <= 0) {
            ++pick_frames_;
        }
        const std::string prefix = "frame" + std::to_string(pick_frames_);
        add(prefix + "_viewport_update", viewport_update_ms);
        add(prefix + "_end_frame", end_frame_ms);
        add(prefix + "_whole", whole_frame_ms);
    }

    void note_ui_refresh(
        double scene_inputs_ms,
        double node_graph_ms,
        double hierarchy_ms,
        double property_ms)
    {
        if (!awaiting_ui()) {
            return;
        }
        add("ui_scene_inputs", scene_inputs_ms);
        add("ui_node_graph", node_graph_ms);
        add("ui_hierarchy", hierarchy_ms);
        add("ui_property", property_ms);
        finish();
    }

private:
    using clock = std::chrono::steady_clock;

    struct Event {
        std::string name;
        double duration_ms = 0.0;
        double since_click_ms = 0.0;
    };

    static double elapsed_ms(clock::time_point start, clock::time_point end)
    {
        return std::chrono::duration<double, std::milli>(end - start).count();
    }

    void finish()
    {
        const double total_ms = elapsed_ms(start_, clock::now());
        const auto flags = std::cout.flags();
        const auto precision = std::cout.precision();
        std::cout << std::fixed << std::setprecision(2)
                  << "Click pick timing: x=" << click_x_
                  << " y=" << click_y_
                  << " objects=" << object_count_
                  << " result=" << (result_.empty() ? "unknown" : result_)
                  << " total=" << total_ms << " ms\n";
        for (const auto& event : events_) {
            const bool is_count = event.name == "mesh_hits"
                || event.name == "joint_hits"
                || event.name == "rig_hits"
                || event.name.find("hit_count") != std::string::npos
                || event.name.find("instances") != std::string::npos
                || event.name.find("scissor_") != std::string::npos;
            const bool is_size = event.name.find("_mb") != std::string::npos;
            std::cout << "  " << event.name << ": ";
            if (is_count) {
                std::cout << static_cast<std::uint64_t>(event.duration_ms);
            } else if (is_size) {
                std::cout << event.duration_ms << " MB";
            } else {
                std::cout << event.duration_ms << " ms";
            }
            std::cout << "  (t+" << event.since_click_ms << " ms)\n";
        }
        std::cout.flags(flags);
        std::cout.precision(precision);
        std::cout.flush();
        active_ = false;
        awaiting_ui_ = false;
    }

    bool active_ = false;
    bool awaiting_ui_ = false;
    int pick_frames_ = 0;
    double click_x_ = 0.0;
    double click_y_ = 0.0;
    std::size_t object_count_ = 0;
    std::string result_;
    clock::time_point start_{};
    std::vector<Event> events_;
};

class PickTimingScope {
public:
    explicit PickTimingScope(std::string name)
        : name_(std::move(name))
        , start_(std::chrono::steady_clock::now())
        , active_(PickTiming::instance().active())
    {
    }

    ~PickTimingScope()
    {
        if (!active_) {
            return;
        }
        const double duration_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start_).count();
        PickTiming::instance().add(name_, duration_ms);
    }

    PickTimingScope(const PickTimingScope&) = delete;
    PickTimingScope& operator=(const PickTimingScope&) = delete;

private:
    std::string name_;
    std::chrono::steady_clock::time_point start_;
    bool active_ = false;
};

} // namespace ORL
