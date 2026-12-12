// In-process simulated device link. It drives the exact page_controller
// register handshake (eight 32-bit words per frame) through a small
// software model of the device-side protocol state, allowing the host tool's
// reclamation logic to be bounded-tested without USB hardware. A second
// implementation backed by VPI/real hardware shares the PageLink interface.
#pragma once
#include "host_reclaim.hpp"
#include <deque>
#include <functional>

namespace pagetool {

// Device-model callbacks supplied by the simulation harness.
struct DeviceHooks {
    // Deliver one fully-accepted frame to the device model, get a reply frame.
    std::function<Frame(const Frame&)> on_frame;
    // Optional hook fired when the physical link transitions down/up.
    std::function<void(bool up)> link_change;
};

class SimLink : public PageLink {
public:
    explicit SimLink(DeviceHooks hooks) : hooks_(std::move(hooks)) {}

    bool send(const Frame& f) override {
        if (!linked_) return false;
        // Model a frame torn mid-flight: drop_tail_ > 0 discards that many
        // final words, so the board never accepts the business frame.
        if (drop_tail_ > 0) {
            --drop_tail_;
            linked_ = false;
            if (hooks_.link_change) hooks_.link_change(false);
            return false;
        }
        pending_.push_back(f);
        return true;
    }

    std::optional<Frame> recv() override {
        if (!linked_ || pending_.empty()) return std::nullopt;
        Frame req = pending_.front();
        pending_.pop_front();
        Frame reply = hooks_.on_frame(req);
        return reply;
    }

    void link_down() override {
        linked_ = false;
        if (hooks_.link_change) hooks_.link_change(false);
    }
    void link_up() override {
        linked_ = true;
        if (hooks_.link_change) hooks_.link_change(true);
    }
    bool linked() const override { return linked_; }

    // Test control: arrange for the next send to tear before the last word.
    void tear_next(int tail_words = 1) { drop_tail_ = tail_words; }

private:
    DeviceHooks hooks_;
    std::deque<Frame> pending_;
    bool linked_ = true;
    int  drop_tail_ = 0;
};

} // namespace pagetool
