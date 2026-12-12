// Host-side page reclamation tool.
//
// Responsibilities (per the field protocol):
//   * boot by requesting a snapshot, reading every allocation ticket, page
//     generation and active operator, then driving reclamation with the
//     snapshot sequence/revision;
//   * track each page's surviving references and owning generation by the
//     ticket of the first successful claim;
//   * if the board rejects a reclaim because the revision moved, re-read the
//     diff and re-claim the facts before retrying;
//   * a page whose prior publication cannot be verified after a restart stays
//     UNKNOWN -- it is never silently turned into reusable space;
//   * USB drops are tolerated: a terminal already accepted by the board is
//     re-queried by the same pipeline (idempotent), never double-released.
//
// The transport is abstracted behind PageLink so the same code runs against
// the Verilated/simulated device and a real USB-backed implementation.
#pragma once
#include "page_proto.hpp"
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace pagetool {

using pageproto::Frame;

// Abstract bidirectional 32-byte frame transport.
class PageLink {
public:
    virtual ~PageLink() = default;
    // Send one complete frame; returns false if the link dropped before the
    // whole frame was accepted (no business effect on the board).
    virtual bool send(const Frame& f) = 0;
    // Receive one complete frame; nullopt on link drop / timeout.
    virtual std::optional<Frame> recv() = 0;
    virtual void link_down() = 0;
    virtual void link_up() = 0;
    virtual bool linked() const = 0;
};

struct PageRecord {
    std::uint32_t full_key = 0;       // business key (ticket in high half)
    std::uint16_t ticket = 0;         // first successful claim ticket
    std::uint8_t  generation = 0;
    std::uint8_t  logpage = 0;
    std::uint8_t  physical = 0;
    std::uint8_t  holds = 0;
    std::uint8_t  state = 0;
    bool          unknown = false;   // unverifiable after restart
};

struct ReclaimOutcome {
    enum Kind { RELEASED, CONFLICT, OCCUPIED, BUSY, EPOCH_FAULT, LINK_LOST,
                UNKNOWN_REFUSED } kind;
    std::uint16_t board_revision = 0;
    std::uint32_t seq_used = 0;
};

class HostReclaimer {
public:
    explicit HostReclaimer(std::unique_ptr<PageLink> link,
                           std::uint32_t host_id = 0x100,
                           std::uint8_t  epoch = 1)
        : link_(std::move(link)), host_id_(host_id), epoch_(epoch) {}

    // Full boot sequence: snapshot then internal reference bookkeeping.
    bool boot_snapshot(std::vector<PageRecord>& out, std::uint16_t& rev);

    // Re-read entries changed since a revision (0x32 diff).
    bool read_diff(std::uint16_t since_rev, std::vector<PageRecord>& changed);

    // Reclaim a physical slot, handling revision conflicts by re-querying.
    ReclaimOutcome reclaim_slot(std::uint8_t physical,
                                std::uint32_t full_key,
                                int max_retries = 4);

    // Confirm a retained terminal (0x34), idempotent.
    bool confirm_terminal(std::uint32_t original_seq, std::uint32_t full_key);

    // Query an in-flight pipeline after a USB drop (0x35).
    std::optional<Frame> query_pipeline(std::uint32_t original_seq);

    // Reference tracking keyed by the first successful claim ticket.
    void track_claim(std::uint16_t ticket, std::uint8_t generation,
                     std::uint8_t logpage, std::uint32_t full_key);
    void release_reference(std::uint16_t ticket);
    bool has_references(std::uint16_t ticket) const;
    const std::map<std::uint16_t, PageRecord>& records() const {
        return records_;
    }

    // Mark a page unverifiable: it must remain unknown, never recycled.
    void mark_unknown(std::uint16_t ticket);

    std::uint32_t next_seq() { return ++seq_counter_; }
    std::uint16_t last_revision() const { return last_revision_; }
    // Pin the expected revision used by the next reclaim, so a snapshot taken
    // before a concurrent board change can be proven stale.
    void mark_revision_base(std::uint16_t rev) { last_revision_ = rev; }

private:
    Frame transact(const Frame& req, bool& ok);
    std::unique_ptr<PageLink> link_;
    std::uint32_t host_id_;
    std::uint8_t  epoch_;
    std::uint32_t seq_counter_ = 0;
    std::uint16_t last_revision_ = 0;
    std::map<std::uint16_t, PageRecord> records_;
    std::map<std::uint16_t, unsigned> references_;
    // One retained unconfirmed terminal, mirroring the board's single slot.
    std::optional<std::uint32_t> pending_terminal_seq_;
};

} // namespace pagetool
