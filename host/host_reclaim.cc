#include "host_reclaim.hpp"
#include <iostream>

namespace pagetool {

using namespace pageproto;

Frame HostReclaimer::transact(const Frame& req, bool& ok) {
    ok = false;
    // A frame torn before full acceptance has no board effect; retry on a
    // restored link using the same sequence so an accepted terminal is never
    // duplicated.
    for (int attempt = 0; attempt < 3; ++attempt) {
        if (!link_->linked()) link_->link_up();
        if (link_->send(req)) {
            auto reply = link_->recv();
            if (reply) {
                ok = true;
                return *reply;
            }
        }
        // Link loss: re-query the same pipeline before any new business.
        link_->link_down();
        link_->link_up();
        Frame q;
        q.op = OP_QUERY; q.epoch = epoch_; q.seq = req.seq;
        q.key = req.key; q.index = req.seq;
        if (link_->send(q)) {
            auto prior = link_->recv();
            if (prior && prior->status() != ST_UNKNOWN) {
                ok = true;
                return *prior;       // board already had the terminal
            }
        }
    }
    return Frame{};
}

bool HostReclaimer::boot_snapshot(std::vector<PageRecord>& out,
                                  std::uint16_t& rev) {
    Frame req;
    req.op = OP_SNAPSHOT; req.epoch = epoch_; req.seq = next_seq();
    req.key = 0; req.index = 0;
    out.clear();
    for (int cursor = 0; cursor < 32; ++cursor) {
        req.index = cursor;
        bool ok = false;
        Frame reply = transact(req, ok);
        if (!ok) return false;
        if (reply.status() == ST_BUSY) continue;       // another snapshot
        if (reply.epoch != epoch_) return false;       // real reset happened
        // payload low 16 = frozen revision; upper 32 = packed directory entry
        // matching page_dir.snap_entry (state in its low 3 bits).
        last_revision_ = static_cast<std::uint16_t>(reply.payload & 0xFFFFu);
        auto e = SnapEntry::decode(
            static_cast<std::uint32_t>(reply.payload >> 32));
        if (cursor == 0) rev = last_revision_;
        if (e.state != 0) {
            PageRecord r;
            r.generation = e.generation; r.logpage = e.logpage;
            r.holds = e.holds; r.state = e.state; r.physical =
                static_cast<std::uint8_t>(cursor);
            r.ticket = static_cast<std::uint16_t>(reply.key >> 16);
            r.full_key = reply.key;
            out.push_back(r);
        }
        if (reply.last_segment()) break;
    }
    rev = last_revision_;
    return true;
}

bool HostReclaimer::read_diff(std::uint16_t since_rev,
                              std::vector<PageRecord>& changed) {
    Frame req;
    req.op = OP_DIFF; req.epoch = epoch_; req.seq = next_seq();
    req.index = since_rev;
    changed.clear();
    bool ok = false;
    Frame reply = transact(req, ok);
    if (!ok) return false;
    if (reply.status() == ST_CONFLICT) {
        last_revision_ = static_cast<std::uint16_t>(reply.payload);
        return false;                  // caller must re-snapshot
    }
    // Diff returns packed changed entries; an empty diff is a single last
    // segment frame and still counts as a successful re-query.
    while (reply.status() == ST_ACCEPTED) {
        auto e = SnapEntry::decode(
            static_cast<std::uint32_t>(reply.payload >> 32));
        if (e.state != 0) {
            PageRecord r;
            r.generation = e.generation; r.logpage = e.logpage;
            r.holds = e.holds; r.state = e.state;
            r.physical = static_cast<std::uint8_t>(reply.index & 0x1F);
            r.ticket = static_cast<std::uint16_t>(reply.key >> 16);
            r.full_key = reply.key;
            changed.push_back(r);
        }
        last_revision_ = static_cast<std::uint16_t>(reply.payload & 0xFFFFu);
        if (reply.last_segment()) break;
        auto more = link_->recv();
        if (!more) return false;
        reply = *more;
    }
    return true;
}

ReclaimOutcome HostReclaimer::reclaim_slot(std::uint8_t physical,
                                           std::uint32_t full_key,
                                           int max_retries) {
    (void)physical;                // identity carried by the full key
    ReclaimOutcome result;
    for (int attempt = 0; attempt <= max_retries; ++attempt) {
        // Never reclaim a page we cannot verify.
        auto it = records_.find(full_key >> 16);
        if (it != records_.end() && it->second.unknown) {
            result.kind = ReclaimOutcome::UNKNOWN_REFUSED;
            return result;
        }
        Frame req;
        req.op = OP_RECLAIM; req.epoch = epoch_; req.seq = next_seq();
        req.key = full_key;
        req.index = last_revision_;             // expected revision
        req.payload = host_id_;
        bool ok = false;
        Frame reply = transact(req, ok);
        result.seq_used = req.seq;
        if (!ok) { result.kind = ReclaimOutcome::LINK_LOST; return result; }
        if (reply.epoch != epoch_) {
            result.kind = ReclaimOutcome::EPOCH_FAULT; return result;
        }
        result.board_revision =
            static_cast<std::uint16_t>(reply.payload & 0xFFFFu);
        switch (reply.status()) {
        case ST_RELEASED:
            last_revision_ = result.board_revision;
            pending_terminal_seq_ = req.seq;
            result.kind = ReclaimOutcome::RELEASED;
            return result;
        case ST_CONFLICT: {
            // Revision moved: re-claim facts via diff, then retry with the
            // board's current revision.
            last_revision_ = result.board_revision;
            std::vector<PageRecord> changed;
            if (!read_diff(result.board_revision, changed)) {
                result.kind = ReclaimOutcome::CONFLICT; return result;
            }
            for (auto& c : changed) {
                if (c.full_key == full_key && c.holds != 0) {
                    result.kind = ReclaimOutcome::OCCUPIED; return result;
                }
            }
            continue;
        }
        case ST_OCCUPIED:
            result.kind = ReclaimOutcome::OCCUPIED; return result;
        case ST_BUSY:
            result.kind = ReclaimOutcome::BUSY; return result;
        default:
            result.kind = ReclaimOutcome::CONFLICT; return result;
        }
    }
    result.kind = ReclaimOutcome::CONFLICT;
    return result;
}

bool HostReclaimer::confirm_terminal(std::uint32_t original_seq,
                                     std::uint32_t full_key) {
    Frame req;
    req.op = OP_CONFIRM; req.epoch = epoch_; req.seq = next_seq();
    req.key = full_key;
    req.payload = (static_cast<std::uint64_t>(host_id_) << 32) | original_seq;
    bool ok = false;
    Frame reply = transact(req, ok);
    if (ok && reply.status() == ST_RELEASED) {
        if (pending_terminal_seq_ && *pending_terminal_seq_ == original_seq)
            pending_terminal_seq_.reset();
        return true;
    }
    return false;
}

std::optional<Frame> HostReclaimer::query_pipeline(std::uint32_t original_seq) {
    Frame req;
    req.op = OP_QUERY; req.epoch = epoch_; req.seq = next_seq();
    req.index = original_seq;
    bool ok = false;
    Frame reply = transact(req, ok);
    return ok ? std::optional<Frame>{reply} : std::nullopt;
}

void HostReclaimer::track_claim(std::uint16_t ticket, std::uint8_t generation,
                                std::uint8_t logpage, std::uint32_t full_key) {
    PageRecord r;
    r.ticket = ticket; r.generation = generation; r.logpage = logpage;
    r.full_key = full_key;
    records_.emplace(ticket, r);
    references_[ticket]++;
}

void HostReclaimer::release_reference(std::uint16_t ticket) {
    auto it = references_.find(ticket);
    if (it != references_.end() && it->second > 0) --it->second;
}

bool HostReclaimer::has_references(std::uint16_t ticket) const {
    auto it = references_.find(ticket);
    return it != references_.end() && it->second > 0;
}

void HostReclaimer::mark_unknown(std::uint16_t ticket) {
    auto it = records_.find(ticket);
    if (it != records_.end()) it->second.unknown = true;
}

} // namespace pagetool
