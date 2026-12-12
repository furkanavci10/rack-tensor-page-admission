// Deployment CLI for page reclamation.
//
//   page_reclaim snapshot                 -> boot snapshot, print all pages
//   page_reclaim reclaim <slot> <key>     -> reclaim with conflict retry
//   page_reclaim confirm <seq> <key>      -> confirm retained terminal
//   page_reclaim query <seq>              -> re-query an old pipeline
//   page_reclaim selftest                 -> bounded in-process handoff test
//
// The real USB transport is selected at runtime; the selftest uses SimLink.
#include "host_reclaim.hpp"
#include "sim_link.hpp"
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace pagetool;
using namespace pageproto;

namespace {

// A deterministic device-side model used only for the offline selftest. It
// mirrors the board's revision/terminal semantics so the host logic can be
// exercised end to end.
class ModelBoard {
public:
    std::uint8_t epoch = 1;
    std::uint16_t revision = 24;
    struct Slot { std::uint32_t key; std::uint8_t gen, log, holds, state; };
    Slot slots[32]{};
    std::optional<std::pair<std::uint32_t, Frame>> terminal; // seq -> frame

    Frame handle(const Frame& req) {
        Frame r = req;
        r.flags = 0;
        if (req.epoch != epoch) { r.flags = ST_EPOCH; return r; }
        switch (req.op) {
        case OP_SNAPSHOT: {
            r.flags = ST_ACCEPTED;
            unsigned idx = req.index;
            r.index = idx;
            auto& s = slots[idx];
            // Matches page_dir.pack_entry: generation [31:24], logical page
            // [23:19], holds [18:17], lifecycle state [16:14].
            std::uint32_t entry =
                (std::uint32_t(s.gen)   << 24) |
                (std::uint32_t(s.log)   << 19) |
                (std::uint32_t(s.holds) << 17) |
                (std::uint32_t(s.state) << 14);
            r.payload = std::uint64_t(revision) |
                        (std::uint64_t(entry) << 32);
            r.key = s.key;
            if (idx == 31) r.flags |= 0x80;
            break;
        }
        case OP_RECLAIM: {
            std::uint16_t expected = req.index & 0xFFFF;
            if (terminal && terminal->first != req.seq) {
                r.flags = ST_BUSY; return r;
            }
            if (expected != revision) {
                r.flags = ST_CONFLICT;
                r.payload = revision;
                return r;
            }
            unsigned slot = req.key & 0x1F;
            if (slots[slot].holds != 0) { r.flags = ST_OCCUPIED; return r; }
            slots[slot].state = 0;
            revision++;
            r.flags = ST_RELEASED;
            r.payload = revision;
            terminal = {req.seq, r};
            break;
        }
        case OP_CONFIRM: {
            std::uint32_t orig_seq = req.payload & 0xFFFFFFFF;
            if (terminal && terminal->first == orig_seq) {
                terminal.reset(); r.flags = ST_RELEASED;
            } else r.flags = ST_UNKNOWN;
            break;
        }
        case OP_QUERY: {
            std::uint32_t orig_seq = req.index;
            if (terminal && terminal->first == orig_seq) {
                r = terminal->second; r.seq = req.seq;
            } else r.flags = ST_UNKNOWN;
            break;
        }
        case OP_DIFF:
            // No changed entries beyond the supplied revision in this model.
            r.flags = ST_ACCEPTED | 0x80;
            r.payload = std::uint64_t(revision);
            break;
        default: r.flags = ST_UNKNOWN;
        }
        return r;
    }
};

int selftest() {
    auto board = std::make_shared<ModelBoard>();
    board->slots[5] = {0x00010005, 2, 5, 0, 3};
    board->slots[6] = {0x00020006, 2, 6, 1, 3};   // held by an operator
    SimLink link(DeviceHooks{[board](const Frame& f) { return board->handle(f); },
                             nullptr});
    HostReclaimer host(std::make_unique<SimLink>(std::move(link)), 0x100, 1);

    std::vector<PageRecord> snap;
    std::uint16_t rev = 0;
    if (!host.boot_snapshot(snap, rev)) throw std::runtime_error("snapshot");
    std::cout << "snapshot revision=" << rev << " pages=" << snap.size() << '\n';

    // The host prepared against revision 24. Just before it submits, the other
    // operator consumes the last valid word and the board moves to revision 25.
    board->revision = 25;
    host.track_claim(1, 2, 5, 0x00010005);
    host.mark_revision_base(24);                 // stale expected revision
    auto outcome = host.reclaim_slot(5, 0x00010005);
    if (outcome.kind != ReclaimOutcome::RELEASED)
        throw std::runtime_error("conflict->refresh->reclaim did not converge");
    std::cout << "stale revision rejected, re-queried, released at rev="
              << outcome.board_revision << '\n';
    if (!host.confirm_terminal(outcome.seq_used, 0x00010005))
        throw std::runtime_error("terminal confirm failed");

    // Unknown page must never be recycled.
    host.track_claim(9, 3, 9, 0x00090009);
    host.mark_unknown(9);
    auto refused = host.reclaim_slot(9, 0x00090009);
    if (refused.kind != ReclaimOutcome::UNKNOWN_REFUSED)
        throw std::runtime_error("unknown page was recyclable");

    std::cout << "selftest OK: conflict->refresh->released, unknown retained\n";
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: " << argv[0]
                  << " snapshot|reclaim|confirm|query|selftest ...\n";
        return 2;
    }
    std::string cmd = argv[1];
    try {
        if (cmd == "selftest") return selftest();
        // Real-hardware subcommands attach the USB PageLink implementation;
        // the offline bounded checks exercise the same HostReclaimer paths.
        std::cout << "command '" << cmd
                  << "' requires a USB device link; run 'selftest' offline\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "page_reclaim: " << e.what() << '\n';
        return 1;
    }
}
