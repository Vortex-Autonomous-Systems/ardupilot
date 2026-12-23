#pragma once

#include <stdint.h>

/*
  Vortex F-9, F-21: the confirmation of a gripper command by a payload
  board. This class uses only its arguments (also for the time), so that a
  unit test can prove it. AP_Gripper_MAVLink uses it.

  The board answers each addressed DO_GRIPPER at once with one COMMAND_ACK,
  in the order received, and the ACK does not echo the action. So the order
  is the only pairing: an answer to a replaced or timed-out command must
  not set the state of the newer command (payload-mcu-mavlink SPEC 8.1).
 */
class AP_Gripper_Confirm {
public:
    enum class Action : uint8_t {
        RELEASE,
        GRAB,
    };

    enum class Outcome : uint8_t {
        NONE,       // not the answer of the waiting command: no change
        REFUSED,    // the board refused the waiting command
        RELEASED,   // the board accepted the release
        GRABBED,    // the board accepted the grab
    };

    // how long the board has to answer a command (ms). With no answer the
    // state becomes unknown (neutral); the command is not sent again.
    static constexpr uint32_t ANSWER_TIMEOUT_MS = 3000;

    // how long a sent command can still be paired with an answer (ms). The
    // board answers at once, so an answer later than this is out of contract.
    // The expiry stops one lost answer from shifting all later pairings
    static constexpr uint32_t STALE_MS = 5000;

    // a command went to the board. It replaces a command that still waits
    void sent(Action action, uint32_t now_ms)
    {
        expire(now_ms);
        command_seq++;
        push(command_seq, action, now_ms);
        current_seq = command_seq;
        pending_action = action;
        pending_ms = now_ms;
        waiting_for_answer = true;
    }

    // true while the answer of the last command is expected
    bool waiting() const { return waiting_for_answer; }

    // true one time, when the board gave no answer in ANSWER_TIMEOUT_MS
    bool timed_out(uint32_t now_ms)
    {
        if (!waiting_for_answer || now_ms - pending_ms <= ANSWER_TIMEOUT_MS) {
            return false;
        }
        waiting_for_answer = false;
        return true;
    }

    // an answer of the board
    Outcome answer(bool accepted, uint32_t now_ms)
    {
        // pair the answer with the oldest command that has no answer yet,
        // also when no answer is expected now: a late answer must use up its
        // own entry, so that it cannot be taken as the answer to a newer command
        expire(now_ms);
        if (skipped_answers > 0) {
            // the answer to a command that was dropped from a full list
            skipped_answers--;
            return Outcome::NONE;
        }
        SentCommand entry {};
        if (!pop(entry)) {
            // an answer to no command that the vehicle sent
            return Outcome::NONE;
        }
        if (!waiting_for_answer) {
            // the answer to a replaced or timed-out command
            return Outcome::NONE;
        }
        if (entry.seq != current_seq) {
            // The answer pairs with an older entry. The board answers at
            // once, so the older answer was lost (or the board never got that
            // command), and this answer can be the one of the waiting command.
            // It is a true answer for the waiting command only if the older
            // entry and each entry up to the waiting command asked the same
            // action: the board then did, or refused, that action, whichever
            // command this answer belongs to. A different action in between
            // (for example a release that lost its answer, then a grab) makes
            // the answer unclear. The waiting command then times out ("no
            // answer", the state is not known): never a false success.
            // F-21 (GR-3). A wire change that echoes the action in the ACK
            // would remove this limit.
            if (entry.action != pending_action || !all_are(pending_action)) {
                return Outcome::NONE;
            }
            // The rest of the list stays until its answers come or expire.
            // This answer can also be a late one of the older command. Then
            // the answers of the other commands still come, and they must
            // not pair with a later command of the other action
        }
        waiting_for_answer = false;
        if (!accepted) {
            return Outcome::REFUSED;
        }
        return pending_action == Action::RELEASE ? Outcome::RELEASED : Outcome::GRABBED;
    }

private:
    // The commands sent to the board, oldest first, to pair each answer
    // with its command
    struct SentCommand {
        uint32_t seq;       // the command's number (command_seq when sent)
        uint32_t sent_ms;   // when it was sent
        Action action;      // what the command asked
    };
    static constexpr uint8_t SENT_MAX = 4;
    SentCommand sent_commands[SENT_MAX] {};
    uint8_t sent_count = 0;

    // the last command, and whether its answer is still expected
    Action pending_action = Action::RELEASE;
    bool waiting_for_answer = false;
    uint32_t pending_ms = 0;

    // a number for each command sent; current_seq is the number of the
    // command whose answer is expected (valid while waiting_for_answer)
    uint32_t command_seq = 0;
    uint32_t current_seq = 0;

    // F-21 (GR-4): the entries that push() dropped when the list was
    // full. Their answers can still come, and each one must be used up
    // first, so that it cannot pair with a newer command. skipped_ms is
    // the send time of the newest one
    uint8_t skipped_answers = 0;
    uint32_t skipped_ms = 0;

    // remove the n oldest entries
    void remove_front(uint8_t n)
    {
        for (uint8_t i = n; i < sent_count; i++) {
            // each member: gcc gives a false warning about the unused bytes
            // of the structure if it copies the complete entry
            sent_commands[i - n].seq = sent_commands[i].seq;
            sent_commands[i - n].sent_ms = sent_commands[i].sent_ms;
            sent_commands[i - n].action = sent_commands[i].action;
        }
        sent_count -= n;
    }

    // remove the entries older than STALE_MS from the front
    void expire(uint32_t now_ms)
    {
        uint8_t n = 0;
        while (n < sent_count && now_ms - sent_commands[n].sent_ms > STALE_MS) {
            n++;
        }
        if (skipped_answers > 0 && now_ms - skipped_ms > STALE_MS) {
            // the same expiry for the dropped entries
            skipped_answers = 0;
        }
        remove_front(n);
    }

    // add an entry at the back; when the list is full, drop the oldest
    void push(uint32_t seq, Action action, uint32_t now_ms)
    {
        if (sent_count == SENT_MAX) {
            // F-21 (GR-4): the board still answers the dropped command, in
            // order. Count it, so that its answer is used up and the later
            // answers keep their own commands
            if (skipped_answers < UINT8_MAX) {
                skipped_answers++;
            }
            skipped_ms = sent_commands[0].sent_ms;
            remove_front(1);
        }
        sent_commands[sent_count].seq = seq;
        sent_commands[sent_count].sent_ms = now_ms;
        sent_commands[sent_count].action = action;
        sent_count++;
    }

    // remove the front entry; false if the list is empty
    bool pop(SentCommand &entry)
    {
        if (sent_count == 0) {
            return false;
        }
        entry = sent_commands[0];
        remove_front(1);
        return true;
    }

    // true if each entry in the list asked this action
    bool all_are(Action action) const
    {
        for (uint8_t i = 0; i < sent_count; i++) {
            if (sent_commands[i].action != action) {
                return false;
            }
        }
        return true;
    }
};
