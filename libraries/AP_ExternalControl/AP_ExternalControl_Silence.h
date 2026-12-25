#pragma once

#include <stdint.h>

/*
  Vortex: the texts about a companion that is silent while the loss action does
  not guard it.

  The loss action has its own text. It acts while the companion has the control
  and showed itself in it. With DDS_LOSS_WAIT it also acts in a hold that the
  companion selected itself. In each other state this class gives the text. It
  gives no action.

  A silence starts when the last heartbeat is older than DDS_HB_TIMEOUT. The
  next heartbeat ends it.
  - Each silence has one warning at most, and only while the vehicle is armed.
    On the ground a companion can stop, for example for an update. If the
    vehicle arms and the companion is still silent, the warning comes then.
  - The text of the loss action is the text of its silence. No warning comes
    after it, also when the companion does not have the control any more.
  - The next heartbeat gives a second text, only if the warning came. It also
    comes after a disarm and when the companion has the control again: the
    station must know that the state of the warning ended.
  - With a bad link a new warning comes TEXT_SPACING_MS after the last one, and
    not earlier. A silence that continues is not lost: its warning comes late.

  The class uses only its arguments, so that a unit test can prove it. The
  caller has a semaphore for it.
 */
class AP_ExternalControl_Silence
{
public:
    // the shortest time between two warnings
    static constexpr uint32_t TEXT_SPACING_MS = 30000;

    struct Input {
        bool heard;         // a heartbeat came since the boot
        uint32_t beat_ms;   // the time of the last heartbeat
        bool armed;
        bool guarded;       // the loss action acts if the companion stays silent
        bool loss;          // the loss action starts now, and it gives its text
    };

    enum class Text : uint8_t {
        NONE,
        SILENT,             // the warning
        BACK,               // a heartbeat came after the warning
    };

    // Call it regularly. timeout_ms: the time limit of the heartbeat, 0 for none
    Text update(uint32_t now_ms, const Input &in, uint32_t timeout_ms)
    {
        Text text = Text::NONE;
        if (told && in.beat_ms != told_beat_ms) {
            // a new heartbeat ended the silence
            told = false;
            if (warned) {
                text = Text::BACK;
            }
            warned = false;
        }
        if (in.loss) {
            told = true;
            told_beat_ms = in.beat_ms;
        }
        if (told || !in.heard || !in.armed || in.guarded) {
            return text;
        }
        if (timeout_ms == 0 || now_ms - in.beat_ms <= timeout_ms) {
            return text;
        }
        if (spacing && now_ms - warning_ms < TEXT_SPACING_MS) {
            return text;
        }
        told = true;
        told_beat_ms = in.beat_ms;
        warned = true;
        spacing = true;
        warning_ms = now_ms;
        return Text::SILENT;
    }

private:
    bool told = false;          // the silence after the heartbeat of told_beat_ms has its text
    uint32_t told_beat_ms = 0;
    bool warned = false;        // that text, or one before it in the same silence, is the warning
    bool spacing = false;       // the time below is valid
    uint32_t warning_ms = 0;    // the last warning
};
