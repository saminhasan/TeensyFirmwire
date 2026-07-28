// HexlinkHS receive path - one instance per inbound link.
//
// A power-of-two ring buffer drained by a resyncing framer. Each instance
// owns its storage (devFW passed an external array plus a size, and had its
// power-of-two static_assert commented out, so a non-power-of-two size would
// have silently corrupted the mask arithmetic); here the size is a template
// parameter and the assert is real.
//
// Per-link counters (rxPackets / crcErrors / seqGaps) are what STATUS and
// LINK_STATS report. They are only meaningful because every transmitter
// drives exactly one destination from one TxLink - see hexlink_hs.h.

#ifndef HEXLINK_RX_H
#define HEXLINK_RX_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "hexlink_hs.h"

#ifdef ARDUINO
#include <Arduino.h>
#endif

// Bytes of garbage a single process() call may chew through while resyncing.
// Without a cap, a fully corrupted buffer would run a CRC over every byte
// offset in one pass and overrun the control loop's idle window.
constexpr size_t RESYNC_BUDGET_BYTES = 256;

template <size_t N>
class HexlinkRx
{
    static_assert(N >= PACKET_LEN, "buffer must hold at least one packet");
    static_assert((N & (N - 1)) == 0, "buffer size must be a power of two");

public:
    using DispatchFn = void (*)(uint8_t source, const uint8_t *packet);

    HexlinkRx(uint8_t source, DispatchFn dispatch) : source_(source), dispatch_(dispatch) {}

    uint32_t rxPackets() const { return rxPackets_; }
    uint32_t crcErrors() const { return crcErrors_; }
    uint32_t seqGaps() const { return seqGaps_; }
    uint32_t missingEstimate() const { return missingEstimate_; }
    size_t buffered() const { return count_; }
    uint32_t overruns() const { return overruns_; }

    void resetStats()
    {
        rxPackets_ = crcErrors_ = seqGaps_ = missingEstimate_ = overruns_ = 0;
        haveSeq_ = false;
    }

#ifdef ARDUINO
    // Drain the stream into the ring, then dispatch up to maxFrames packets.
    template <typename StreamType>
    void process(StreamType &stream, uint8_t maxFrames)
    {
        fill(stream);
        drain(maxFrames);
    }

    template <typename StreamType>
    size_t fill(StreamType &stream)
    {
        const size_t available = (size_t)stream.available();

        if (!available)
        {
            return 0;
        }

        const size_t space = N - count_;

        if (!space)
        {
            overruns_++;
            return 0;
        }

        if (available > space)
        {
            overruns_++;
        }

        size_t toRead = available < space ? available : space;
        size_t read = 0;

        // At most two contiguous spans: head to end of array, then wrap.
        while (toRead)
        {
            const size_t headToEnd = N - head_;
            const size_t chunk = toRead < headToEnd ? toRead : headToEnd;
            const size_t got = stream.readBytes((char *)(buf_ + head_), chunk);

            head_ = (head_ + got) & MASK;
            count_ += got;
            read += got;
            toRead -= got;

            if (got < chunk)
            {
                break;  // stream ran dry early
            }
        }

        return read;
    }
#endif

    // Feed bytes in directly. Used by the host-side simulator and tests, which
    // have no Stream to read from.
    size_t push(const uint8_t *data, size_t len)
    {
        const size_t space = N - count_;

        if (len > space)
        {
            overruns_++;
            len = space;
        }

        for (size_t i = 0; i < len; i++)
        {
            buf_[head_] = data[i];
            head_ = (head_ + 1) & MASK;
        }

        count_ += len;
        return len;
    }

    // Frame, verify and dispatch. Only successfully dispatched packets count
    // against maxFrames; a CRC failure costs resync budget instead, so a
    // corrupted burst gets cleaned up promptly rather than one byte per call.
    void drain(uint8_t maxFrames)
    {
        uint8_t dispatched = 0;
        size_t resyncBudget = RESYNC_BUDGET_BYTES;

        while (dispatched < maxFrames && count_ >= PACKET_LEN)
        {
            if (at(0) != START_BYTE)
            {
                const size_t skipped = seekStart(resyncBudget);

                if (!skipped)
                {
                    return;  // no start byte within budget, or buffer drained
                }

                resyncBudget -= skipped;

                if (count_ < PACKET_LEN)
                {
                    return;
                }
            }

            peek(frame_, PACKET_LEN);

            if (!validPacket(frame_))
            {
                // A whole frame's worth of bytes started with 0xA5 but failed
                // CRC. Deliberately no logging here: answering a corrupting
                // link with extra packets is a positive feedback loop, and it
                // is what produced the 2026-07 scheduler fault in devFW. The
                // counter is the report.
                crcErrors_++;
                discard(1);

                if (resyncBudget == 0)
                {
                    return;
                }

                resyncBudget--;
                continue;
            }

            trackSeq(frame_[SEQ_IDX]);
            rxPackets_++;
            discard(PACKET_LEN);
            dispatched++;

            if (dispatch_)
            {
                dispatch_(source_, frame_);
            }
        }
    }

private:
    static constexpr size_t MASK = N - 1;

    uint8_t at(size_t index) const { return buf_[(tail_ + index) & MASK]; }

    void discard(size_t n)
    {
        const size_t d = n < count_ ? n : count_;
        tail_ = (tail_ + d) & MASK;
        count_ -= d;
    }

    void peek(uint8_t *dest, size_t n) const
    {
        const size_t toEnd = N - tail_;
        const size_t first = n < toEnd ? n : toEnd;

        memcpy(dest, buf_ + tail_, first);

        if (first < n)
        {
            memcpy(dest + first, buf_, n - first);
        }
    }

    // Advance the tail to the next START_BYTE without consuming it. Returns
    // the number of bytes skipped, or 0 if none was found within budget.
    size_t seekStart(size_t budget)
    {
        const size_t limit = count_ < budget ? count_ : budget;

        for (size_t i = 0; i < limit; i++)
        {
            if (at(i) == START_BYTE)
            {
                discard(i);
                return i ? i : 1;  // report progress even when already aligned
            }
        }

        discard(limit);
        return 0;
    }

    // A contiguous stream means each packet's sequence is its predecessor's
    // plus one. Anything else is loss, and the uint8 difference bounds how
    // many packets went missing (up to a 256-packet wrap).
    void trackSeq(uint8_t seq)
    {
        if (!haveSeq_)
        {
            haveSeq_ = true;
            nextSeq_ = (uint8_t)(seq + 1);
            return;
        }

        if (seq != nextSeq_)
        {
            seqGaps_++;
            missingEstimate_ += (uint8_t)(seq - nextSeq_);
        }

        nextSeq_ = (uint8_t)(seq + 1);
    }

    uint8_t buf_[N] = {};
    uint8_t frame_[PACKET_LEN] = {};

    size_t head_ = 0;
    size_t tail_ = 0;
    size_t count_ = 0;

    uint8_t source_;
    DispatchFn dispatch_;

    bool haveSeq_ = false;
    uint8_t nextSeq_ = 0;

    uint32_t rxPackets_ = 0;
    uint32_t crcErrors_ = 0;
    uint32_t seqGaps_ = 0;
    uint32_t missingEstimate_ = 0;
    uint32_t overruns_ = 0;
};

#endif  // HEXLINK_RX_H
