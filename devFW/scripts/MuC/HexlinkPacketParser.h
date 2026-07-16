#ifndef HEXLINK_PACKET_PARSER_H
#define HEXLINK_PACKET_PARSER_H

#include <Arduino.h>
#include <stdint.h>
#include <string.h>

#include "SerialBuffer.h"
#include "hexlink.h"

class HexlinkPacketParser
{
public:
    using DispatchFn = void (*)(uint8_t source, const uint8_t *packet);

    HexlinkPacketParser(uint8_t source, DispatchFn dispatch)
        : source_(source), dispatch_(dispatch)
    {
    }

    void processBuffer(SerialBuffer &buffer, uint8_t maxFrames)
    {
        uint8_t framesChecked = 0;

        while (framesChecked < maxFrames && buffer.size() >= PACKET_LEN)
        {
            if (buffer[0] != START_BYTE)
            {
                if (!buffer.readBytesUntil(START_BYTE))
                {
                    return;
                }
            }

            if (buffer.size() < PACKET_LEN)
            {
                return;
            }

            if (buffer.peekBytes(frame_, PACKET_LEN) != PACKET_LEN)
            {
                return;
            }

            framesChecked++;

            if (!validPacket64(frame_))
            {
                crcErrors_++;
                buffer.discard(1);
                logWarning(
                    0,
                    "source=%u bad packet crc count=%lu",
                    (unsigned)source_,
                    (unsigned long)crcErrors_
                );
                continue;
            }

            trackSeq(frame_[SEQ_IDX]);
            rxPackets_++;

            buffer.discard(PACKET_LEN);
            dispatch_(source_, frame_);
        }
    }

    bool processBytes(const uint8_t *data, uint32_t len)
    {
        if (len != PACKET_LEN)
        {
            shortPackets_++;
            logWarning(
                0,
                "source=%u packet wrong len=%lu expected=%u count=%lu",
                (unsigned)source_,
                (unsigned long)len,
                (unsigned)PACKET_LEN,
                (unsigned long)shortPackets_
            );
            return true;
        }

        memcpy(frame_, data, PACKET_LEN);

        if (!validPacket64(frame_))
        {
            crcErrors_++;
            logWarning(
                0,
                "source=%u bad packet crc count=%lu",
                (unsigned)source_,
                (unsigned long)crcErrors_
            );
            return true;
        }

        trackSeq(frame_[SEQ_IDX]);
        rxPackets_++;
        dispatch_(source_, frame_);
        return true;
    }

private:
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
            const uint8_t missing = (uint8_t)(seq - nextSeq_);
            seqGaps_++;
            missingEstimate_ += missing;

            logWarning(
                seq,
                "source=%u packet loss expected_seq=%u got_seq=%u missing=%u gaps=%lu total_missing=%lu",
                (unsigned)source_,
                (unsigned)nextSeq_,
                (unsigned)seq,
                (unsigned)missing,
                (unsigned long)seqGaps_,
                (unsigned long)missingEstimate_
            );
        }

        nextSeq_ = (uint8_t)(seq + 1);
    }

    uint8_t source_;
    DispatchFn dispatch_;
    uint8_t frame_[PACKET_LEN];
    bool haveSeq_ = false;
    uint8_t nextSeq_ = 0;
    uint32_t rxPackets_ = 0;
    uint32_t crcErrors_ = 0;
    uint32_t shortPackets_ = 0;
    uint32_t seqGaps_ = 0;
    uint32_t missingEstimate_ = 0;
};

#endif // HEXLINK_PACKET_PARSER_H
