#ifndef HEXLINK_SERIAL_RX_H
#define HEXLINK_SERIAL_RX_H

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

#include "HexlinkPacketParser.h"
#include "SerialBuffer.h"

class HexlinkSerialRx
{
public:
    HexlinkSerialRx(uint8_t source, uint8_t *storage, size_t storageSize, HexlinkPacketParser::DispatchFn dispatch)
        : buffer_(storage, storageSize), parser_(source, dispatch)
    {
    }

    template <typename StreamType>
    void process(StreamType &stream, uint8_t maxFrames)
    {
        buffer_.readStream(stream);
        parser_.processBuffer(buffer_, maxFrames);
    }

private:
    SerialBuffer buffer_;
    HexlinkPacketParser parser_;
};

#endif // HEXLINK_SERIAL_RX_H
