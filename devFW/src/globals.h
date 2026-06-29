#ifndef GLOBALS_H
#define GLOBALS_H
#include <Arduino.h>
#include "SerialBuffer.h"
#include "hexlink.h"

static constexpr uint32_t TICK_US = 1000; // 1ms tick
static constexpr uint32_t TASK_START = 100; // 1ms tick
static constexpr uint32_t TASK_END = TICK_US - 100; // 100us window for tick processing

static IntervalTimer timer1Khz;
static elapsedMicros sinceTick;
volatile uint32_t tickCount;
volatile bool tickFlag, preFlag, postFlag;

void onTick() 
{
    sinceTick = 0;
    tickCount++;
    tickFlag = true;
}

bool inWindow() // true in the +100us to +900us window
{
    return ( TASK_START < sinceTick  && sinceTick < TASK_END);
}

constexpr size_t RX_BUFFER_SIZE = 1024; // Must remain a power of two.
uint8_t rxStorage[RX_BUFFER_SIZE];
SerialBuffer rxBuffer(rxStorage, RX_BUFFER_SIZE);

// ---- Variable-length packet parser ----
// Parses rxBuffer for valid hexlink packets (any length >= 6).
// Calls handler(pkt, len) for each valid packet found.

inline void parseSerialBuffer(SerialBuffer &buffer)
{
    while (buffer.size() >= 6) {
        // Find start byte
        if (buffer[0] != START_BYTE) {
            // Skip until next start byte or clear buffer
            bool found = false;
            for (size_t i = 1; i < buffer.size(); i++) {
                if (buffer[i] == START_BYTE) {
                    buffer.discard(i);
                    found = true;
                    break;
                }
            }
            if (!found) {
                buffer.discard(buffer.size()); // clear
                return;
            }
            continue;
        }

        // Try to find end byte + valid CRC for variable-length packet
        bool found = false;
        for (size_t i = 3; i < buffer.size() - 2; i++) {
            if (buffer[i] == END_BYTE) {
                size_t pktLen = i + 3; // end byte + 2-byte CRC
                uint8_t pkt[PACKET_SIZE]; // max local copy
                if (pktLen > PACKET_SIZE) {
                    // Packet too large for local buffer, discard and resync
                    buffer.discard(1);
                    found = true;
                    break;
                }
                buffer.peekBytes(pkt, pktLen);
                if (validPacket(pkt, pktLen)) {
                    buffer.discard(pktLen);
                    // --- HANDLE VALID PACKET HERE ---
                    // Example: processPacket(pkt, pktLen);
                    found = true;
                    break;
                }
            }
        }

        if (!found) {
            // No valid packet found starting at this position. Resync.
            bool nextStart = false;
            for (size_t i = 1; i < buffer.size(); i++) {
                if (buffer[i] == START_BYTE) {
                    buffer.discard(i);
                    nextStart = true;
                    break;
                }
            }
            if (!nextStart) {
                if (buffer.size() > 4096) {
                    buffer.discard(buffer.size()); // prevent unbounded growth
                }
                return; // need more data
            }
        }
    }
}

void preISR()
{

}

void ISR()
{
    // do something in the -900us to +100us window
    // ...sendAll()
}

void postISR()
{

}

void awaitTick()
{
    if(!preFlag && !postFlag && !tickFlag)
    {
        preISR();
        preFlag = true;
    }
    if(preFlag && tickFlag && !postFlag)
    {
        ISR();
        tickFlag = false;
        postFlag = true;
    }
    if(preFlag && postFlag && !tickFlag)
    {
        postISR();
        preFlag = false;
        postFlag = false;
    }
}

// Idle tasks called from inWindow() in main.cpp
void update_idle_tasks()
{
    parseSerialBuffer(rxBuffer);
    // ... other low-priority work
}

#endif // GLOBALS_H
