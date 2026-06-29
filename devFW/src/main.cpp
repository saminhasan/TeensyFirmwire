#include "globals.h"

void setup()
{
    pinMode(LED_BUILTIN, OUTPUT);
    Serial.setTimeout(0); // SerialBuffer::readStream must never block for a fragment.

    while (!Serial)
        delay(1000);

    timer1Khz.begin(onTick, TICK_US);
}

void loop()
{

    if (inWindow()) // true means cheap time, false means premium time
    {
        update_idle_tasks();
    }
    else
    {
        awaitTick();
    }
        
    rxBuffer.readStream(Serial);

}
