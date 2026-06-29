

#include <Arduino.h>

#ifndef DEVICE_ID
#define DEVICE_ID 0
#endif



static constexpr int PKT_SIZE = 64;



static uint8_t rx_buf[PKT_SIZE];
static uint8_t tx_buf[PKT_SIZE];




void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);

}

void loop()
{
  if (!RawHID.available()) return;
  if (RawHID.recv(rx_buf, 0) != PKT_SIZE) 
  return;


  digitalToggle(LED_BUILTIN);

  RawHID.send(tx_buf, 1);


}
