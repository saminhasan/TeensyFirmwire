// /*
//  * USB Device — RawHID double-reply timing slave
//  *
//  * Receives one 64-byte packet from master.
//  * Sends two 64-byte replies.
//  *
//  * Reply1 writes micros() at:
//  *   dev0: [12-15]
//  *   dev1: [20-23]
//  *   dev2: [28-31]
//  *
//  * Reply2 writes micros() 4 bytes later:
//  *   dev0: [16-19]
//  *   dev1: [24-27]
//  *   dev2: [32-35]
//  */

// #include <Arduino.h>

// #ifndef DEVICE_ID
// #define DEVICE_ID 0
// #endif

// static constexpr uint8_t PKT_START   = 0xAA;
// static constexpr uint8_t PKT_END     = 0x55;
// static constexpr uint8_t MSGID_CMD   = 0x01;
// static constexpr uint8_t MSGID_R1    = 0x81;
// static constexpr uint8_t MSGID_R2    = 0x82;
// static constexpr uint8_t DEV_BCAST   = 0xFF;

// static constexpr int PKT_SIZE = 64;

// static constexpr int OFF_SENT_BASE = 12;
// static constexpr int OFF_CRC       = 62;
// static constexpr int OFF_END       = 63;

// static uint8_t rx_buf[PKT_SIZE];
// static uint8_t tx1_buf[PKT_SIZE];
// static uint8_t tx2_buf[PKT_SIZE];

// static uint8_t calcCRC(const uint8_t *b)
// {
//   uint8_t c = 0;
//   for (int i = 1; i <= 61; i++) c ^= b[i];
//   return c;
// }

// static bool validatePkt(const uint8_t *b)
// {
//   return b[0] == PKT_START && b[OFF_END] == PKT_END && b[OFF_CRC] == calcCRC(b);
// }

// static void put32(uint8_t *b, int off, uint32_t v)
// {
//   memcpy(b + off, &v, 4);
// }

// static void makeReply1()
// {
//   memcpy(tx1_buf, rx_buf, PKT_SIZE);

//   tx1_buf[1] = MSGID_R1;
//   tx1_buf[2] = DEVICE_ID;
//   tx1_buf[3] = 1;

//   int base = OFF_SENT_BASE + DEVICE_ID * 8;
//   put32(tx1_buf, base + 0, micros());

//   tx1_buf[OFF_CRC] = calcCRC(tx1_buf);
//   tx1_buf[OFF_END] = PKT_END;
// }

// static void makeReply2()
// {
//   memcpy(tx2_buf, tx1_buf, PKT_SIZE);

//   tx2_buf[1] = MSGID_R2;
//   tx2_buf[2] = DEVICE_ID;
//   tx2_buf[3] = 2;

//   int base = OFF_SENT_BASE + DEVICE_ID * 8;
//   put32(tx2_buf, base + 4, micros());

//   tx2_buf[OFF_CRC] = calcCRC(tx2_buf);
//   tx2_buf[OFF_END] = PKT_END;
// }

// void setup()
// {
//   pinMode(LED_BUILTIN, OUTPUT);

//   for (int i = 0; i < 3; i++)
//   {
//     digitalWriteFast(LED_BUILTIN, HIGH); delay(100);
//     digitalWriteFast(LED_BUILTIN, LOW);  delay(100);
//   }
// }

// void loop()
// {
//   if (!RawHID.available()) return;
//   if (RawHID.recv(rx_buf, 0) != PKT_SIZE) return;

//   if (!validatePkt(rx_buf)) return;
//   if (rx_buf[1] != MSGID_CMD) return;
//   if (rx_buf[2] != DEV_BCAST && rx_buf[2] != DEVICE_ID) return;

//   digitalToggle(LED_BUILTIN);

//   makeReply1();
//   RawHID.send(tx1_buf, 5);

//   makeReply2();
//   RawHID.send(tx2_buf, 5);
// }
// // #include <Arduino.h>

// // /*
// //  * USB Device — RawHID echo device for host timing test
// //  *
// //  * Build with -D USB_RAWHID  and  -D DEVICE_ID=0  (or 1, or 2)
// //  *
// //  * Packet layout matches host (64 bytes):
// //  *   [0]    0xAA  START
// //  *   [1]    seq   echo from received packet
// //  *   [2]    msgid 0x81 = reply
// //  *   [3]    DEVICE_ID
// //  *   [4-7]  echo payload from host
// //  *   [8]    CRC   XOR of [1..7]
// //  *   [9]    0x55  END
// //  *   [10-63] 0x00 padding
// //  */

// // #ifndef DEVICE_ID
// // #define DEVICE_ID 0
// // #endif

// // static constexpr uint8_t  PKT_START   = 0xAA;
// // static constexpr uint8_t  PKT_END     = 0x55;
// // static constexpr uint8_t  MSGID_CMD   = 0x01;
// // static constexpr uint8_t  MSGID_REPLY = 0x81;
// // static constexpr int      PKT_SIZE    = 64;

// // static uint8_t calcCRC(const uint8_t *b) {
// //     uint8_t c = 0;
// //     for (int i = 1; i <= 7; i++) c ^= b[i];
// //     return c;
// // }

// // static bool validatePkt(const uint8_t *b) {
// //     return b[0] == PKT_START && b[9] == PKT_END && b[8] == calcCRC(b);
// // }

// // static uint8_t rx_buf[PKT_SIZE];
// // static uint8_t tx_buf[PKT_SIZE];

// // static void buildReply(const uint8_t *rx, uint8_t *tx) {
// //     memset(tx, 0, PKT_SIZE);
// //     tx[0] = PKT_START;
// //     tx[1] = rx[1];
// //     tx[2] = MSGID_REPLY;
// //     tx[3] = DEVICE_ID;
// //     memcpy(&tx[4], &rx[4], 4);
// //     tx[8] = calcCRC(tx);
// //     tx[9] = PKT_END;
// // }

// // void setup() {
// //     pinMode(LED_BUILTIN, OUTPUT);
// //     for (int i = 0; i < 3; i++) {
// //         digitalWriteFast(LED_BUILTIN, HIGH); delay(100);
// //         digitalWriteFast(LED_BUILTIN, LOW);  delay(100);
// //     }
// // }

// // void loop() {
// //     if (!RawHID.available()) return;
// //     if (RawHID.recv(rx_buf, 0) != PKT_SIZE) return;
// //     if (!validatePkt(rx_buf))   return;
// //     if (rx_buf[2] != MSGID_CMD) return;

// //     digitalToggle(LED_BUILTIN);

// //     buildReply(rx_buf, tx_buf);
// //     RawHID.send(tx_buf, 5);
// // }
