/* =====================================================================
   SAHAYAK - LoRa PING TEST
   The simplest possible link test. No sensors, no structs, no async.
   Flash the SAME file on both boards, changing only IS_ROBOT.

     IS_ROBOT 1 -> robot board: sends "ping N" every 2 s   (RST = G33)
     IS_ROBOT 0 -> ground board: prints what it hears       (RST = G14)

   If this works but ROBOT_NODE / GROUND_STATION do not, the radios are
   fine and the problem is in the main sketches.
   If this also shows nothing, it is hardware: antennas, distance
   (keep the boards 1-2 m apart), or DIO0 wiring.

   Pins on BOTH boards: VCC 3V3, GND, NSS G5, SCK G18, MISO G19,
   MOSI G23, DIO0 G4, RST G33 (robot) / G14 (ground). Antenna first.
   Serial Monitor 115200.
   ===================================================================== */

#include <SPI.h>
#include <LoRa.h>

#define IS_ROBOT 1          // 1 on the robot board, 0 on the ground station

#define LORA_NSS   5
#define LORA_DIO0  4
#if IS_ROBOT
  #define LORA_RST 33
#else
  #define LORA_RST 14
#endif

uint32_t counter = 0;
unsigned long tLast = 0;

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println(IS_ROBOT ? "=== PING TRANSMITTER (robot) ==="
                          : "=== PING RECEIVER (ground) ===");

  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);  delay(20);
  digitalWrite(LORA_RST, HIGH); delay(50);

  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(433E6)) {
    Serial.println("LoRa.begin FAILED - check wiring");
    while (1) delay(1000);
  }
  // Same settings as the main sketches
  LoRa.setSpreadingFactor(9);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setSyncWord(0x53);
  LoRa.enableCrc();
  LoRa.setTxPower(10);      // lower power: avoids overloading a nearby receiver

  Serial.println("LoRa OK. 433MHz SF9 BW125k sync 0x53");
}

void loop() {
#if IS_ROBOT
  if (millis() - tLast >= 2000) {
    tLast = millis();
    LoRa.beginPacket();
    LoRa.print("ping ");
    LoRa.print(counter);
    int ok = LoRa.endPacket();      // blocking - waits until sent
    Serial.printf("sent ping %lu  %s\n", (unsigned long)counter,
                  ok ? "OK" : "FAILED");
    counter++;
  }
#else
  int sz = LoRa.parsePacket();
  if (sz > 0) {
    String msg = "";
    while (LoRa.available()) msg += (char)LoRa.read();
    Serial.printf("GOT \"%s\"  RSSI %d dBm  SNR %.1f\n",
                  msg.c_str(), LoRa.packetRssi(), LoRa.packetSnr());
  }
  if (millis() - tLast >= 10000) {   // heartbeat so a silent screen means something
    tLast = millis();
    Serial.println("...listening, nothing in the last 10 s");
  }
#endif
}
