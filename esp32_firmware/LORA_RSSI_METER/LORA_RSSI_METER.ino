/* =====================================================================
   SAHAYAK - LoRa RSSI METER
   Flash on the RECEIVING board only. Keep LORA_PING (IS_ROBOT 1)
   running on the other board.

   Prints raw received signal strength 5 times a second, whether or not
   a packet is decoded. Watch the number every 2 seconds, when the other
   board sends a ping:

     Number JUMPS (e.g. -120 to -60) every 2 s
        -> the radio hears the signal. RF path is fine. The problem is
           decoding: settings or frequency offset.
     Number stays flat around -110 to -125 no matter what
        -> nothing is reaching the receiver. Antenna not connected,
           antenna on the wrong pad, or a dead RF front end.

   Also try: bring the two antennas within 20 cm and watch again.

   Pins: NSS G5, SCK G18, MISO G19, MOSI G23, DIO0 G4, VCC 3V3.
   Set LORA_RST to the pin THIS board uses: 14 ground, 33 rover.
   Serial Monitor 115200.
   ===================================================================== */

#include <SPI.h>
#include <LoRa.h>

#define LORA_NSS   5
#define LORA_DIO0  4
#define LORA_RST  14        // 14 on ground station, 33 on rover

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== LoRa RSSI METER ===");

  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);  delay(20);
  digitalWrite(LORA_RST, HIGH); delay(50);

  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(433E6)) {
    Serial.println("LoRa.begin FAILED");
    while (1) delay(1000);
  }
  LoRa.setSpreadingFactor(9);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setSyncWord(0x53);
  LoRa.enableCrc();
  LoRa.receive();                 // continuous receive mode
  Serial.println("Listening. Watch for jumps every 2 seconds.");
  Serial.println("rssi_dBm   bar");
}

void loop() {
  static unsigned long t = 0;
  if (millis() - t >= 200) {
    t = millis();
    int r = LoRa.rssi();          // live channel RSSI, not packet RSSI
    int n = (r + 130) / 3;        // -130 -> 0 bars, -40 -> 30 bars
    if (n < 0) n = 0;
    if (n > 30) n = 30;
    Serial.printf("%5d   ", r);
    for (int i = 0; i < n; i++) Serial.print('#');
    Serial.println();
  }

  int sz = LoRa.parsePacket();
  if (sz > 0) {
    String m = "";
    while (LoRa.available()) m += (char)LoRa.read();
    Serial.printf(">>> PACKET DECODED: \"%s\"  RSSI %d\n",
                  m.c_str(), LoRa.packetRssi());
  }
}
