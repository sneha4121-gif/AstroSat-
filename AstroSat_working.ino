#include <SPI.h>
    #include <LoRa.h>
    #include <DHT.h>

    #define LORA_NSS    10
    #define LORA_RST     9
    #define LORA_DIO0    2
    #define DHT_PIN      4
    #define DHT_TYPE     DHT11
    #define FREQUENCY    433E6
    #define BANDWIDTH    125E3
    #define SPREAD_FACTOR 7

    DHT dht(DHT_PIN, DHT_TYPE);
    uint16_t packetSequence = 0;

    void setup() {
      Serial.begin(115200);
      while (!Serial && millis() < 3000);

      Serial.println("\n=======================================================");
      Serial.println("  ASTROSAT SATELLITE - AX.25 & CCSDS (STM32 NUCLEO)");
      Serial.println("=======================================================");

      dht.begin();
      Serial.println("[OK] DHT11 Initialized");

      LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);
      if (!LoRa.begin(FREQUENCY)) {
        Serial.println("[FAIL] LoRa init failed! Check wiring.");
        while (1);
      }
      LoRa.setSpreadingFactor(SPREAD_FACTOR);
      LoRa.setSignalBandwidth(BANDWIDTH);
      LoRa.enableCrc();
      Serial.println("[OK] LoRa initialized at 433 MHz");
      Serial.println("  Transmitting telemetry every 5 seconds...\n");
    }

    uint16_t calcAX25_FCS(uint8_t *data, uint16_t len) {
      uint16_t crc = 0xFFFF;
      for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
          if (crc & 0x0001) crc = (crc >> 1) ^ 0x8408;
          else crc >>= 1;
        }
      }
      return crc ^ 0xFFFF;
    }

    void printHex(uint8_t val) {
      if (val < 0x10) Serial.print("0");
      Serial.print(val, HEX);
      Serial.print(" ");
    }

    void loop() {
      float temp = dht.readTemperature();
      float hum  = dht.readHumidity();

      if (isnan(temp) || isnan(hum)) {
        temp = 0.0;
        hum = 0.0;
      }

      char payloadStr[50];
      sprintf(payloadStr, "ASTROSAT,T:%dC,H:%d%%", (int)temp, (int)hum);
      uint16_t payloadLen = strlen(payloadStr);

      uint8_t ccsdsHdr[6];
      uint16_t apid = 42;
      uint16_t word1 = (0 << 13) | (0 << 12) | (1 << 11) | (apid & 0x7FF);
      uint16_t word2 = (3 << 14) | (packetSequence & 0x3FFF);
      uint16_t pktLen = payloadLen + 5 - 1;

      ccsdsHdr[0] = (word1 >> 8) & 0xFF; ccsdsHdr[1] = word1 & 0xFF;
      ccsdsHdr[2] = (word2 >> 8) & 0xFF; ccsdsHdr[3] = word2 & 0xFF;
      ccsdsHdr[4] = (pktLen >> 8) & 0xFF; ccsdsHdr[5] = pktLen & 0xFF;

      packetSequence = (packetSequence + 1) & 0x3FFF;

      uint8_t ccsdsTime[5] = {0x2C, 0x00, 0x00, 0x00, 0x93};

      uint8_t ax25Hdr[16];
      const char dest[] = "GROUND";
      const char src[]  = "ASTROS";
      for(int i=0; i<6; i++) ax25Hdr[i]   = dest[i] << 1;
      ax25Hdr[6] = 0xE0;
      for(int i=0; i<6; i++) ax25Hdr[7+i] = src[i] << 1;
      ax25Hdr[13] = 0x61;
      ax25Hdr[14] = 0x03;
      ax25Hdr[15] = 0xF0;

      uint16_t frameLen = 16 + 6 + 5 + payloadLen;
      uint8_t frameBody[128];
      memcpy(frameBody, ax25Hdr, 16);
      memcpy(frameBody + 16, ccsdsHdr, 6);
      memcpy(frameBody + 22, ccsdsTime, 5);
      memcpy(frameBody + 27, payloadStr, payloadLen);

      uint16_t fcs = calcAX25_FCS(frameBody, frameLen);

      LoRa.beginPacket();
      LoRa.write(0x7E);
      LoRa.write(frameBody, frameLen);
      LoRa.write(fcs & 0xFF);
      LoRa.write((fcs >> 8) & 0xFF);
      LoRa.write(0x7E);
      LoRa.endPacket();

      Serial.println("=====================================================================");
      Serial.print("[LIVE TELEMETRY]  "); Serial.println(payloadStr);
      Serial.println("---------------------------------------------------------------------");

      Serial.print("[AX.25 ROUTING]   ");
      for(int i=0; i<16; i++) printHex(frameBody[i]); Serial.println();

      Serial.print("[CCSDS PRIMARY]   ");
      for(int i=16; i<22; i++) printHex(frameBody[i]); Serial.println();

      Serial.print("[CCSDS TIMESTAMP] ");
      for(int i=22; i<27; i++) printHex(frameBody[i]); Serial.println();

      Serial.print("[DATA PAYLOAD]    ");
      for(int i=27; i<frameLen; i++) printHex(frameBody[i]); Serial.println();

      Serial.print("[AX.25 CHECKSUM]  ");
      printHex(fcs & 0xFF); printHex((fcs >> 8) & 0xFF); Serial.println();

      Serial.println("---------------------------------------------------------------------");
      Serial.print("[UNIFIED STREAM]  ");
      for(int i=0; i<frameLen; i++) {
        if (frameBody[i] < 0x10) Serial.print("0");
        Serial.print(frameBody[i], HEX);
      }
      if ((fcs & 0xFF) < 0x10) Serial.print("0"); Serial.print(fcs & 0xFF, HEX);
      if (((fcs >> 8) & 0xFF) < 0x10) Serial.print("0"); Serial.print((fcs >> 8) & 0xFF, HEX);
      Serial.println("\n=====================================================================\n");

      delay(5000);
    }