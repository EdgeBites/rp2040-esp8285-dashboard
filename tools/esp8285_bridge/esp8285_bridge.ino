/* esp8285_bridge.ino - USB-CDC <-> UART0 passthrough for reflashing the
 * onboard ESP8285 WiFi module of dash2 target boards (RP2040 + ESP8285,
 * AT link on TX=GP0 / RX=GP1).
 *
 * Usage:
 *   1. Flash this sketch (default USB stack, no TinyUSB needed):
 *        arduino-cli compile --fqbn "rp2040:rp2040:rpipico" tools/esp8285_bridge
 *        arduino-cli upload  --fqbn "rp2040:rp2040:rpipico" -p <PORT> tools/esp8285_bridge
 *      (or hold BOOTSEL and drag the UF2 onto the RPI-RP2 drive)
 *   2. The board re-enumerates; run esptool against that CDC port, e.g.
 *        esptool.py --port /dev/ttyACM0 --baud 115200 write_flash \
 *            0x0 boot_v1.7.bin 0x01000 at/1024/user1.1024.new.2.bin ...
 *      For stock Espressif AT v1.7.4 use the bin/at/1MB layout from the
 *      ESP8266 NONOS SDK v3.0.4 release, or flash JiriBilek's single-file
 *      ESP_ATMod image at 0x0:
 *        esptool.py --port /dev/ttyACM0 --baud 115200 write_flash 0x0 ESP_ATMod.bin
 *   3. Verify with a terminal on the CDC port: send AT<CR><LF>, expect OK;
 *      AT+GMR shows the version. Reflash dash2 afterwards.
 */

void setup()
{
    Serial.begin(115200);
    Serial1.setTX(0);   /* -> ESP RX */
    Serial1.setRX(1);   /* <- ESP TX */
    Serial1.begin(115200);
}

void loop()
{
    while (Serial.available() > 0) Serial1.write((uint8_t)Serial.read());
    while (Serial1.available() > 0) Serial.write((uint8_t)Serial1.read());
}
