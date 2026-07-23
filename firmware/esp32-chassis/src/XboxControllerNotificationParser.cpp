#include "XboxControllerNotificationParser.h"

#define XBOX_CONTROLLER_INDEX_BUTTONS_DIR 12
#define XBOX_CONTROLLER_INDEX_BUTTONS_MAIN 13
#define XBOX_CONTROLLER_INDEX_BUTTONS_CENTER 14
#define XBOX_CONTROLLER_INDEX_BUTTONS_SHARE 15

XboxControllerNotificationParser::XboxControllerNotificationParser() {
  btnA = btnB = btnX = btnY = false;
  btnShare = btnStart = btnSelect = btnXbox = false;
  btnLB = btnRB = btnLS = btnRS = false;
  btnDirUp = btnDirLeft = btnDirRight = btnDirDown = false;
  joyLHori = joyLVert = joyRHori = joyRVert = maxJoy / 2;
  trigLT = trigRT = 0;
}

uint8_t XboxControllerNotificationParser::update(uint8_t* data, size_t length) {
  // 新固件报告可能带 3 字节尾部扩展；前 16 字节布局保持不变。
  if (length < expectedDataLen) return XBOX_CONTROLLER_ERROR_INVALID_LENGTH;

  uint8_t btnBits = data[XBOX_CONTROLLER_INDEX_BUTTONS_MAIN];
  btnA = btnBits & 0b00000001;
  btnB = btnBits & 0b00000010;
  btnX = btnBits & 0b00001000;
  btnY = btnBits & 0b00010000;
  btnLB = btnBits & 0b01000000;
  btnRB = btnBits & 0b10000000;

  btnBits = data[XBOX_CONTROLLER_INDEX_BUTTONS_CENTER];
  btnSelect = btnBits & 0b00000100;
  btnStart = btnBits & 0b00001000;
  btnXbox = btnBits & 0b00010000;
  btnLS = btnBits & 0b00100000;
  btnRS = btnBits & 0b01000000;

  btnShare = data[XBOX_CONTROLLER_INDEX_BUTTONS_SHARE] & 0b00000001;

  btnBits = data[XBOX_CONTROLLER_INDEX_BUTTONS_DIR];
  btnDirUp = btnBits == 1 || btnBits == 2 || btnBits == 8;
  btnDirRight = 2 <= btnBits && btnBits <= 4;
  btnDirDown = 4 <= btnBits && btnBits <= 6;
  btnDirLeft = 6 <= btnBits && btnBits <= 8;

  joyLHori = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
  joyLVert = (uint16_t)data[2] | ((uint16_t)data[3] << 8);
  joyRHori = (uint16_t)data[4] | ((uint16_t)data[5] << 8);
  joyRVert = (uint16_t)data[6] | ((uint16_t)data[7] << 8);
  trigLT = (uint16_t)data[8] | ((uint16_t)data[9] << 8);
  trigRT = (uint16_t)data[10] | ((uint16_t)data[11] << 8);
  return 0;
}

void XboxControllerNotificationParser::convertU16TU8Arr(uint16_t value, uint8_t* data) {
  data[0] = value & 0xff;
  data[1] = value >> 8;
}

uint8_t XboxControllerNotificationParser::toArr(uint8_t* data, size_t length) {
  if (length < expectedDataLen) return XBOX_CONTROLLER_ERROR_INVALID_LENGTH;
  convertU16TU8Arr(joyLHori, &data[0]);
  convertU16TU8Arr(joyLVert, &data[2]);
  convertU16TU8Arr(joyRHori, &data[4]);
  convertU16TU8Arr(joyRVert, &data[6]);
  convertU16TU8Arr(trigLT, &data[8]);
  convertU16TU8Arr(trigRT, &data[10]);
  return 0;
}

String XboxControllerNotificationParser::toString() {
  return String("joyLHori: ") + joyLHori + "\n" +
         "joyLVert: " + joyLVert + "\n" +
         "joyRHori: " + joyRHori + "\n" +
         "joyRVert: " + joyRVert + "\n";
}
