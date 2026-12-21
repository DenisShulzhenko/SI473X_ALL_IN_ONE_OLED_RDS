#include "Arduino.h"
#include "SimpleButton.h"


#define BUTTONSTATE_IDLE          0           // Button not pressed (initial state) 
                                              // DO NOT CHANGE!!! BUTTONSTATE_IDLE must always be defined as 0 (Zero)!
#define BUTTONSTATE_DEBOUNCE      1           // Button press detected, waiting for debounce
#define BUTTONSTATE_RELEASE       2           // Button was released again

// BUTTONSTATE_RELEASE is the last state (in numerical order) for which the button is assumed not pressed
// All states which are (numerical) higher then BUTTONSTATE_RELEASE are representing states with pressed button
// In total 16 different states can be coded (0..15), apart from the rule with BUTTONSTATE_RELEASE the order is irrelevant

#define BUTTONSTATE_PRESSED       3           // Button pressed. Measure time to see if it is a Longpress
#define BUTTONSTATE_LONGPRESS     4           // Press is a longpress
#define BUTTONSTATE_LONGRELEASE   5           // Button released after longpress but wait for debounce the release
#define BUTTONSTATE_SHORTRELEASE  6           // Button released after shortpress but wait for debounce the release
//#define BUTTONSTATE_2DEBOUNCE     7


uint8_t SimpleButton::checkEvent(uint8_t (*_event)(uint8_t event, uint8_t pin)) {
  uint16_t now = millis() & 0x3f0;
  uint16_t deb = _PinDebounceState & 0x3f0;
  uint8_t state = _PinDebounceState & 0xf;
  uint8_t pin = _PinDebounceState >> 10;
  uint8_t pinState = pin < 8 ? (PIND >> pin) & 1 : (pin < 14 ? (PINB >> (pin - 8)) & 1 : PINC & 1);
  uint8_t ret = 0;
  if (now < deb) now += 0x400;
  switch (state) {
    case 0:  // IDLE
      if (!pinState) { state = 1; deb = now; }
      break;
    case 1:  // DEBOUNCE (PRESSDEBOUNCE = 0)
      state = pinState ? 0 : 3;
      break;
    case 2:  // RELEASE
      if (pinState) {
        if (now - deb >= BUTTONTIME_RELEASEDEBOUNCE) state = 0;
      } else {
        deb = now;
      }
      break;
    case 3:  // PRESSED
      if (pinState) {
        deb = now;
        state = 6;
      } else if (now - deb >= BUTTONTIME_LONGPRESS1) {
        ret = BUTTONEVENT_FIRSTLONGPRESS;
        state = 4;
        deb = now;
      }
      break;
    case 4:  // LONGPRESS
      if (pinState) {
        state = 5;
      } else if (now - deb >= BUTTONTIME_LONGPRESSREPEAT) {
        deb = now;
        ret = BUTTONEVENT_LONGPRESS;
      }
      break;
    case 5:  // LONGRELEASE
      if (pinState) {
        ret = BUTTONEVENT_LONGPRESSDONE;
        state = 2;
        deb = now;
      } else {
        state = 4;
      }
      break;
    case 6:  // SHORTRELEASE
      if (pinState) {
        ret = BUTTONEVENT_SHORTPRESS;
        state = 2;
      } else {
        state = 3;
      }
      break;
  }
  _PinDebounceState = (_PinDebounceState & 0xfc00) | (deb & 0x3f0) | state;
  if (ret) {
    if (_event) ret = _event(ret, pin);
  } else if (state > 2) {
    ret = BUTTON_PRESSED;
  }
  return ret;
}
