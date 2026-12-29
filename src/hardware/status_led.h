#ifndef STATUS_LED_H
#define STATUS_LED_H

// Heartbeat on the board's LED: a short blink every two seconds, green on an RGB
// LED. Boards without STATUS_LED_PIN get two empty functions.
void statusLedBegin();
void statusLedUpdate();  // call from loop()

#endif  // STATUS_LED_H
