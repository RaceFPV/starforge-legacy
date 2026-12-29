#ifndef CONFIG_H
#define CONFIG_H

#if defined(ARDUINO)
#include <sdkconfig.h>  // CONFIG_IDF_TARGET_*
#endif

// Every board and build setting. Anything wrapped in #ifndef can be overridden
// from platformio.ini build_flags.

// RotorHazard reads this from the firmware version string. Keep it aligned with
// the release tag, without a leading v.
#define SF_FW_VERSION "2.4.0"

// ============================================
// Receiver
// ============================================
// An ESP32-C5 receives the VTX with its own 5 GHz radio and serves eight
// RotorHazard seats. Every other board reads one external RX5808. A C5 can drive
// an RX5808 too, with -DSF_RECEIVER_C5_NATIVE=0.
#ifndef SF_RECEIVER_C5_NATIVE
  #if defined(CONFIG_IDF_TARGET_ESP32C5)
    #define SF_RECEIVER_C5_NATIVE 1
  #else
    #define SF_RECEIVER_C5_NATIVE 0
  #endif
#endif
#ifndef SF_SEAT_COUNT
  #if SF_RECEIVER_C5_NATIVE
    #define SF_SEAT_COUNT 8
  #else
    #define SF_SEAT_COUNT 1
  #endif
#endif
#if SF_SEAT_COUNT > 1 && !SF_RECEIVER_C5_NATIVE
  #error "SF_SEAT_COUNT > 1 needs the native ESP32-C5 receiver (SF_RECEIVER_C5_NATIVE=1)"
#endif

// ============================================
// Boards
// ============================================
// RX5808 pins are the defaults; a pin set stored in NVS replaces them
// (config_loader.h). RSSI must be an ADC1 pin.
//
// UART_BAUD_RATE only matters on boards with a USB-UART bridge; native USB
// ignores it. STATUS_LED_PIN is left undefined on boards without a known LED.
#define UART_BAUD_RATE        921600

#if defined(CONFIG_IDF_TARGET_ESP32C5)
  // RX5808 pins (external receiver only) avoid the strapping pins (2, 3, 7, 8,
  // 9, 25-28), UART0 (11, 12) and USB (13, 14).
  #define RSSI_INPUT_PIN      1
  #define RX5808_DATA_PIN     5
  #define RX5808_CLK_PIN      4
  #define RX5808_SEL_PIN      6
  // RGB LED on the DevKitC-1 and the C5-Zero, a plain one on the XIAO.
  #define STATUS_LED_PIN      27
  #if !defined(BOARD_ESP32_C5_XIAO)
    #define STATUS_LED_WS2812 1
  #endif
  #if defined(BOARD_ESP32_C5_ZERO)
    // Antenna switch: LOW = onboard, HIGH = IPEX connector.
    #define C5_ANT_SELECT_PIN 26
    #ifndef C5_ANT_EXTERNAL
      #define C5_ANT_EXTERNAL 0
    #endif
  #endif
#elif defined(CONFIG_IDF_TARGET_ESP32C6)
  #define RSSI_INPUT_PIN      0     // GPIO3 is used for USB
  #define RX5808_DATA_PIN     6
  #define RX5808_CLK_PIN      4
  #define RX5808_SEL_PIN      7
  #define STATUS_LED_PIN      8
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
  // SuperMini, C3-Zero, NuclearCounter and plain C3 modules share the wiring.
  #define RSSI_INPUT_PIN      3
  #define RX5808_DATA_PIN     6
  #define RX5808_CLK_PIN      4
  #define RX5808_SEL_PIN      7
  #if defined(BOARD_NUCLEARCOUNTER)
    #define STATUS_LED_PIN    1
  #elif defined(BOARD_ESP32_C3_ZERO)
    #define STATUS_LED_PIN    10
    #define STATUS_LED_WS2812 1
  #else
    #define STATUS_LED_PIN    8
  #endif
#elif defined(BOARD_T_ENERGY)
  #define RSSI_INPUT_PIN      4
  #define RX5808_DATA_PIN     5
  #define RX5808_CLK_PIN      7
  #define RX5808_SEL_PIN      6
  #define STATUS_LED_PIN      1
#elif defined(BOARD_ESP32_S3_DEVKITC)
  #define RSSI_INPUT_PIN      4
  #define RX5808_DATA_PIN     11
  #define RX5808_CLK_PIN      12
  #define RX5808_SEL_PIN      10
  #define STATUS_LED_PIN      2
#elif defined(CONFIG_IDF_TARGET_ESP32) || !defined(ARDUINO)
  // ESP32-WROOM-32 boards (and host builds, which only need some pins).
  #define RSSI_INPUT_PIN      34
  #define RX5808_DATA_PIN     23
  #define RX5808_CLK_PIN      18
  #define RX5808_SEL_PIN      5
  #undef UART_BAUD_RATE
  #define UART_BAUD_RATE      115200
#else
  #error "No pins for this board: add a block here"
#endif

#ifndef STATUS_LED_WS2812
  #define STATUS_LED_WS2812   0
#endif

// ============================================
// Timing
// ============================================
// Levels until the host sends its own. The detection rules are in
// multipilot/seat_engine.h.
#define ENTER_RSSI            120
#define EXIT_RSSI             100

// ============================================
// RX5808
// ============================================
#define RX5808_MIN_MHZ        5645
#define RX5808_MAX_MHZ        5945
#define RX5808_DEFAULT_MHZ    5800
#define RX5808_TUNE_MS        35    // RSSI is not valid for this long after a retune
#define RX5808_BUS_GAP_MS     30    // minimum time between two retunes
#define RX5808_ADC_READS      4     // averaged into each 1 ms sample
// Kalman noise: a time constant of about 70 samples.
#define RX5808_KALMAN_MEASURE 20.0f
#define RX5808_KALMAN_PROCESS 0.004f

// ============================================
// ESP32-C5 radio
// ============================================
// Measurements behind these numbers: docs/ROTORHAZARD_8PILOT.md.
#if SF_RECEIVER_C5_NATIVE
  // dBm that reads as RSSI 0 and as 255, linear in between.
  #ifndef C5_RSSI_DBM_FLOOR
    #define C5_RSSI_DBM_FLOOR   -100
  #endif
  #ifndef C5_RSSI_DBM_CEIL
    #define C5_RSSI_DBM_CEIL    -20
  #endif
  // Readings are ignored for this long after a hop. Eight hops, settles and
  // readings take about a millisecond.
  #ifndef C5_HOP_SETTLE_US
    #define C5_HOP_SETTLE_US    15
  #endif
  // Median over this many readings of one seat (~30 ms). A single reading is
  // wrong now and then in both directions; the median rejects both.
  #ifndef C5_MP_MEDIAN_N
    #define C5_MP_MEDIAN_N      31
  #endif
  // Burst filter windows, in samples of one seat.
  #ifndef C5_MP_FILTER_OPEN
    #define C5_MP_FILTER_OPEN   3
  #endif
  #ifndef C5_MP_FILTER_CLOSE
    #define C5_MP_FILTER_CLOSE  5
  #endif
  // Only has to smooth the radio's 1 dB steps (a time constant of about one sample).
  #define C5_KALMAN_MEASURE     1.0f
  #define C5_KALMAN_PROCESS     1.0f
  // RX gain is held at one index, so the level stays linear as a VTX passes.
  // 0 is maximum gain (the front end compresses), higher is less.
  #ifndef C5_RX_GAIN_INDEX
    #define C5_RX_GAIN_INDEX    24
  #endif
#endif

// Keep system log text off the RotorHazard port (system/serial_guard.h).
#ifndef SF_SILENCE_SYSTEM_OUTPUT
  #define SF_SILENCE_SYSTEM_OUTPUT 1
#endif

#endif  // CONFIG_H
