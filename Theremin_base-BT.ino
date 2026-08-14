#include "BluetoothA2DPSource.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include <math.h>
#include "freertos/FreeRTOS.h"

// Define a struct to hold the audio data from the remote controllers
typedef struct {
    uint32_t step0;             // left channel step size
    uint32_t step1;             // right channel step size
    uint32_t volFix0;           // left channel volume
    uint32_t volFix1;           // right channel volume
} AudioParams;
AudioParams ap1, ap2, *app = &ap1;
BluetoothA2DPSource a2dp_source;  // this is us, we are the BT audio source

// Define audio constants
const int SAMPLE_RATE = 44100;
const int WAVE_SIZE = 4096;     // size of sine lookup table
int16_t sineTable[WAVE_SIZE];   // table of precomputed sine values. the sin function is slow

// This callback function is automatically triggered by the BT stack when it needs more data.
// 'data' is the buffer we need to fill, 'len' is the size of the buffer in BYTES.
int32_t get_sound_data(uint8_t *data, int32_t len) {
  static uint32_t acc0 = 0, acc1 = 0;     // current phase of the sine wave, L,R - MUST BE static    
  uint32_t s0=app->step0, s1=app->step1, v0=app->volFix0,  v1=app->volFix1;
  uint16_t *frame = (uint16_t *)data;
  for (int sample = 0; sample < len/4; ++sample) {
    *frame++ = (v0 * sineTable[acc0>>20]) >> 16;  // fill left channel
    *frame++ = (v1 * sineTable[acc1>>20]) >> 16;  // fill right channel
    acc0 += s0;
    acc1 += s1;
  }
  return len;
}

// This callback runs every time the ESP32 hears a Bluetooth device in the room.
// Returning 'true' forces it to connect to the very first audio receiver it detects.
bool auto_connect_callback(const char* name, uint8_t* bda, int rssi) {
    if (name != NULL && strcmp(name, "M8") == 0) {
        Serial.println("🎯 M8 discovered! Forcing audio profile handshake...");
        return true; 
    }
    return false; 
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(230400, SERIAL_8N1, 16, 17);

// fill the sine table with sines from 0 to 2*pi in WAVE_SIZE increments
  double x = 2.0 * M_PI / WAVE_SIZE;      // step size 2Pi/WAVE_SIZE
  for(int i=0; i<WAVE_SIZE; i++){         // for each step
    sineTable[i] = 32767.0 * sin(x*i);    // calcualte the sine of the angle and multiply a largest 16bit int
  }

  Serial.println("Initializing Audio Device...");

  // 1. Give it its proper broadcasting name
  a2dp_source.set_local_name("Kinetic Synth");

  // 2. Set the Class of Device (CoD) to Audio/Video (Capturing/Rendering)
  // Major: Audio/Video (0x04), Minor: Loudspeaker/Headphones (0x14)
  esp_bt_cod_t cod;
  cod.major = 0x04; 
  cod.minor = 0x14; 
  esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_ALL);

  a2dp_source.set_data_callback(get_sound_data);
  //a2dp_source.set_buffer_size(128);
  // 3. Link callback and start
  a2dp_source.set_ssid_callback(auto_connect_callback);
  a2dp_source.set_volume(30);
  a2dp_source.start("M8");  
}

void loop() {
  static uint32_t cntr, msgs;
  if(Serial2.available() >= 20){
  // The Bluetooth stack runs on Core 0 in the background.
  // Keep loop() empty or use it for non-blocking sensor logic.
    if(Serial2.read() != 'S')   return;
    if(Serial2.read() != 'y')   return; 
    if(Serial2.read() != 'n')   return;
    if(Serial2.read() != 'c')   return;

    AudioParams *p = app == &ap1 ? &ap2 : &ap1;
    Serial2.read((uint8_t *)p, sizeof(AudioParams));
    app = p;                    // set data pointer to new data block
    msgs++;                     // count messages
  }
  if((0x3ff & ++cntr) == 0) Serial.printf("msg/s %4d %8x %8x %8x %8x\n", msgs*1000/millis(), app->step0, app->step1, app->volFix0, app->volFix1);
  delay(1);
}