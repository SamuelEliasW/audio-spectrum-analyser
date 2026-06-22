#include <arduinoFFT.h>
#include <Adafruit_NeoPixel.h>
#include "cyhal.h" // Native Infineon PSoC6 Hardware Abstraction Layer

// ====================================================================
// SYSTEM CONFIGURATION
// ====================================================================
#define SAMPLES 512
#define ADC_SAMPLING_RATE 96000 

// Decimation: Keep 1 out of 4 samples. Effective sample rate = 24 kHz.
// Bin resolution = ~46.8 Hz per bin.
#define DECIMATION_FACTOR 4
#define EFFECTIVE_FFT_RATE (ADC_SAMPLING_RATE / DECIMATION_FACTOR)

// ====================================================================
// PIN DEFINITIONS & LED SETUP
// ====================================================================
const int AUDIO_IN_PIN = P9_0;
const int LED_LOW_PIN  = P9_1;
const int LED_MID_PIN  = P9_2;
const int LED_HIGH_PIN = P9_3;

#define NUM_LEDS 5

Adafruit_NeoPixel stripLow  = Adafruit_NeoPixel(NUM_LEDS, LED_LOW_PIN,  NEO_GRB + NEO_KHZ800);
Adafruit_NeoPixel stripMid  = Adafruit_NeoPixel(NUM_LEDS, LED_MID_PIN,  NEO_GRB + NEO_KHZ800);
Adafruit_NeoPixel stripHigh = Adafruit_NeoPixel(NUM_LEDS, LED_HIGH_PIN, NEO_GRB + NEO_KHZ800);

// ====================================================================
// FFT & FILTER VARIABLES
// ====================================================================
double vReal[SAMPLES];
double vImag[SAMPLES];
ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, SAMPLES, EFFECTIVE_FFT_RATE);

const int MAVG_WINDOW = 32; 
double mAvgBuffer[MAVG_WINDOW];
int mAvgIndex = 0;
double mAvgSum = 0;

// ====================================================================
// ISR VARIABLES & NATIVE TIMER
// ====================================================================
volatile double rawBuffer[SAMPLES];
volatile int sampleIndex = 0;
volatile int decimationCounter = 0;
volatile bool bufferReady = false;

cyhal_timer_t samplingTimer; // Native PSoC6 Timer Object

// ====================================================================
// NATIVE HARDWARE INTERRUPT (Fires at exactly 96kHz)
// ====================================================================
static void sampleAudioISR(void *callback_arg, cyhal_timer_event_t event) {
  (void) callback_arg;
  (void) event;

  if (bufferReady) return; // Drop sample if main loop is busy calculating FFT

  // Grab sample
  int rawVal = analogRead(AUDIO_IN_PIN);
  
  decimationCounter++;

  // Keep 1 out of 4 samples
  if (decimationCounter >= DECIMATION_FACTOR) {
    rawBuffer[sampleIndex] = rawVal;
    sampleIndex++;
    decimationCounter = 0;

    // Release buffer to main loop
    if (sampleIndex >= SAMPLES) {
      bufferReady = true;
      sampleIndex = 0;
    }
  }
}

// ====================================================================
// HELPER FUNCTIONS
// ====================================================================
void printSpectrum() 
{
  for (int i = 0; i < SAMPLES / 2; i++) 
  {
    Serial.print("Bin:");
    Serial.print(i);
    Serial.print(",");
    Serial.print("Amplitude:");
    Serial.println(vReal[i]);
  }
}

void updateVUMeter(Adafruit_NeoPixel &strip, int numLedsLit, uint32_t color) {
  strip.clear();
  for (int i = 0; i < numLedsLit; i++) {
    strip.setPixelColor(i, color);
  }
  strip.show();
}

// ====================================================================
// SETUP
// ====================================================================
void setup() {
  // Recommended: Increase this to 1000000 or 2000000 if your Serial Monitor supports it
  Serial.begin(115200); 

  // Initialize LED strips
  stripLow.begin();   stripLow.show();
  stripMid.begin();   stripMid.show();
  stripHigh.begin();  stripHigh.show();

  for (int i = 0; i < MAVG_WINDOW; i++) {
    mAvgBuffer[i] = 0;
  }

  // --- NATIVE TIMER CONFIGURATION ---
  // Using the exact cyhal_timer_cfg_t structure parameters
  const cyhal_timer_cfg_t timer_cfg = {
      .is_continuous = true,
      .direction = CYHAL_TIMER_DIR_UP,
      .is_compare = false,
      .period = 9,                 // Count from 0 to 9 (10 total ticks)
      .compare_value = 0,
      .value = 0
  };

  cyhal_timer_init(&samplingTimer, NC, NULL);
  cyhal_timer_configure(&samplingTimer, &timer_cfg);
  cyhal_timer_set_frequency(&samplingTimer, 960000); // 960k / 10 ticks = 96kHz Interrupt
  cyhal_timer_register_callback(&samplingTimer, sampleAudioISR, NULL);
  cyhal_timer_enable_event(&samplingTimer, CYHAL_TIMER_IRQ_TERMINAL_COUNT, 3, true);
  cyhal_timer_start(&samplingTimer);
}

// ====================================================================
// MAIN LOOP
// ====================================================================
void loop() {
  if (bufferReady) {
    
    // 1. TIME-DOMAIN FILTERING
    for (int i = 0; i < SAMPLES; i++) {
      double rawData = rawBuffer[i];

      mAvgSum -= mAvgBuffer[mAvgIndex];
      mAvgBuffer[mAvgIndex] = rawData;
      mAvgSum += rawData;
      mAvgIndex = (mAvgIndex + 1) % MAVG_WINDOW;
      
      double movAvg = mAvgSum / MAVG_WINDOW;

      vReal[i] = rawData - movAvg; 
      vImag[i] = 0.0; 
    }

    // 2. FFT PROCESSING
    FFT.windowing(vReal, SAMPLES, FFT_WIN_TYP_HANN, FFT_FORWARD);
    FFT.compute(vReal, vImag, SAMPLES, FFT_FORWARD);
    FFT.complexToMagnitude(vReal, vImag, SAMPLES);

    // 3. PRINT SPECTRUM TO SERIAL
    printSpectrum();

    // 4. SPECTRUM SPLITTING & PEAK DETECTION
    double maxLow = 0, maxMid = 0, maxHigh = 0;

    for (int i = 1; i <= 5; i++) {
      if (vReal[i] > maxLow) maxLow = vReal[i];
    }
    for (int i = 6; i <= 21; i++) {
      if (vReal[i] > maxMid) maxMid = vReal[i];
    }
    for (int i = 22; i <= 106; i++) {
      if (vReal[i] > maxHigh) maxHigh = vReal[i];
    }

    // 5. MAPPING TO NEOPIXELS
    int ledsLow  = map(constrain((int)maxLow, 0, 5000), 0, 5000, 0, NUM_LEDS);
    int ledsMid  = map(constrain((int)maxMid, 0, 5000), 0, 5000, 0, NUM_LEDS);
    int ledsHigh = map(constrain((int)maxHigh, 0, 3000), 0, 3000, 0, NUM_LEDS); 

    // 6. UPDATE HARDWARE STRIPS
    updateVUMeter(stripLow, ledsLow, stripLow.Color(255, 0, 0));
    updateVUMeter(stripMid, ledsMid, stripMid.Color(0, 255, 0));
    updateVUMeter(stripHigh, ledsHigh, stripHigh.Color(0, 0, 255));

    // 7. RELEASE BUFFER TO ISR
    bufferReady = false; 
  }
}