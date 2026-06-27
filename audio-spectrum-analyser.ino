#include <arduinoFFT.h>
#include <Adafruit_NeoPixel.h>
#include "cyhal.h"
#include "cy_sar.h"

// ====================================================================
// Prototypes
// ====================================================================
void MovingAvgFilter();
void NoteDetectionAlgorithm();
void PeakDetectionLED();

// ====================================================================
// SYSTEM CONFIGURATION
// ====================================================================

#define SAMPLES 512
#define DECIMATION_FACTOR 8
#define SAMPLING_RATE 96000
#define EFFECTIVE_FFT_RATE (SAMPLING_RATE)/(DECIMATION_FACTOR)

#define MIN_DB 45.0
#define MAX_DB 85.0

const cyhal_gpio_t AUDIO_IN_PIN = P10_0;
const int LED_LOW_PIN  = 1;
const int LED_MID_PIN  = 2;
const int LED_HIGH_PIN = 3;
#define NUM_LEDS 5

Adafruit_NeoPixel stripLow  = Adafruit_NeoPixel(NUM_LEDS, LED_LOW_PIN,  NEO_GRB + NEO_KHZ800);
Adafruit_NeoPixel stripMid  = Adafruit_NeoPixel(NUM_LEDS, LED_MID_PIN,  NEO_GRB + NEO_KHZ800);
Adafruit_NeoPixel stripHigh = Adafruit_NeoPixel(NUM_LEDS, LED_HIGH_PIN, NEO_GRB + NEO_KHZ800);

#define MAX_LOW_AMPLITUDE 16000
#define MAX_MID_AMPLITUDE 16000
#define MAX_HIGH_AMPLITUDE 16000

// Frequency Bin Ranges
#define LOW_BIN_START 2
#define LOW_BIN_END   3

#define MID_BIN_START 4
#define MID_BIN_END   7

#define HIGH_BIN_START 8
#define HIGH_BIN_END   25

// ====================================================================
// FFT & FILTER
// ====================================================================
double vReal[SAMPLES];
double vImag[SAMPLES];
ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, SAMPLES, EFFECTIVE_FFT_RATE);

const int MAVG_WINDOW = 32;
double mAvgBuffer[MAVG_WINDOW];
int mAvgIndex = 0;
double mAvgSum = 0;

volatile double rawBuffer[SAMPLES];
volatile int sampleIndex = 0;
volatile int decimationCounter = 0;
volatile bool bufferReady = false;

cyhal_timer_t samplingTimer;
cyhal_adc_t native_adc;
cyhal_adc_channel_t native_chan;

// ====================================================================
// ISR
// ====================================================================

// Use a small buffer to store raw samples for the LPF
static float lpf_accumulator = 0;
static int lpf_count = 0;
static void sampleAudioISR(void *callback_arg, cyhal_timer_event_t event) {
  if (bufferReady) return; 

  // Accumulate raw samples to create a Low-Pass Filter.
  // As with decimation, we need to make sure no aliasing can happen afterwards.
  lpf_accumulator += (float)(SAR->CHAN_RESULT[0]);
  lpf_count++;

  // Once we have enough samples, "decimate" by taking the average
  if (lpf_count >= DECIMATION_FACTOR) {
    rawBuffer[sampleIndex] = (uint16_t)(lpf_accumulator / DECIMATION_FACTOR);
    
    // Reset for next window
    lpf_accumulator = 0;
    lpf_count = 0;
    
    sampleIndex++;
    if (sampleIndex >= SAMPLES) {
      bufferReady = true;
      sampleIndex = 0;
    }
  }
}

// ====================================================================
// HELPERS
// ====================================================================
void updateVUMeter(Adafruit_NeoPixel &strip, int numLedsLit, uint32_t color) {
  strip.clear();
  for (int i = 0; i < numLedsLit; i++) strip.setPixelColor(i, color);
  strip.show();
}

// ====================================================================
// NOTE DETECTION LUT
// ====================================================================
struct NoteMap {
  double frequency;
  const char* name;
};

// Covering Bass E1 (~41Hz) to High Electric Guitar (~1174Hz)
const NoteMap guitarNotes[] = {
  {41.20, "E1"}, {43.65, "F1"}, {46.25, "F#1"}, {49.00, "G1"},
  {51.91, "G#1"}, {55.00, "A1"}, {58.27, "A#1"}, {61.74, "B1"},
  {65.41, "C2"}, {69.30, "C#2"}, {73.42, "D2"}, {77.78, "D#2"},
  {82.41, "E2"}, {87.31, "F2"}, {92.50, "F#2"}, {98.00, "G2"},
  {103.83, "G#2"}, {110.00, "A2"}, {116.54, "A#2"}, {123.47, "B2"},
  {130.81, "C3"}, {138.59, "C#3"}, {146.83, "D3"}, {155.56, "D#3"},
  {164.81, "E3"}, {174.61, "F3"}, {185.00, "F#3"}, {196.00, "G3"},
  {207.65, "G#3"}, {220.00, "A3"}, {233.08, "A#3"}, {246.94, "B3"},
  {261.63, "C4"}, {277.18, "C#4"}, {293.66, "D4"}, {311.13, "D#4"},
  {329.63, "E4"}, {349.23, "F4"}, {369.99, "F#4"}, {392.00, "G4"},
  {415.30, "G#4"}, {440.00, "A4"}, {466.16, "A#4"}, {493.88, "B4"},
  {523.25, "C5"}, {554.37, "C#5"}, {587.33, "D5"}, {622.25, "D#5"},
  {659.25, "E5"}, {698.46, "F5"}, {739.99, "F#5"}, {783.99, "G5"},
  {830.61, "G#5"}, {880.00, "A5"}, {932.33, "A#5"}, {987.77, "B5"},
  {1046.50, "C6"}, {1108.73, "C#6"}, {1174.66, "D6"}
};

const int numNotes = sizeof(guitarNotes) / sizeof(guitarNotes[0]);

const char* getClosestNote(double freq) {
  // Ignore noise or frequencies below the bass guitar's range
  if (freq < 35.0) return "---"; 

  int bestIndex = 0;
  double minDiff = 10000.0;
  
  for (int i = 0; i < numNotes; i++) {
    double diff = abs(guitarNotes[i].frequency - freq);
    if (diff < minDiff) {
      minDiff = diff;
      bestIndex = i;
    }
  }
  return guitarNotes[bestIndex].name;
}

// ====================================================================
// NOTE CONFIDENCE WATCHDOG
// ====================================================================
#define HISTORY_SIZE 3
#define CONFIDENCE_THRESHOLD 2
#define MIN_AMPLITUDE 3000.0
#define FREQ_TOLERANCE 8.0   // Hz tolerance to consider frequencies a "match"

double freqHistory[HISTORY_SIZE];
int historyIndex = 0;
bool isNoteRinging = false;

// Instantly clear the buffer when the string is muted
void clearHistory() {
  for (int i = 0; i < HISTORY_SIZE; i++) {
    freqHistory[i] = 0.0;
  }
  historyIndex = 0;
}

// ====================================================================
// SETUP
// ====================================================================
void setup() {
    Serial.begin(115200);
    stripLow.begin(); stripLow.show();
    stripMid.begin(); stripMid.show();
    stripHigh.begin(); stripHigh.show();

    cyhal_adc_init(&native_adc, AUDIO_IN_PIN, NULL);
    cyhal_adc_channel_config_t chan_cfg;
    chan_cfg.enable_averaging = false;
    chan_cfg.min_acquisition_ns = 250;
    chan_cfg.enabled = true;
    cyhal_adc_channel_init_diff(&native_chan, &native_adc, AUDIO_IN_PIN, CYHAL_ADC_VNEG, &chan_cfg);

    cyhal_timer_cfg_t timer_cfg = {true, CYHAL_TIMER_DIR_UP, false, 9, 0, 0};
    cyhal_timer_init(&samplingTimer, NC, NULL);
    cyhal_timer_configure(&samplingTimer, &timer_cfg);
    cyhal_timer_set_frequency(&samplingTimer, 960000);
    cyhal_timer_register_callback(&samplingTimer, sampleAudioISR, NULL);
    cyhal_timer_enable_event(&samplingTimer, CYHAL_TIMER_IRQ_TERMINAL_COUNT, 3, true);

    cyhal_timer_start(&samplingTimer);
    Cy_SAR_StartConvert(SAR, CY_SAR_START_CONVERT_CONTINUOUS);
    Serial.println("System Running.");
}

// ====================================================================
// LOOP
// ====================================================================
void loop() {
    if (bufferReady) {
        MovingAvgFilter();

        FFT.windowing(vReal, SAMPLES, FFT_WIN_TYP_HANN, FFT_FORWARD);
        FFT.compute(vReal, vImag, SAMPLES, FFT_FORWARD);
        FFT.complexToMagnitude(vReal, vImag, SAMPLES);

        NoteDetectionAlgorithm();

        PeakDetectionLED();

        bufferReady = false;
    }
}

// Normally, peaks at lower frequencies get
// detected easier as the default level is already
// higher. Using a moving average we can measure that
// default level and remove it. Thus the detection later
// works over all frequencies using the same threshold.
void MovingAvgFilter()
{
  for (int i = 0; i < SAMPLES; i++) {
    double rawData = rawBuffer[i];
    mAvgSum -= mAvgBuffer[mAvgIndex];
    mAvgBuffer[mAvgIndex] = rawData;
    mAvgSum += rawData;
    mAvgIndex = (mAvgIndex + 1) % MAVG_WINDOW;
    vReal[i] = rawData - (mAvgSum / MAVG_WINDOW);
    vImag[i] = 0.0;
  }
}

void NoteDetectionAlgorithm()
{
  // Find the highest amplitude in this FFT frame (excluding DC bin 0)
  double maxMagnitude = 0;
  for(int i = 1; i < (SAMPLES/2); i++) {
      if(vReal[i] > maxMagnitude) {
          maxMagnitude = vReal[i];
      }
  }

  if (maxMagnitude < MIN_AMPLITUDE) {
      if (isNoteRinging) {
          Serial.println("--- Gate Closed (Note Released) ---");
          // TRIGGER MIDI NOTE OFF HERE
      }
      isNoteRinging = false;
      clearHistory(); 
      
  } else if (!isNoteRinging) {
      double currentFreq = FFT.majorPeak(vReal, SAMPLES, EFFECTIVE_FFT_RATE);

      freqHistory[historyIndex] = currentFreq;
      historyIndex = (historyIndex + 1) % HISTORY_SIZE;

      // Count matches
      int matchCount = 0;
      for (int i = 0; i < HISTORY_SIZE; i++) {
          if (freqHistory[i] > 0.0) {
              if (abs(freqHistory[i] - currentFreq) <= FREQ_TOLERANCE) {
                  matchCount++;
              }
          }
      }

      if (matchCount >= CONFIDENCE_THRESHOLD) {
          Serial.print(">>> STABLE FREQUENCY DETECTED: ");
          Serial.print(currentFreq);
          Serial.print(" Hz");
          Serial.print(", Note: ");
          Serial.println(getClosestNote(currentFreq));

          // TRIGGER MIDI NOTE ON HERE
          
          // Lock the algorithm until volume drops
          isNoteRinging = true; 
          clearHistory();
      }
  }
}

void PeakDetectionLED()
{
  // Peak Detection (Find Linear Max)
  double maxLow = 0, maxMid = 0, maxHigh = 0;
  for (int i = LOW_BIN_START; i <= LOW_BIN_END; i++)   if (vReal[i] > maxLow)  maxLow = vReal[i];
  for (int i = MID_BIN_START; i <= MID_BIN_END; i++)   if (vReal[i] > maxMid)  maxMid = vReal[i];
  for (int i = HIGH_BIN_START; i <= HIGH_BIN_END; i++) if (vReal[i] > maxHigh) maxHigh = vReal[i];

  // Convert to Decibels (dB)
  double dbLow  = (maxLow > 1.0)  ? 20.0 * log10(maxLow)  : 0.0;
  double dbMid  = (maxMid > 1.0)  ? 20.0 * log10(maxMid)  : 0.0;
  double dbHigh = (maxHigh > 1.0) ? 20.0 * log10(maxHigh) : 0.0;

  // Find the absolute loudest band in this frame
  double globalPeakDB = dbLow;
  if (dbMid > globalPeakDB) globalPeakDB = dbMid;
  if (dbHigh > globalPeakDB) globalPeakDB = dbHigh;

  // CASCADING GATE: 
  // If the Low band is within 6dB of the absolute loudest peak, 
  // we declare it the fundamental note and decrease everything above it.
  if (dbLow >= (globalPeakDB - 6.0)) {
      dbMid -= 30.0;
      dbHigh -= 30.0;
  } 
  // If Low wasn't the fundamental, check if Mid is driving the signal
  else if (dbMid >= (globalPeakDB - 6.0)) {
      dbHigh -= 25.0; // remove the decrease harmonics
  }

  if (dbLow < MIN_DB) dbLow = MIN_DB;
  if (dbMid < MIN_DB) dbMid = MIN_DB;
  if (dbHigh < MIN_DB) dbHigh = MIN_DB;

  int ledsLow  = map(constrain((int)dbLow, MIN_DB, MAX_DB), MIN_DB, MAX_DB, 0, NUM_LEDS);
  int ledsMid  = map(constrain((int)dbMid, MIN_DB, MAX_DB), MIN_DB, MAX_DB, 0, NUM_LEDS);
  int ledsHigh = map(constrain((int)dbHigh, MIN_DB, MAX_DB), MIN_DB, MAX_DB, 0, NUM_LEDS);

  updateVUMeter(stripLow, ledsLow, stripLow.Color(255, 0, 0));
  updateVUMeter(stripMid, ledsMid, stripMid.Color(0, 255, 0));
  updateVUMeter(stripHigh, ledsHigh, stripHigh.Color(0, 0, 255));
}