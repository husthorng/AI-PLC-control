
/****************************************************


 * ESP32 + A227 Vibration Sensor
 * Analog Input : GPIO34
 *
 * Output:
 * META,1,RUN001,0,T01,3000,500,0.5,4000,2048
 * WAVE,2048,2047,2050,2047,2055,...
 ****************************************************/

#define VIB_PIN 34

// Sampling parameters
#define SAMPLE_RATE 4000
#define SAMPLE_COUNT 2048

#define SAMPLE_INTERVAL_US (1000000UL / SAMPLE_RATE)

uint16_t waveData[SAMPLE_COUNT];

unsigned long sampleStart;
unsigned long nextSample;

// Run information
int runNumber = 1;
int testNumber = 1;

void setup()
{
  Serial.begin(115200);

  analogReadResolution(12);

  // ADC attenuation
  analogSetPinAttenuation(VIB_PIN, ADC_11db);

  pinMode(VIB_PIN, INPUT);

  delay(1000);

  Serial.println("ESP32 A227 Vibration System");
  Serial.println("System Ready");
}

void loop()
{
  captureWaveform();

  printMeta();

  printWave();

  // Delay between measurements
  delay(1000);

  runNumber++;
}

//==================================================
// Capture waveform
//==================================================

void captureWaveform()
{
  nextSample = micros();

  for (int i = 0; i < SAMPLE_COUNT; i++)
  {
    while ((long)(micros() - nextSample) < 0)
    {
      // Wait for sampling interval
    }

    waveData[i] = analogRead(VIB_PIN);

    nextSample += SAMPLE_INTERVAL_US;
  }
}

//==================================================
// Print META
//==================================================

void printMeta()
{
  char runID[16];

  sprintf(runID, "RUN%03d", runNumber);

  Serial.print("META,1,");
  Serial.print(runID);
  Serial.print(",0,T01,");
  Serial.print("3000,");
  Serial.print("500,");
  Serial.print("0.5,");
  Serial.print(SAMPLE_RATE);
  Serial.print(",");
  Serial.println(SAMPLE_COUNT);
}

//==================================================
// Print WAVE
//==================================================

void printWave()
{
  Serial.print("WAVE,");

  Serial.print(waveData[0]);

  for (int i = 1; i < SAMPLE_COUNT; i++)
  {
    Serial.print(",");
    Serial.print(waveData[i]);
  }

  Serial.println();
}
