
#include <Arduino.h>
#include <math.h>
#include "CNC_BPNN_Model.h"

// ========================================
// 1. ESP32 腳位設定
// ========================================

#define ADC_PIN       34

#define LED1_PIN      13
#define LED2_PIN      12

// ========================================
// 2. 取樣設定
// ========================================

#define SAMPLES       1024
#define SAMPLING_FREQ 4000

#define SAMPLE_PERIOD_US (1000000UL / SAMPLING_FREQ)

// ========================================
// 3. BPNN 神經網路設定
// ========================================

#define INPUT_N       8
#define HIDDEN_N      16

#define ANOMALY_THRESHOLD 0.5f

// ========================================
// 4. LED 警示設定
// ========================================

#define BLINK_INTERVAL 250
#define ALARM_DURATION 3000

// ========================================
// 5. 資料陣列
// ========================================

float vibration[SAMPLES];

float fftReal[SAMPLES];
float fftImag[SAMPLES];

float inputData[INPUT_N];

// ========================================
// 6. FFT Radix-2
// ========================================

void performFFT(float real[], float imag[], int n) {

  int j = 0;

  for (int i = 1; i < n; i++) {

    int bit = n >> 1;

    while (j & bit) {
      j ^= bit;
      bit >>= 1;
    }

    j ^= bit;

    if (i < j) {

      float temp = real[i];
      real[i] = real[j];
      real[j] = temp;

      temp = imag[i];
      imag[i] = imag[j];
      imag[j] = temp;
    }
  }

  for (int len = 2; len <= n; len <<= 1) {

    float angle = -2.0f * PI / len;

    float wLenReal = cosf(angle);
    float wLenImag = sinf(angle);

    for (int i = 0; i < n; i += len) {

      float wReal = 1.0f;
      float wImag = 0.0f;

      for (int k = 0; k < len / 2; k++) {

        int u = i + k;
        int v = i + k + len / 2;

        float vReal =
          real[v] * wReal - imag[v] * wImag;

        float vImag =
          real[v] * wImag + imag[v] * wReal;

        real[v] = real[u] - vReal;
        imag[v] = imag[u] - vImag;

        real[u] += vReal;
        imag[u] += vImag;

        float nextReal =
          wReal * wLenReal - wImag * wLenImag;

        float nextImag =
          wReal * wLenImag + wImag * wLenReal;

        wReal = nextReal;
        wImag = nextImag;
      }
    }
  }
}

// ========================================
// 7. A227 振動資料取樣
// ========================================

void acquireVibration() {

  uint32_t nextSample = micros();

  for (int i = 0; i < SAMPLES; i++) {

    while ((int32_t)(micros() - nextSample) < 0) {
      // 等待取樣時間
    }

    vibration[i] = (float)analogRead(ADC_PIN);

    nextSample += SAMPLE_PERIOD_US;
  }
}

// ========================================
// 8. 時域特徵計算
// ========================================

void calculateTimeFeatures() {

  float mean = 0.0f;
  float sumSquare = 0.0f;

  float maxValue = -1e9f;
  float minValue =  1e9f;
  float peak = 0.0f;

  // 計算平均值
  for (int i = 0; i < SAMPLES; i++) {
    mean += vibration[i];
  }

  mean /= SAMPLES;

  // 去除 DC 成分
  for (int i = 0; i < SAMPLES; i++) {

    vibration[i] -= mean;

    float x = vibration[i];

    sumSquare += x * x;

    if (x > maxValue) maxValue = x;
    if (x < minValue) minValue = x;

    if (fabsf(x) > peak) {
      peak = fabsf(x);
    }
  }

  float variance = sumSquare / SAMPLES;

  float rms = sqrtf(variance);

  // X1 RMS
  inputData[0] = rms;

  // X2 Standard Deviation
  inputData[1] = rms;

  // X3 Peak-to-Peak
  inputData[2] = maxValue - minValue;

  // X4 Crest Factor
  inputData[3] =
    (rms > 0.000001f) ? peak / rms : 0.0f;

  // X5 Kurtosis：Fisher excess kurtosis
  float fourthMoment = 0.0f;

  for (int i = 0; i < SAMPLES; i++) {

    float x = vibration[i];
    float x2 = x * x;

    fourthMoment += x2 * x2;
  }

  fourthMoment /= SAMPLES;

  if (variance > 0.000001f) {

    inputData[4] =
      fourthMoment / (variance * variance) - 3.0f;

  } else {

    inputData[4] = 0.0f;
  }
}

// ========================================
// 9. 頻域特徵計算
// ========================================

void calculateFrequencyFeatures() {

  // Hann Window
  for (int i = 0; i < SAMPLES; i++) {

    float window =
      0.5f - 0.5f *
      cosf(2.0f * PI * i / (SAMPLES - 1));

    fftReal[i] = vibration[i] * window;
    fftImag[i] = 0.0f;
  }

  performFFT(fftReal, fftImag, SAMPLES);

  float totalPower = 0.0f;
  float weightedFrequency = 0.0f;

  float maxPower = 0.0f;
  float dominantFrequency = 0.0f;

  for (int i = 1; i < SAMPLES / 2; i++) {

    float re = fftReal[i];
    float im = fftImag[i];

    float power = re * re + im * im;

    float frequency =
      (float)i * SAMPLING_FREQ / SAMPLES;

    totalPower += power;

    weightedFrequency += frequency * power;

    if (power > maxPower) {

      maxPower = power;
      dominantFrequency = frequency;
    }
  }

  // X6 Dominant Frequency
  inputData[5] = dominantFrequency;

  // X7 Spectral Centroid
  inputData[6] =
    (totalPower > 0.000001f)
    ? weightedFrequency / totalPower
    : 0.0f;

  // X8 Band Power
  inputData[7] =
    totalPower / (SAMPLES * SAMPLES);
}

// ========================================
// 10. BPNN 8-16-1 推論
// ========================================

float predictCNC(float data[INPUT_N]) {

  float hidden[HIDDEN_N];

  // Input → Hidden
  for (int j = 0; j < HIDDEN_N; j++) {

    float sum = NN_B1[j];

    for (int i = 0; i < INPUT_N; i++) {

      float x =
        (data[i] - NN_MEAN[i]) / NN_SCALE[i];

      sum += x * NN_W1[i][j];
    }

    // ReLU
    hidden[j] =
      (sum > 0.0f) ? sum : 0.0f;
  }

  // Hidden → Output
  float output = NN_B2[0];

  for (int j = 0; j < HIDDEN_N; j++) {

    output += hidden[j] * NN_W2[j][0];
  }

  // Sigmoid
  if (output >= 0.0f) {

    return 1.0f / (1.0f + expf(-output));

  } else {

    float e = expf(output);

    return e / (1.0f + e);
  }
}

// ========================================
// 11. LED 正常狀態
// ========================================

void normalLED() {

  digitalWrite(LED1_PIN, HIGH);

  digitalWrite(LED2_PIN, LOW);

  Serial.println("LED1 ON  | LED2 OFF");
}

// ========================================
// 12. LED 異常警示
// ========================================

void abnormalLED() {

  // LED1 熄滅
  digitalWrite(LED1_PIN, LOW);

  Serial.println();
  Serial.println("!!! CNC ABNORMAL !!!");

  Serial.println("LED1 OFF");
  Serial.println("LED2 BLINK FOR 3 SECONDS");

  // LED2 閃爍 3 秒
  unsigned long startTime = millis();

  bool ledState = false;

  while (millis() - startTime < ALARM_DURATION) {

    ledState = !ledState;

    digitalWrite(LED2_PIN, ledState);

    delay(BLINK_INTERVAL);
  }

  // 3 秒後 LED2 熄滅
  digitalWrite(LED2_PIN, LOW);

  // 異常時 LED1 保持熄滅
  digitalWrite(LED1_PIN, LOW);

  Serial.println("LED2 OFF");
  Serial.println("警示結束，準備下一次取樣");
}

// ========================================
// 13. 顯示特徵資料
// ========================================

void printFeatures() {

  Serial.println();
  Serial.println("===== CNC Vibration Features =====");

  Serial.printf("X1 RMS              : %.4f\n", inputData[0]);
  Serial.printf("X2 Std              : %.4f\n", inputData[1]);
  Serial.printf("X3 Peak-to-Peak     : %.4f\n", inputData[2]);
  Serial.printf("X4 Crest Factor     : %.4f\n", inputData[3]);
  Serial.printf("X5 Kurtosis         : %.4f\n", inputData[4]);
  Serial.printf("X6 Dominant Freq    : %.4f Hz\n", inputData[5]);
  Serial.printf("X7 Spectral Centroid: %.4f Hz\n", inputData[6]);
  Serial.printf("X8 Band Power       : %.6f\n", inputData[7]);
}

// ========================================
// 14. 初始化
// ========================================

void setup() {

  Serial.begin(115200);

  pinMode(LED1_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);

  pinMode(ADC_PIN, INPUT);

  digitalWrite(LED1_PIN, LOW);
  digitalWrite(LED2_PIN, LOW);

  analogReadResolution(12);
  analogSetPinAttenuation(ADC_PIN, ADC_11db);

  delay(1000);

  Serial.println();
  Serial.println("=================================");
  Serial.println(" CNC Vibration Diagnosis System");
  Serial.println(" ESP32 + A227 + BPNN 8-16-1");
  Serial.println("=================================");

  Serial.println("ADC GPIO34 Ready");
  Serial.println("LED1 GPIO13 Normal");
  Serial.println("LED2 GPIO12 Abnormal");

  // 初始狀態：尚未完成診斷，兩燈熄滅
}

// ========================================
// 15. 主程式
// ========================================

void loop() {

  Serial.println();
  Serial.println("開始 CNC 振動取樣...");

  // Step 1：取樣
  acquireVibration();

  // Step 2：時域特徵
  calculateTimeFeatures();

  // Step 3：頻域特徵
  calculateFrequencyFeatures();

  // Step 4：顯示特徵
  printFeatures();

  // Step 5：AI 診斷
  float probability = predictCNC(inputData);

  Serial.println();
  Serial.println("===== BPNN Diagnosis =====");

  Serial.printf(
    "Abnormal Probability: %.4f\n",
    probability
  );

  // Step 6：正常／異常判斷
  if (probability >= ANOMALY_THRESHOLD) {

    Serial.println("CNC Status: ABNORMAL");

    // LED1 OFF，LED2 閃爍 3 秒
    abnormalLED();

  } else {

    Serial.println("CNC Status: NORMAL");

    // LED1 ON，LED2 OFF
    normalLED();
  }

  Serial.println("==========================");

  delay(500);
}
