//Blue LED ON eaiting for a bluetooth connection
//Green LED ON while monitoring
//Yellow LED blinks on a warning, Red LED blinks when seizure motion is detected

#include <Arduino.h>
#include "LSM6DS3.h"
#include "Wire.h"
#include "ble_alert.h"

LSM6DS3 myIMU(I2C_MODE, 0x6A);    //I2C device address 0x6A

const int SAMPLE_PERIOD_MS = 20;      //50 samples per second
const int WINDOW_SIZE = 100;          //100 samples = 2 seconds of data
const int STEP_SIZE = 50;             //check a new window every 1 second (windows overlap by half)

//Data window stored on the board
float accelMagnitude[WINDOW_SIZE];    //total acceleration (g)
float gyroX[WINDOW_SIZE];             //angular speed on each axis (deg/s)
float gyroY[WINDOW_SIZE];
float gyroZ[WINDOW_SIZE];
int sampleIndex = 0;
unsigned long lastSampleTime = 0;


const float CROSSING_DEADBAND = 20.0;      
const float ACCEL_MAX = 15.9;              
const float GYRO_MAX = 1990.0;            
const float ACCEL_MISSING = 0.1;          
const int MAX_BAD_SAMPLES = 10;           

//Results of processWindow()
float accelVariation = 0;     
float gyroStrength = 0;     
float shakeFrequency = 0;    
float rhythmVariation = 1;    
int badSampleCount = 0;       


const float ACCEL_SHAKE_THRESHOLD = 0.3;  
const float GYRO_SHAKE_THRESHOLD = 100.0;  
const float MIN_SHAKE_FREQUENCY = 2.5;     
const float MAX_SHAKE_FREQUENCY = 8.0;    
const float MAX_RHYTHM_VARIATION = 0.3;    
const int WARNING_WINDOWS = 5;             
const int CONFIRM_WINDOWS = 10;            
const int COOLDOWN_WINDOWS = 30;         

//Detection states
const int STATE_NORMAL = 0;
const int STATE_WARNING = 1;
const int STATE_SEIZURE = 2;
int detectionState = STATE_NORMAL;

int shakingWindowCount = 0;
int cooldownCount = 0;
bool sensorFault = false;

//Event record (doc step 6: timestamp, confidence, saved data window)
unsigned long shakingStartTime = 0;   //ms, when the shaking started
unsigned long lastShakingTime = 0;    //ms, last window that was shaking
float rhythmSum = 0;                  //used to average the rhythm over the event
int rhythmWindows = 0;
int seizureConfidence = 0;            //percent
float savedAccelMagnitude[WINDOW_SIZE];
float savedGyroX[WINDOW_SIZE];
float savedGyroY[WINDOW_SIZE];
float savedGyroZ[WINDOW_SIZE];

//LED
unsigned long lastBlinkTime = 0;
bool redState = false;

void updateLED() {
       if (detectionState == STATE_WARNING || detectionState == STATE_SEIZURE) {
        if (millis() - lastBlinkTime >= 250) {
            lastBlinkTime = millis();
            redState = !redState;
        }
        digitalWrite(LED_RED, !redState);            //LOW is ON
        if (detectionState == STATE_WARNING) {
            digitalWrite(LED_GREEN, !redState);      //red + green together = yellow
        } else {
            digitalWrite(LED_GREEN, HIGH);           //green off, red only
        }
    }
    else {
        digitalWrite(LED_RED, HIGH);
        digitalWrite(LED_GREEN, LOW);
        redState = false;
    }
}

//BLE
void detectorEvent(AlertStatus status, int confidence);

void onWarning() {
    Serial.println("WARNING: possible seizure");
    detectorEvent(ALERT_SUSPECTED, seizureConfidence);
}

void onWarningCleared() {
    Serial.println("Warning cleared");
    detectorEvent(ALERT_ENDED, 0);
}

void onSeizureDetected(unsigned long timeSeconds, int confidence) {
    Serial.print("SEIZURE DETECTED at ");
    Serial.print(timeSeconds);
    Serial.print(" s, confidence ");
    Serial.print(confidence);
    Serial.println("%");

    detectorEvent(ALERT_CONFIRMED, confidence);
}

void onSeizureEnded(unsigned long durationSeconds) {
    Serial.print("Seizure ended, shaking lasted ");
    Serial.print(durationSeconds);
    Serial.println(" s");

    detectorEvent(ALERT_ENDED, seizureConfidence);
}

void onSensorFault() {
    Serial.println("SENSOR FAULT: check the IMU");
}

//call when pressing cancel
void cancelWarning() {
    if (detectionState == STATE_WARNING) {
        detectionState = STATE_NORMAL;
        shakingWindowCount = 0;
        cooldownCount = COOLDOWN_WINDOWS;
        onWarningCleared();
    }
}

//Signal Processing
float average(float data[]) {
    float sum = 0;
    for (int i = 0; i < WINDOW_SIZE; i++) {
        sum += data[i];
    }
    return sum / WINDOW_SIZE;
}

float standardDeviation(float data[], float mean) {
    float sum = 0;
    for (int i = 0; i < WINDOW_SIZE; i++) {
        sum += (data[i] - mean) * (data[i] - mean);
    }
    return sqrt(sum / WINDOW_SIZE);
}

//Finds each jerk (each time the signal swings up past its average),
//then measures the time between jerks.
//Even spacing = rhythmic seizure jerk. Uneven spacing = random movement.
void measureRhythm(float data[], float mean) {
    int jerkTimes[WINDOW_SIZE];
    int jerkCount = 0;
    bool isAbove = data[0] > mean;
    for (int i = 1; i < WINDOW_SIZE; i++) {
        if (!isAbove && data[i] > mean + CROSSING_DEADBAND) {
            isAbove = true;
            jerkTimes[jerkCount] = i;   //sample number of this jerk
            jerkCount++;
        } else if (isAbove && data[i] < mean - CROSSING_DEADBAND) {
            isAbove = false;
        }
    }

    //Need at least 3 jerks to compare two gaps
    if (jerkCount < 3) {
        shakeFrequency = 0;
        rhythmVariation = 1;
        return;
    }

    //Average gap between jerks (in samples)
    float gapSum = 0;
    for (int j = 1; j < jerkCount; j++) {
        gapSum += jerkTimes[j] - jerkTimes[j - 1];
    }
    int gapCount = jerkCount - 1;
    float averageGap = gapSum / gapCount;

    //How much the gaps differ from the average, as a fraction of the average
    float spreadSum = 0;
    for (int j = 1; j < jerkCount; j++) {
        float gap = jerkTimes[j] - jerkTimes[j - 1];
        spreadSum += (gap - averageGap) * (gap - averageGap);
    }
    rhythmVariation = sqrt(spreadSum / gapCount) / averageGap;

    float samplesPerSecond = 1000.0 / SAMPLE_PERIOD_MS;
    shakeFrequency = samplesPerSecond / averageGap;
}

//Turns 2 seconds of raw data into 5 numbers the classifier can use
void processWindow() {
    //1. Sensor quality: count saturated or missing samples
    badSampleCount = 0;
    for (int i = 0; i < WINDOW_SIZE; i++) {
        bool missing = accelMagnitude[i] < ACCEL_MISSING;
        bool saturated = accelMagnitude[i] > ACCEL_MAX ||
                         fabs(gyroX[i]) > GYRO_MAX || fabs(gyroY[i]) > GYRO_MAX || fabs(gyroZ[i]) > GYRO_MAX;
        if (missing || saturated) {
            badSampleCount++;
        }
    }

    //2. Movement strength (standard deviation removes the sensor bias and gravity)
    float accelMean = average(accelMagnitude);
    accelVariation = standardDeviation(accelMagnitude, accelMean);

    float gyroXMean = average(gyroX);
    float gyroYMean = average(gyroY);
    float gyroZMean = average(gyroZ);
    float gyroXVariation = standardDeviation(gyroX, gyroXMean);
    float gyroYVariation = standardDeviation(gyroY, gyroYMean);
    float gyroZVariation = standardDeviation(gyroZ, gyroZMean);
    gyroStrength = sqrt(gyroXVariation * gyroXVariation +
                        gyroYVariation * gyroYVariation +
                        gyroZVariation * gyroZVariation);

    //3. Speed and steadiness of the shaking, from the gyro axis moving the most
    if (gyroXVariation >= gyroYVariation && gyroXVariation >= gyroZVariation) {
        measureRhythm(gyroX, gyroXMean);
    } else if (gyroYVariation >= gyroZVariation) {
        measureRhythm(gyroY, gyroYMean);
    } else {
        measureRhythm(gyroZ, gyroZMean);
    }
}


void saveWindow() {
    for (int i = 0; i < WINDOW_SIZE; i++) {
        savedAccelMagnitude[i] = accelMagnitude[i];
        savedGyroX[i] = gyroX[i];
        savedGyroY[i] = gyroY[i];
        savedGyroZ[i] = gyroZ[i];
    }
}

void classifyWindow() {
    //Bad data: do not use this window, report the fault once
    if (badSampleCount > MAX_BAD_SAMPLES) {
        if (!sensorFault) {
            sensorFault = true;
            onSensorFault();
        }
        return;
    }
    sensorFault = false;

    //False alarm checks: the window only counts if ALL of these are true
    bool strongMovement = accelVariation > ACCEL_SHAKE_THRESHOLD &&
                          gyroStrength > GYRO_SHAKE_THRESHOLD;        //rejects typing, small gestures
    bool seizureSpeed = shakeFrequency >= MIN_SHAKE_FREQUENCY &&
                        shakeFrequency <= MAX_SHAKE_FREQUENCY;         //rejects walking/running arm swing
    bool steadyRhythm = rhythmVariation <= MAX_RHYTHM_VARIATION;       //rejects random shaking, sports
    bool isShaking = strongMovement && seizureSpeed && steadyRhythm;

    //Cooldown after a cancel or a seizure: ignore shaking for a while
    if (cooldownCount > 0) {
        cooldownCount--;
        isShaking = false;
    }

    //Count shaking windows up, calm windows down (one calm window does not reset it)
    if (isShaking) {
        if (shakingWindowCount == 0) {
            shakingStartTime = millis();
            rhythmSum = 0;
            rhythmWindows = 0;
        }
        if (shakingWindowCount < CONFIRM_WINDOWS) {
            shakingWindowCount++;
        }
        lastShakingTime = millis();
        rhythmSum += rhythmVariation;
        rhythmWindows++;
    } else if (shakingWindowCount > 0) {
        shakingWindowCount--;
    }

    //State changes
    if (detectionState == STATE_NORMAL && shakingWindowCount >= WARNING_WINDOWS) {
        detectionState = STATE_WARNING;
        seizureConfidence = (int)(100 * (1 - rhythmSum / rhythmWindows));
        onWarning();
    } else if (detectionState == STATE_WARNING && shakingWindowCount >= CONFIRM_WINDOWS) {
        detectionState = STATE_SEIZURE;
        //Confidence: steadier rhythm = more seizure-like
        float averageRhythm = rhythmSum / rhythmWindows;
        seizureConfidence = (int)(100 * (1 - averageRhythm));
        saveWindow();
        onSeizureDetected(millis() / 1000, seizureConfidence);
    } else if (detectionState == STATE_WARNING && shakingWindowCount == 0) {
        detectionState = STATE_NORMAL;      //false start, shaking stopped on its own
        onWarningCleared();
    } else if (detectionState == STATE_SEIZURE && shakingWindowCount == 0) {
        detectionState = STATE_NORMAL;
        cooldownCount = COOLDOWN_WINDOWS;
        onSeizureEnded((lastShakingTime - shakingStartTime) / 1000);
    }

    //Print values for tuning the thresholds
    Serial.print("accel: ");
    Serial.print(accelVariation, 2);
    Serial.print(" g  gyro: ");
    Serial.print(gyroStrength, 1);
    Serial.print(" dps  freq: ");
    Serial.print(shakeFrequency, 1);
    Serial.print(" Hz  rhythm: ");
    Serial.print(rhythmVariation, 2);
    Serial.print("  count: ");
    Serial.println(shakingWindowCount);
}


void setup() {
    Serial.begin(115200);
    delay(3000);                          //time to open the Serial Monitor
    
    //LEDs
    pinMode(LED_RED, OUTPUT);
    pinMode(LED_GREEN, OUTPUT);
    pinMode(LED_BLUE, OUTPUT);

    digitalWrite(LED_RED, HIGH);
    digitalWrite(LED_GREEN, LOW); //LOW is ON
    digitalWrite(LED_BLUE, HIGH);

    //BLE
    bleAlertBegin();

    

    if (myIMU.begin() != 0) {
        Serial.println("Device error");
    } else {
        Serial.println("Device OK!");
    }
}

void loop() {
    updateLED();
    alertPoll();
    //Wait until it is time for the next sample
    if (millis() - lastSampleTime < SAMPLE_PERIOD_MS) {
        delay(1);
        return;
    }
    lastSampleTime += SAMPLE_PERIOD_MS;

    //Read the IMU and store the sample in the window
    float ax = myIMU.readFloatAccelX();
    float ay = myIMU.readFloatAccelY();
    float az = myIMU.readFloatAccelZ();
    accelMagnitude[sampleIndex] = sqrt(ax * ax + ay * ay + az * az);
    gyroX[sampleIndex] = myIMU.readFloatGyroX();
    gyroY[sampleIndex] = myIMU.readFloatGyroY();
    gyroZ[sampleIndex] = myIMU.readFloatGyroZ();
    sampleIndex++;

    //Window is full: process it, classify it, then slide forward 1 second
    if (sampleIndex == WINDOW_SIZE) {
        processWindow();
        classifyWindow();

        //Keep the newest second of data so the next window overlaps this one
        for (int i = 0; i < WINDOW_SIZE - STEP_SIZE; i++) {
            accelMagnitude[i] = accelMagnitude[i + STEP_SIZE];
            gyroX[i] = gyroX[i + STEP_SIZE];
            gyroY[i] = gyroY[i + STEP_SIZE];
            gyroZ[i] = gyroZ[i + STEP_SIZE];
        }
        sampleIndex = WINDOW_SIZE - STEP_SIZE;
    }
}
