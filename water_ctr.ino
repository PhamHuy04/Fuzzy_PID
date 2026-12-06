#define BLYNK_TEMPLATE_ID "TMPL6GP44hfet"
#define BLYNK_TEMPLATE_NAME "New Template"
#define BLYNK_AUTH_TOKEN "JxlQild96FjzWn2cd_LjHV2Gc95ZSOSR"

#define ENABLE_USER_AUTH
#define ENABLE_DATABASE

#include <WiFiClientSecure.h>
#include <FirebaseClient.h>

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <esp_arduino_version.h>
#include <math.h>

char ssid[] = "TANG 3-4 NHA 15";
char pass[] = "tang34doanket2023";

#define FIREBASE_API_KEY "AIzaSyCAWg75VNcpIJTXmyXgHX5lDmCY7Av52fY"
#define FIREBASE_DATABASE_URL "https://history-data-936c0-default-rtdb.firebaseio.com/"
#define FIREBASE_USER_EMAIL "esp32.fuzzypid@gmail.com"
#define FIREBASE_USER_PASSWORD "FuzzyPID_ESP32@2026"


#define SENSOR_ADC_PIN 1
#define MOSFET_PIN 6

#define PWM_CHANNEL 0
#define PWM_FREQ 5000
#define PWM_RES 8

#define VPIN_PUMP V0
#define VPIN_MOISTURE V1
#define VPIN_SETPOINT V2

const int ADC_DRY = 3200;
const int ADC_WET = 1160;

const int PWM_MAX = 255;
const int PUMP_MIN_DUTY = 170;

const uint32_t CONTROL_INTERVAL_MS = 2000;
const uint32_t MAX_PUMP_ON_MS = 3000;
const uint32_t SOAK_TIME_MS = 5000;

const float DEADBAND = 2.0f;
const float SENSOR_ALPHA = 0.25f;

const float BASE_KP = 1.5f;
const float BASE_KI = 0.008f;
const float BASE_KD = 5.0f;

const float ERROR_SCALE = 20.0f;
const float DERIVATIVE_SCALE = 2.5f;

const float KP_MIN = 0.5f;
const float KP_MAX = 3.0f;

const float KI_MIN = 0.001f;
const float KI_MAX = 0.020f;

const float KD_MIN = 1.0f;
const float KD_MAX = 8.0f;

const float INTEGRAL_MIN = 0.0f;
const float INTEGRAL_MAX = 10000.0f;

const float GAIN_FILTER_ALPHA = 0.25f;

BlynkTimer timer;


WiFiClientSecure firebaseSSL;

using AsyncClient = AsyncClientClass;

AsyncClient firebaseClient(firebaseSSL);

UserAuth firebaseAuth(
    FIREBASE_API_KEY,
    FIREBASE_USER_EMAIL,
    FIREBASE_USER_PASSWORD,
    3000
);

FirebaseApp firebaseApp;

RealtimeDatabase Database;
void firebaseAuthCallback(AsyncResult &result);
void firebaseHistoryCallback(AsyncResult &result);

uint32_t firebaseRecordCount = 0;


float setpoint = 60.0f;
bool autoEnabled = false;

int currentRawADC = 0;
int currentMoisture = 0;
int appliedPWM = 0;

float moistureFiltered = 0.0f;
float previousError = 0.0f;
float integralState = 0.0f;

float currentKp = BASE_KP;
float currentKi = BASE_KI;
float currentKd = BASE_KD;

float controllerOutput = 0.0f;

bool sensorInitialized = false;
bool previousErrorInitialized = false;
bool pumpPulseActive = false;

uint32_t pumpPulseStartMs = 0;
uint32_t soakUntilMs = 0;

const float MF_CENTERS[5] = {
    -1.0f, -0.5f, 0.0f, 0.5f, 1.0f
};

const int8_t RULE_KP[5][5] = {
    { 2,  2,  1,  0, -1},
    { 1,  1,  0, -1, -1},
    { 0,  0,  0,  0,  0},
    {-1, -1,  0,  1,  2},
    {-1,  0,  1,  2,  2}
};

const int8_t RULE_KI[5][5] = {
    {-2, -2, -1, -2, -2},
    {-1, -1,  0, -1, -1},
    { 1,  1,  2,  1,  1},
    {-1,  0,  1,  0, -1},
    {-2, -1, -1, -2, -2}
};

const int8_t RULE_KD[5][5] = {
    { 2,  1, -1,  1,  2},
    { 2,  1, -1,  1,  2},
    { 2,  1, -1,  1,  2},
    { 2,  1, -1,  1,  2},
    { 2,  1, -1,  1,  2}
};

float triangularMF(float x, int index)
{
    if (index == 0)
    {
        if (x <= -1.0f) return 1.0f;
        if (x >= -0.5f) return 0.0f;

        return (-0.5f - x) / 0.5f;
    }

    if (index == 4)
    {
        if (x >= 1.0f) return 1.0f;
        if (x <= 0.5f) return 0.0f;

        return (x - 0.5f) / 0.5f;
    }

    float center = MF_CENTERS[index];

    if (x <= center - 0.5f || x >= center + 0.5f)
    {
        return 0.0f;
    }

    if (x <= center)
    {
        return (x - (center - 0.5f)) / 0.5f;
    }

    return ((center + 0.5f) - x) / 0.5f;
}

void calculateMembership(
    float input,
    float membership[5]
)
{
    input = constrain(input, -1.0f, 1.0f);

    for (int i = 0; i < 5; i++)
    {
        membership[i] = triangularMF(input, i);
    }
}

float fuzzyInference(
    const float errorMF[5],
    const float derivativeMF[5],
    const int8_t rules[5][5]
)
{
    float numerator = 0.0f;
    float denominator = 0.0f;

    for (int i = 0; i < 5; i++)
    {
        for (int j = 0; j < 5; j++)
        {
            float firingStrength =
                errorMF[i] * derivativeMF[j];

            numerator +=
                firingStrength * rules[i][j];

            denominator += firingStrength;
        }
    }

    if (denominator <= 0.000001f)
    {
        return 0.0f;
    }

    return numerator / denominator / 2.0f;
}

void updateFuzzyPIDGains(
    float error,
    float errorRate
)
{
    float errorMF[5];
    float derivativeMF[5];

    float normalizedError =
        error / ERROR_SCALE;

    float normalizedDerivative =
        errorRate / DERIVATIVE_SCALE;

    calculateMembership(
        normalizedError,
        errorMF
    );

    calculateMembership(
        normalizedDerivative,
        derivativeMF
    );

    float fuzzyKp = fuzzyInference(
        errorMF,
        derivativeMF,
        RULE_KP
    );

    float fuzzyKi = fuzzyInference(
        errorMF,
        derivativeMF,
        RULE_KI
    );

    float fuzzyKd = fuzzyInference(
        errorMF,
        derivativeMF,
        RULE_KD
    );

    float targetKp =
        BASE_KP * (1.0f + 0.40f * fuzzyKp);

    float targetKi =
        BASE_KI * (1.0f + 0.80f * fuzzyKi);

    float targetKd =
        BASE_KD * (1.0f + 0.60f * fuzzyKd);

    targetKp = constrain(
        targetKp,
        KP_MIN,
        KP_MAX
    );

    targetKi = constrain(
        targetKi,
        KI_MIN,
        KI_MAX
    );

    targetKd = constrain(
        targetKd,
        KD_MIN,
        KD_MAX
    );

    currentKp +=
        GAIN_FILTER_ALPHA * (targetKp - currentKp);

    currentKi +=
        GAIN_FILTER_ALPHA * (targetKi - currentKi);

    currentKd +=
        GAIN_FILTER_ALPHA * (targetKd - currentKd);
}

void resetPID()
{
    integralState = 0.0f;
    previousError = 0.0f;
    previousErrorInitialized = false;

    currentKp = BASE_KP;
    currentKi = BASE_KI;
    currentKd = BASE_KD;

    controllerOutput = 0.0f;
}

void writePumpPWM(int duty)
{
    duty = constrain(duty, 0, PWM_MAX);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(MOSFET_PIN, (uint32_t)duty);
#else
    ledcWrite(PWM_CHANNEL, (uint32_t)duty);
#endif
}

void setupPWM()
{
    pinMode(MOSFET_PIN, OUTPUT);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
    bool success = ledcAttach(
        MOSFET_PIN,
        PWM_FREQ,
        PWM_RES
    );

    if (!success)
    {
        Serial.println("PWM initialization failed!");

        while (true)
        {
            delay(1000);
        }
    }
#else
    ledcSetup(
        PWM_CHANNEL,
        PWM_FREQ,
        PWM_RES
    );

    ledcAttachPin(
        MOSFET_PIN,
        PWM_CHANNEL
    );
#endif

    writePumpPWM(0);
}

void stopPumpOutput()
{
    writePumpPWM(0);

    appliedPWM = 0;
    pumpPulseActive = false;
}

void stopPumpAndClearSoak()
{
    stopPumpOutput();
    soakUntilMs = 0;
}

bool isSoaking(uint32_t now)
{
    if (soakUntilMs == 0)
    {
        return false;
    }

    if ((int32_t)(now - soakUntilMs) < 0)
    {
        return true;
    }

    soakUntilMs = 0;

    return false;
}

void controlPump(int requestedPWM)
{
    uint32_t now = millis();

    requestedPWM = constrain(
        requestedPWM,
        0,
        PWM_MAX
    );

    if (requestedPWM <= 0)
    {
        if (pumpPulseActive)
        {
            stopPumpOutput();
            soakUntilMs = now + SOAK_TIME_MS;
        }
        else
        {
            writePumpPWM(0);
            appliedPWM = 0;
        }

        return;
    }

    if (isSoaking(now))
    {
        writePumpPWM(0);
        appliedPWM = 0;

        return;
    }

    if (!pumpPulseActive)
    {
        pumpPulseActive = true;
        pumpPulseStartMs = now;
    }

    requestedPWM = constrain(
        requestedPWM,
        PUMP_MIN_DUTY,
        PWM_MAX
    );

    appliedPWM = requestedPWM;

    writePumpPWM(appliedPWM);
}

void servicePumpSafety()
{
    if (!pumpPulseActive)
    {
        return;
    }

    if (millis() - pumpPulseStartMs >= MAX_PUMP_ON_MS)
    {
        stopPumpOutput();

        soakUntilMs =
            millis() + SOAK_TIME_MS;

        Serial.println(
            "Soaking"
        );
    }
}

int readSensorSmooth()
{
    const int NUM_READINGS = 15;

    int readings[NUM_READINGS];

    for (int i = 0; i < NUM_READINGS; i++)
    {
        readings[i] = analogRead(SENSOR_ADC_PIN);
        delay(2);
    }

    for (int i = 0; i < NUM_READINGS - 1; i++)
    {
        for (int j = i + 1; j < NUM_READINGS; j++)
        {
            if (readings[j] < readings[i])
            {
                int temp = readings[i];

                readings[i] = readings[j];
                readings[j] = temp;
            }
        }
    }

    long sum = 0;

    for (int i = 3; i < 12; i++)
    {
        sum += readings[i];
    }

    return (int)(sum / 9);
}

float calculateMoisture(int rawADC)
{
    if (ADC_DRY == ADC_WET)
    {
        return 0.0f;
    }

    float moisture =
        100.0f * (ADC_DRY - rawADC) /
        (float)(ADC_DRY - ADC_WET);

    return constrain(
        moisture,
        0.0f,
        100.0f
    );
}

void updateBlynk()
{
    if (Blynk.connected())
    {
        Blynk.virtualWrite(
            VPIN_MOISTURE,
            currentMoisture
        );
    }
}

int convertOutputToPWM(float output)
{
    if (output <= 0.0f)
    {
        return 0;
    }

    output = constrain(
        output,
        0.0f,
        (float)PWM_MAX
    );

    float pwmRange =
        PWM_MAX - PUMP_MIN_DUTY;

    int pwm = PUMP_MIN_DUTY +
        (int)roundf(
            output * pwmRange / PWM_MAX
        );

    return constrain(
        pwm,
        PUMP_MIN_DUTY,
        PWM_MAX
    );
}

float calculatePID(
    float error,
    float dt,
    bool allowIntegration
)
{
    float errorRate = 0.0f;

    if (previousErrorInitialized && dt > 0.0f)
    {
        errorRate =
            (error - previousError) / dt;
    }

    updateFuzzyPIDGains(
        error,
        errorRate
    );

    float proportional =
        currentKp * error;

    float derivative =
        currentKd * errorRate;

    float candidateIntegral =
        integralState;

    if (allowIntegration)
    {
        candidateIntegral += error * dt;

        candidateIntegral = constrain(
            candidateIntegral,
            INTEGRAL_MIN,
            INTEGRAL_MAX
        );
    }

    float candidateOutput =
        proportional +
        currentKi * candidateIntegral +
        derivative;

    if (allowIntegration &&
        candidateOutput <= PWM_MAX)
    {
        integralState = candidateIntegral;
    }

    float output =
        proportional +
        currentKi * integralState +
        derivative;

    previousError = error;
    previousErrorInitialized = true;

    return constrain(
        output,
        0.0f,
        (float)PWM_MAX
    );
}

void printControlData(
    float error,
    float errorRate,
    float output,
    int pwm,
    const char *status
)
{
    Serial.printf(
        "ADC: %d | Moisture: %.2f%% | Setpoint: %.2f%% | Error: %.2f | dError: %.3f | Kp: %.4f | Ki: %.5f | Kd: %.4f | Output: %.2f | PWM: %d | Status: %s\n",
        currentRawADC,
        moistureFiltered,
        setpoint,
        error,
        errorRate,
        currentKp,
        currentKi,
        currentKd,
        output,
        pwm,
        status
    );
}


void saveFirebaseHistory(const char *status)
{
    if (WiFi.status() != WL_CONNECTED)
    {
        return;
    }

    if (!firebaseApp.ready())
    {
        return;
    }

    float error = setpoint - moistureFiltered;

    JsonWriter writer;

    object_t json;
    object_t obj1;
    object_t obj2;
    object_t obj3;
    object_t obj4;
    object_t obj5;
    object_t obj6;
    object_t obj7;
    object_t obj8;
    object_t obj9;
    object_t obj10;

    writer.create(
        obj1,
        "uptime_ms",
        millis()
    );

    writer.create(
        obj2,
        "moisture",
        number_t(moistureFiltered, 2)
    );

    writer.create(
        obj3,
        "setpoint",
        number_t(setpoint, 2)
    );

    writer.create(
        obj4,
        "error",
        number_t(error, 2)
    );

    writer.create(
        obj5,
        "kp",
        number_t(currentKp, 4)
    );

    writer.create(
        obj6,
        "ki",
        number_t(currentKi, 5)
    );

    writer.create(
        obj7,
        "kd",
        number_t(currentKd, 4)
    );

    writer.create(
        obj8,
        "pwm",
        appliedPWM
    );

    writer.create(
        obj9,
        "auto",
        autoEnabled
    );

    writer.create(
        obj10,
        "status",
        string_t(status)
    );

    writer.join(
        json,
        10,
        obj1,
        obj2,
        obj3,
        obj4,
        obj5,
        obj6,
        obj7,
        obj8,
        obj9,
        obj10
    );

    Database.push<object_t>(
        firebaseClient,
        "/FuzzyPID/History",
        json,
        firebaseHistoryCallback,
        "historyUpload"
    );
}


void firebaseHistoryCallback(AsyncResult &result)
{
    if (!result.isResult())
    {
        return;
    }

    if (result.isError())
    {
        Serial.printf(
            "Firebase history error: %s\n",
            result.error().message().c_str()
        );
    }

    if (result.available())
    {
        firebaseRecordCount++;

        Serial.printf(
            "Firebase history saved. Total: %lu\n",
            (unsigned long)firebaseRecordCount
        );
    }
}



void processFuzzyPID()
{
    uint32_t now = millis();

    currentRawADC = readSensorSmooth();

    float moistureRaw =
        calculateMoisture(currentRawADC);

    if (!sensorInitialized)
    {
        moistureFiltered = moistureRaw;
        sensorInitialized = true;
    }
    else
    {
        moistureFiltered =
            SENSOR_ALPHA * moistureRaw +
            (1.0f - SENSOR_ALPHA) * moistureFiltered;
    }

    currentMoisture =
        (int)roundf(moistureFiltered);

    updateBlynk();

    if (!autoEnabled)
    {
        stopPumpAndClearSoak();
        resetPID();

        Serial.printf(
            "ADC: %d | Moisture: %.2f%% | AUTO: OFF\n",
            currentRawADC,
            moistureFiltered
        );
        saveFirebaseHistory("AUTO OFF");

        return;
    }

    float error =
        setpoint - moistureFiltered;

    if (error <= DEADBAND)
    {
        stopPumpAndClearSoak();
        resetPID();

        printControlData(
            error,
            0.0f,
            0.0f,
            0,
            "TARGET REACHED"
        );
        saveFirebaseHistory("TARGET REACHED");

        return;
    }

    const float dt =
        CONTROL_INTERVAL_MS / 1000.0f;

    bool soaking = isSoaking(now);

    float errorRate = 0.0f;

    if (previousErrorInitialized)
    {
        errorRate =
            (error - previousError) / dt;
    }

    controllerOutput = calculatePID(
        error,
        dt,
        !soaking
    );

    if (soaking)
    {
        writePumpPWM(0);
        appliedPWM = 0;

        printControlData(
            error,
            errorRate,
            controllerOutput,
            0,
            "SOAKING"
        );
        saveFirebaseHistory("SOAKING");

        return;
    }

    int requestedPWM =
        convertOutputToPWM(controllerOutput);

    controlPump(requestedPWM);

    printControlData(
        error,
        errorRate,
        controllerOutput,
        appliedPWM,
        pumpPulseActive ? "PUMP ON" : "PUMP OFF"
    );
    saveFirebaseHistory(
    pumpPulseActive ? "PUMP ON" : "PUMP OFF"
);
}

BLYNK_WRITE(VPIN_PUMP)
{
    int value = param.asInt();

    autoEnabled = (value == 1);

    if (!autoEnabled)
    {
        stopPumpAndClearSoak();
        resetPID();

        Serial.println(
            "AUTO CONTROL: DISABLED"
        );
    }
    else
    {
        resetPID();

        Serial.println(
            "AUTO CONTROL: ENABLED"
        );
    }
}

BLYNK_WRITE(VPIN_SETPOINT)
{
    setpoint = param.asFloat();

    setpoint = constrain(
        setpoint,
        0.0f,
        100.0f
    );

    Serial.printf(
        "New setpoint: %.1f%%\n",
        setpoint
    );
}

BLYNK_CONNECTED()
{
    autoEnabled = false;

    stopPumpAndClearSoak();
    resetPID();

    Blynk.virtualWrite(
        VPIN_PUMP,
        0
    );

    Blynk.syncVirtual(
        VPIN_SETPOINT
    );

    Serial.println(
        "Connected to Blynk"
    );
}


void firebaseAuthCallback(AsyncResult &result)
{
    if (!result.isResult())
    {
        return;
    }

    if (result.isError())
    {
        Serial.printf(
            "Firebase error: %s\n",
            result.error().message().c_str()
        );
    }

    if (result.isEvent())
    {
        Serial.printf(
            "Firebase event: %s\n",
            result.eventLog().message().c_str()
        );
    }
}



void initializeFirebase()
{
    firebaseSSL.setInsecure();

    initializeApp(
        firebaseClient,
        firebaseApp,
        getAuth(firebaseAuth),
        firebaseAuthCallback,
        "firebaseAuth"
    );

    firebaseApp.getApp<RealtimeDatabase>(Database);

    Database.url(FIREBASE_DATABASE_URL);

    Serial.println("Firebase initialization started");
}



void setup()
{
    Serial.begin(115200);

    delay(1000);

    Serial.println();

    analogReadResolution(12);

    analogSetPinAttenuation(
        SENSOR_ADC_PIN,
        ADC_11db
    );

    pinMode(
        SENSOR_ADC_PIN,
        INPUT
    );

    setupPWM();

    stopPumpAndClearSoak();

    autoEnabled = false;

    resetPID();

    Serial.println(
        "Fuzzy PID initialized"
    );

    Serial.println(
        "Connecting to Blynk"
    );

    Blynk.begin(
    BLYNK_AUTH_TOKEN,
    ssid,
    pass
);

initializeFirebase();

timer.setInterval(
    CONTROL_INTERVAL_MS,
    processFuzzyPID
);

Serial.println(
    "Ready"
);
}

void loop()
{
    Blynk.run();

    firebaseApp.loop();

    timer.run();

    servicePumpSafety();
}