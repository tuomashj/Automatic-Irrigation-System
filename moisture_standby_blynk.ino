#define BLYNK_TEMPLATE_ID "TMPL4wdLF0fsb"
#define BLYNK_TEMPLATE_NAME "Automatic Irrigation System"
#define BLYNK_AUTH_TOKEN "Q_d8hCrMu82WjrPBlMuQmiFXJ5PpQvVP"
#define BLYNK_PRINT SerialUSB

#include <Arduino.h>
#include <RTCZero.h>
#include <SPI.h>
#include <WiFiNINA.h>
#include <BlynkSimpleWiFiNINA.h>

char ssid[] = "DNA-WLAN-AD697A";
char pass[] = "SalamaSalami777";

const uint8_t mSens = A0, pump = 2, START_PIN = 8, STOP_PIN = 9;
const uint8_t WINDOW_SIZE = 10;

RTCZero rtc;
volatile uint8_t rtcTrig = 0;
volatile uint8_t startStop = 0;
volatile uint8_t newStart = 0;

int samples[WINDOW_SIZE];
uint8_t sampleIndex = 0;
int readingAvg = 0;
int boot = 1;

void updateAverage() {
  samples[sampleIndex] = analogRead(mSens);
  sampleIndex = (sampleIndex + 1) % WINDOW_SIZE;
  long sum = 0;
  for (uint8_t i = 0; i < WINDOW_SIZE; i++) sum += samples[i];
  readingAvg = sum / WINDOW_SIZE;
}

void blynkWait(unsigned long ms) {
  unsigned long t = millis();
  while (millis() - t < ms) {
    if (Blynk.connected()) Blynk.run();
    delay(10);
  }
}

void connectBlynk() {
  WiFi.setTimeout(15000);
  if (WiFi.status() != WL_CONNECTED && WiFi.begin(ssid, pass) != WL_CONNECTED) return;  // work offline
  WiFi.noLowPowerMode();                                                                // full power while awake
  bool ok = Blynk.connect(15000);
  SerialUSB.print("Blynk connect=");
  SerialUSB.println(ok);
}

void runCycle() {
  connectBlynk();
  if (Blynk.connected()) {
    if (newStart) {
      Blynk.virtualWrite(V2, 0);  // discard an old Stop press
      newStart = 0;
    } else {
      Blynk.syncVirtual(V2);  // fetch a press made during sleep
    }
    blynkWait(1000);
  }
  for (uint8_t i = 0; i < WINDOW_SIZE; i++) {  // fresh samples
    updateAverage();
    delay(100);
  }

  unsigned long lastSend = 0;
  while (startStop && readingAvg > 420) {
    digitalWrite(pump, HIGH);
    if (!startStop) break;  // stop pressed just now
    if (millis() - lastSend >= 1000) {
      lastSend = millis();
      if (Blynk.connected()) Blynk.virtualWrite(V0, readingAvg);
    }
    blynkWait(100);
    updateAverage();
  }
  digitalWrite(pump, LOW);
  SerialUSB.println(readingAvg);

  if (Blynk.connected()) {
    Blynk.virtualWrite(V0, readingAvg);  // final value
    blynkWait(500);
    Blynk.disconnect();
  }
  WiFi.lowPowerMode();
}

void setAlarm15Min() {
  if (!startStop) return;             // never arm while stopped
  const uint32_t BASE = 946684800UL;  // 1 Jan 2000
  rtc.disableAlarm();
  rtc.setEpoch(BASE);
  rtc.setAlarmEpoch(BASE + 900);  // 15 min later
  rtc.enableAlarm(rtc.MATCH_YYMMDDHHMMSS);
}

void rtcISR() {
  if (startStop) rtcTrig = 1;
}

void startISR() {
  if (!startStop) {
    startStop = 1;
    newStart = 1;
    rtcTrig = 1;  // read immediately on start
  }
}

void stopISR() {
  digitalWrite(pump, LOW);
  startStop = 0;
  rtcTrig = 0;
  rtc.disableAlarm();
}

BLYNK_WRITE(V2) {
  if (param.asInt()) {
    stopISR();                  // same as the physical button
    Blynk.virtualWrite(V2, 0);  // release the app button
  }
}

static void standbyInit() {
  GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(5) | GCLK_GENCTRL_SRC_OSCULP32K | GCLK_GENCTRL_GENEN | GCLK_GENCTRL_RUNSTDBY;
  while (GCLK->STATUS.bit.SYNCBUSY)
    ;
  EIC->CTRL.bit.ENABLE = 0;
  while (EIC->STATUS.bit.SYNCBUSY)
    ;
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_EIC;
  while (GCLK->CLKCTRL.bit.CLKEN)
    ;
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_EIC | GCLK_CLKCTRL_GEN(5) | GCLK_CLKCTRL_CLKEN;
  while (GCLK->STATUS.bit.SYNCBUSY)
    ;
  EIC->WAKEUP.reg |= (1u << g_APinDescription[START_PIN].ulExtInt) | (1u << g_APinDescription[STOP_PIN].ulExtInt);
  EIC->CTRL.bit.ENABLE = 1;
  while (EIC->STATUS.bit.SYNCBUSY)
    ;
  SYSCTRL->VREG.bit.RUNSTDBY = 0;
}

static void enterStandby() {
  SerialUSB.flush();
  USBDevice.detach();  // disconnect cleanly before sleeping

  __disable_irq();
  if (!rtcTrig) {
    SysTick->CTRL &= ~SysTick_CTRL_TICKINT_Msk;
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
    __DSB();
    __WFI();
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
    SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk;
  }
  __enable_irq();

  USBDevice.attach();  // reconnect after waking
  delay(2000);         // give the PC time to find the port
}

void setup() {
  pinMode(pump, OUTPUT);
  digitalWrite(pump, LOW);
  pinMode(mSens, INPUT);
  SerialUSB.begin(115200);
  Blynk.config(BLYNK_AUTH_TOKEN);

  rtc.begin();
  rtc.attachInterrupt(rtcISR);

  pinMode(START_PIN, INPUT_PULLUP);
  pinMode(STOP_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(START_PIN), startISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(STOP_PIN), stopISR, FALLING);
  standbyInit();
}

void loop() {
  if (!boot && !rtcTrig) {
    enterStandby();
    return;
  }

  boot = 0;
  rtcTrig = 0;
  runCycle();
  setAlarm15Min();
}
