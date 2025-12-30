#include <ArduinoBLE.h>
#include <PDM.h>
#include <RunningAverage.h>

volatile static int bDisconnected = 0;

typedef struct keyboard_report_t {
    uint8_t report_id;
    uint8_t modifiers;
    uint8_t reserved;
    uint8_t key_codes[6];
} keyboard_report_t;

keyboard_report_t kbd_report;

uint8_t report_descriptor[] = {
    0x05, 0x01,                    // USAGE_PAGE (Generic Desktop)
    0x09, 0x06,                    // USAGE (Keyboard)
    0xa1, 0x01,                    // COLLECTION (Application)
    0x85, 0x01,                    //   REPORT_ID (1)
    0x05, 0x07,                    //   USAGE_PAGE (Keyboard)
    0x19, 0x01,                    //   USAGE_MINIMUM
    0x29, 0x7f,                    //   USAGE_MAXIMUM
    0x15, 0x00,                    //   LOGICAL_MINIMUM (0)
    0x25, 0x01,                    //   LOGICAL_MAXIMUM (1)
    0x75, 0x01,                    //   REPORT_SIZE (1)
    0x95, 0x08,                    //   REPORT_COUNT (8)
    0x81, 0x02,                    //   INPUT (Data,Var,Abs)
    0x95, 0x01,                    //   REPORT_COUNT (1)
    0x75, 0x08,                    //   REPORT_SIZE (8)
    0x81, 0x01,                    //   INPUT (Cnst,Ary,Abs)
    0x95, 0x05,                    //   REPORT_COUNT (5)
    0x75, 0x01,                    //   REPORT_SIZE (1)
    0x05, 0x08,                    //   USAGE_PAGE (LEDs)
    0x19, 0x01,                    //   USAGE_MINIMUM (Num Lock)
    0x29, 0x05,                    //   USAGE_MAXIMUM (Kana)
    0x91, 0x02,                    //   OUTPUT (Data,Var,Abs)
    0x95, 0x01,                    //   REPORT_COUNT (1)
    0x75, 0x03,                    //   REPORT_SIZE (3)
    0x91, 0x01,                    //   OUTPUT (Cnst,Ary,Abs)
    0x95, 0x06,                    //   REPORT_COUNT (6)
    0x75, 0x08,                    //   REPORT_SIZE (8)
    0x15, 0x00,                    //   LOGICAL_MINIMUM (0)
    0x25, 0x65,                    //   LOGICAL_MAXIMUM (101)
    0x05, 0x07,                    //   USAGE_PAGE (Keyboard)
    0x19, 0x00,                    //   USAGE_MINIMUM (Reserved (no event indicated))
    0x29, 0x65,                    //   USAGE_MAXIMUM (Keyboard Application)
    0x81, 0x00,                    //   INPUT (Data,Ary,Abs)
    0xc0                           // END_COLLECTION
};

uint8_t pnpID[] = {0x02, 0x8a, 0x24, 0x66, 0x82,0x34,0x36};

BLEService hidService("00001812-0000-1000-8000-00805f9b34fb"); // BLE HID Service
BLEService deviceService("0000180a-0000-1000-8000-00805f9b34fb"); // BLE device information

BLEService battService("0000180f-0000-1000-8000-00805f9b34fb"); // BLE HID Battery Service

// BLE Device Information characteristic
BLECharacteristic pnpCharacteristic("00002a50-0000-1000-8000-00805f9b34fb", BLERead, sizeof(pnpID), true);

// BLE HID battery level characteristic
BLEByteCharacteristic hidBatteryLevelCharacteristic("00002a19-0000-1000-8000-00805f9b34fb", BLERead);

// BLE HID protocol mode characteristic
BLEByteCharacteristic hidProtocolModeCharacteristic("00002a4e-0000-1000-8000-00805f9b34fb", BLERead | BLEWriteWithoutResponse);

// BLE HID control point characteristic
BLEByteCharacteristic hidControlPointCharacteristic("00002a4c-0000-1000-8000-00805f9b34fb", BLEWriteWithoutResponse);

// BLE HID Report characteristic
BLECharacteristic hidReportCharacteristic((const char *)"00002a4d-0000-1000-8000-00805f9b34fb", BLERead | BLENotify, sizeof(kbd_report), true);

// BLE HID Report Map characteristic
BLECharacteristic hidReportMapCharacteristic((const char *)"00002a4b-0000-1000-8000-00805f9b34fb", BLERead, sizeof(report_descriptor), true);


// default number of output channels
static const char channels = 1;

// default PCM output frequency
static const int frequency = 16000;

short sampleBuffer[512];
volatile int samplesRead;

/**
 * Callback function to process the data from the PDM microphone.
 * NOTE: This callback is executed as part of an ISR.
 * Therefore using `Serial` to print messages inside this function isn't supported.
 * */
void onPDMdata()
{
  // Query the number of bytes available
  int bytesAvailable = PDM.available();

  // Read into the sample buffer
  PDM.read(sampleBuffer, bytesAvailable);
  samplesRead = bytesAvailable / 2;
}

void SendKeyReport(unsigned char ucKey)
{
  kbd_report.report_id = 1;
  if (ucKey != 0)
     ucKey -= 93; // HID A = 4 DEBUG
  kbd_report.key_codes[0] = ucKey;
  hidReportCharacteristic.writeValue((uint8_t *)&kbd_report, sizeof(kbd_report));  
} /* SendKeyReport() */

void blePeripheralConnectHandler(BLEDevice central) {
  // central connected event handler
  Serial.print("Connected event, central: ");
  Serial.println(central.address());
}

void blePeripheralDisconnectHandler(BLEDevice central) {
  // central disconnected event handler
  Serial.print("Disconnected event, central: ");
  Serial.println(central.address());
  bDisconnected = 1;
}

void setup() {
  Serial.begin(9600);
  while (!Serial);

  PDM.onReceive(onPDMdata);

  if (!PDM.begin(channels, frequency)) {
    Serial.println("Failed to start PDM!");
    while(1);
  }

  // initialize the BLE hardware
  BLE.begin();

  BLE.setDeviceName("Nano_Remote");
  BLE.setAppearance(961); // BLE_APPEARANCE_HID_KEYBOARD
  BLE.setAdvertisedService(hidService);
  BLE.setConnectable(true);
  BLE.setEventHandler(BLEConnected, blePeripheralConnectHandler);
  BLE.setEventHandler(BLEDisconnected, blePeripheralDisconnectHandler);

  // add the characteristics to the services
  hidService.addCharacteristic(hidReportCharacteristic);
  hidService.addCharacteristic(hidReportMapCharacteristic);
  hidService.addCharacteristic(hidProtocolModeCharacteristic);
  hidService.addCharacteristic(hidControlPointCharacteristic);
  battService.addCharacteristic(hidBatteryLevelCharacteristic);
  deviceService.addCharacteristic(pnpCharacteristic);
  
  hidReportMapCharacteristic.writeValue((uint8_t *)report_descriptor, sizeof(report_descriptor));
  hidBatteryLevelCharacteristic.writeValue((uint8_t)100); // set to 100%
  hidProtocolModeCharacteristic.writeValue((uint8_t)1); // set to default value
  pnpCharacteristic.writeValue(pnpID, sizeof(pnpID));
  memset(&kbd_report, 0, sizeof(kbd_report));
  Serial.println("Writing empty key report");
  SendKeyReport(0);
  // Add the services we need
  BLE.addService(hidService);
  BLE.addService(battService);
  BLE.addService(deviceService);
  
}

float calculateRMS(short *buffer, int size) {
  long sum_sq = 0;
  for (int i=0; i < size; i++) {
    sum_sq += (long)buffer[i] * buffer[i];
  }
  float mean_sq = sum_sq / (float)size;
  float rms = sqrt(mean_sq);
  return rms;
}

RunningAverage rms(128);
const float MIC_SENSITIVITY_FBFS = -26.0;
const float DB_REFERENCE_VALUE = 1641.0;
const float P_REF = 0.00002;

void loop() {
  // if (samplesRead) {
  //   // Note: seems to get exactly 256 samples (512 bytes) per iteration

  //   float rms_val = calculateRMS(sampleBuffer, samplesRead);
  //   float pressure_pa = (rms_val / DB_REFERENCE_VALUE) * 1.0;
  //   float spl_dB = 20.0 * log10(pressure_pa / P_REF);
  //   Serial.println(spl_dB);


  //   samplesRead = 0;
  // }

  Serial.println("BLE advertising started");
  BLE.advertise();
  BLEDevice central = BLE.central();
  if (central)
  {
    Serial.print("Connected to central: ");
    Serial.println(central.address());
    int i=0;
    while (central.connected())
    {
      Serial.print("loop ");
      Serial.println(i++);
      
      // TODO: send a vol down if key press
      if (Serial.available())
      {
        char key = Serial.read();

        // VOL_DOWN is either 0xAE or 0x25 depending who you ask?
        //SendKeyReport(0xAE);
        SendKeyReport(key);
      }

      if (bDisconnected)
      {
        bDisconnected = 0;
        Serial.println("Starting over...");
        return;
      }
    }
  }
}