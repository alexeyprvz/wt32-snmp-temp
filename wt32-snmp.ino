const char HOSTNAME[] = "PoESP32-Unit"; // Set hostname

// Ethernet configuration
IPAddress ip(192, 168, 31, 140);
IPAddress gateway(192, 168, 31, 1);
IPAddress subnet(255, 255, 255, 0);


const char SNMP_READCOMMUNITY_VALUE_7[] = "public"; 

const IPAddress AUTHORIZED_HOSTS[] = {
  IPAddress(192, 168, 31, 240) 
};

/* Valid OIDs (Must query one OID per request):
### Uptime
1.3.6.1.2.1.1.3.0
### Hostname
1.3.6.1.4.1.119.2.1.3.0
### Temperature (.1 degrees C)
1.3.6.1.4.1.119.5.1.2.1.5.1
### Temperature (degrees F)
1.3.6.1.4.1.119.5.1.2.1.5.2
### Humidity (%)
1.3.6.1.4.1.119.5.1.2.1.6.1
*/

#include <ETH.h>
#include <AsyncUDP.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME680.h>
#include <arduino-timer.h>

// WT32-ETH01 (LAN8720) configuration
#define ETH_ADDR        1
#define ETH_POWER_PIN   16
#define ETH_TYPE        ETH_PHY_LAN8720
#define ETH_PHY_MDC     23
#define ETH_PHY_MDIO    18
#define ETH_CLK_MODE    ETH_CLOCK_GPIO0_IN

// Custom I2C Pins for WT32-ETH01
#define I2C_SDA         4
#define I2C_SCL         14

////////---------------------------------------        Create runtime objects        ---------------------------------------////////

// Calculate the length of the user-specifed hostname string.
static const uint8_t HOSTNAME_LEN = sizeof(HOSTNAME)-1;

// Calculate the number of authorized hosts.
const unsigned int AUTHORIZED_HOSTS_QTY = sizeof(AUTHORIZED_HOSTS)/sizeof(IPAddress);

// Asynchronous UDP object
AsyncUDP udp;

// Byte strings for managing SNMP packet data:
static const uint8_t SNMP_ASN1_0[1] = {0x30};
static const uint8_t SNMP_VER1_2[3] = {0x02,0x01,0x00};
static const uint8_t SNMP_VER2_2[3] = {0x02,0x01,0x01};
static const uint8_t SNMP_READCOMMUNITY_5[1] = {0x04};
static const uint8_t SNMP_READCOMMUNITY_LEN_6[1] = {sizeof(SNMP_READCOMMUNITY_VALUE_7)-1};
static const uint8_t SNMP_GETREQUEST_7_LEN[1] = {0xa0};

uint8_t SNMP_GETREQUEST_DATA0[7] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00}; 
uint8_t SNMP_GETREQUEST_DATA1[2] = {0xa2,0x00}; 
uint8_t SNMP_GETREQUEST_DATA2a[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}; 
uint8_t SNMP_GETREQUEST_DATA2b[6] = {0x00,0x00,0x00,0x00,0x00,0x00}; 
uint8_t SNMP_GETREQUEST_DATA3[6] = {0x00,0x00,0x00,0x00,0x00,0x00}; 

static const uint8_t SNMP_GETUPTIME[10] = {0x2b,0x06,0x01,0x02,0x01,0x01,0x03,0x00,0x05,0x00};
static const uint8_t SNMP_GETHOST[12] = {0x2b,0x06,0x01,0x04,0x01,0x77,0x02,0x01,0x03,0x00,0x05,0x00};
static const uint8_t SNMP_GETTEMPC[14] = {0x2b,0x06,0x01,0x04,0x01,0x77,0x05,0x01,0x02,0x01,0x05,0x01,0x05,0x00};
static const uint8_t SNMP_GETTEMPF[14] = {0x2b,0x06,0x01,0x04,0x01,0x77,0x05,0x01,0x02,0x01,0x05,0x02,0x05,0x00};
static const uint8_t SNMP_GETHUMIDITY[14] = {0x2b,0x06,0x01,0x04,0x01,0x77,0x05,0x01,0x02,0x01,0x06,0x01,0x05,0x00};

// Blocking flag to avoid packet processing contention in case we're flooded with requests
volatile bool blocking = false;

// Sampling result flag to indicate a problem with the sensor
volatile bool sampleError = false;

// I2C BME680 sensor object
Adafruit_BME680 bme;

// Periodic temp & humidity sampling timer
auto timer = timer_create_default();

// Flag: signals main loop to take a reading
volatile bool needMeasurement = false;

// Holds current sample values
volatile uint8_t pHumidity = 0;
volatile int16_t fTemp = 0;
volatile int16_t cTemp = 0;

////////---------------------------------------     End create runtime objects     ---------------------------------------////////

////////---------------------------------------        Function declarations         ---------------------------------------////////

bool sample(void *);
int ctof(float x);
bool authRequest(IPAddress callerIP);
int parseRequest(uint8_t *payload, size_t length);
void sendGetResponse(int request, IPAddress caller, uint16_t port);

////////---------------------------------------     End function declarations      ---------------------------------------////////

bool sample(void *)
{
    needMeasurement = true; 
    return true; // Leave timer enabled.
}

// Celcius to Farenheit conversion function
int ctof(float x)
{
  return (int)roundf(1.8f * x + 32.0f);
}

// Verify caller is authorized
bool authRequest(IPAddress callerIP)
{
  for(int i=0;i<AUTHORIZED_HOSTS_QTY;i++)
  {
    if (callerIP == AUTHORIZED_HOSTS[i])
    {
      return true;
    }
  }
  return false;
}

// Parse and validate GetRequest
// Returns -1 for invalid/unsupported, 0 for uptime, 1 for hostname, 2 for .1 degrees C, 3 for degrees F, 4 for humidity
int parseRequest(uint8_t *payload, size_t length)
{
  if (!payload) return -1; // Null request
  if(blocking == false)
  {
    blocking = true;
    if(memcmp(SNMP_ASN1_0,payload,sizeof(SNMP_ASN1_0)) == 0)
    {
      if(memcmp(SNMP_VER1_2,payload+2,sizeof(SNMP_VER1_2)) == 0 || memcmp(SNMP_VER2_2,payload+2,sizeof(SNMP_VER2_2)) == 0)
      {
        if(memcmp(SNMP_READCOMMUNITY_5,payload+5,sizeof(SNMP_READCOMMUNITY_5)) == 0)
        {
          if(memcmp(SNMP_READCOMMUNITY_LEN_6,payload+6,sizeof(SNMP_READCOMMUNITY_LEN_6)) == 0)
          {
            if(memcmp(SNMP_READCOMMUNITY_VALUE_7,payload+7,sizeof(SNMP_READCOMMUNITY_VALUE_7)-1) == 0)
            {
              if(memcmp(SNMP_GETREQUEST_7_LEN,payload+6+sizeof(SNMP_READCOMMUNITY_VALUE_7),sizeof(SNMP_GETREQUEST_7_LEN)) == 0)
              {
                
                // Copy portions of the caller's request info into buffers for us to then send back in the response.
                memcpy(SNMP_GETREQUEST_DATA0,payload,7);
                uint8_t RIDLength = payload[9+sizeof(SNMP_READCOMMUNITY_VALUE_7)]; // Retrieve the Request ID value length
                if (RIDLength > 6) return -1; // Prevent overflow of SNMP_GETREQUEST_DATA2a[8] (RIDLength+2 must be <= 8)
                if (9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength+2+6+6 > length) return -1; // Prevent out-of-bounds memory read
                memcpy(SNMP_GETREQUEST_DATA2a,payload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1,RIDLength+2); // Get the Request ID info
                memcpy(SNMP_GETREQUEST_DATA2b,payload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength+2,6); // Get the Error info
                memcpy(SNMP_GETREQUEST_DATA3,payload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength+2+6,6); // Get Varbind and Object info

                // We finished processing a valid uptime request packet.  Return 0 to the caller.
                if(memcmp(SNMP_GETUPTIME,payload+length-sizeof(SNMP_GETUPTIME),sizeof(SNMP_GETUPTIME)) == 0)
                {
                  return 0;
                }
                // We finished processing a valid hostname request packet.  Return 1 to the caller.
                if(memcmp(SNMP_GETHOST,payload+length-sizeof(SNMP_GETHOST),sizeof(SNMP_GETHOST)) == 0)
                {
                  return 1;
                }
                // We finished processing a valid .1 degrees C request packet.  Return 2 to the caller.
                if(memcmp(SNMP_GETTEMPC,payload+length-sizeof(SNMP_GETTEMPC),sizeof(SNMP_GETTEMPC)) == 0)
                {
                  return 2;
                }
                // We finished processing a valid degrees F request packet.  Return 3 to the caller.
                if(memcmp(SNMP_GETTEMPF,payload+length-sizeof(SNMP_GETTEMPF),sizeof(SNMP_GETTEMPF)) == 0)
                {
                  return 3;
                }
                // We finished processing a valid % relative humidity request packet.  Return 4 to the caller.
                if(memcmp(SNMP_GETHUMIDITY,payload+length-sizeof(SNMP_GETHUMIDITY),sizeof(SNMP_GETHUMIDITY)) == 0)
                {
                  return 4;
                }
                return -1; // Unsupported/unknown request
              }
              return -1; // Unsupported/unknown request
            }
            return -1; // Unsupported/unknown request
          }
          return -1; // Unsupported/unknown request
        }
        return -1; // Unsupported/unknown request
      }
      return -1; // Unsupported/unknown request
    }
    return -1; // Unsupported/unknown request
  }
  return -1; // Currently blocked processing a request.  We'll ignore this one, release the blocking flag, and wait for a subsequent request to come in.
}

// Build and send response to valid getRequest
void sendGetResponse(int request, IPAddress caller, uint16_t port)
{
  // For sensor data requests, validate sample values before responding
  if(request > 1)
  {
    if(sampleError || pHumidity == 0 || pHumidity > 100 || fTemp < -40 || fTemp >= 141 || cTemp < -400 || cTemp >= 601)
    {
      SNMP_GETREQUEST_DATA2b[2] = 0x05; // Add error to getResponse message
    }
  }
  uint8_t RIDLength = SNMP_GETREQUEST_DATA2a[1];
  switch(request)
  {
    case 0 : // Return uptime
    {
      uint8_t dataType[2] = {0x43,0x04}; // Timetick, uint32
      int64_t microval = esp_timer_get_time()/10000; // Convert micros to 1/100ths of a second
      uint32_t val = static_cast<uint32_t>(microval & 0x0FFFFFFFF); // Uptime
      uint8_t value[4];
      value[0] = (val >> 24) & 0xFF;
      value[1] = (val >> 16) & 0xFF;
      value[2] = (val >> 8) & 0xFF;
      value[3] = val & 0xFF;
      uint8_t PDULen = 24 + RIDLength + 4; // getResponse PDU length plus 4 byte value
      SNMP_GETREQUEST_DATA1[1] = PDULen;
      SNMP_GETREQUEST_DATA3[1] = SNMP_GETREQUEST_DATA3[1] + 4; // Add four bytes to the varbind list to accommodate the 32 bit value being returned
      SNMP_GETREQUEST_DATA3[3] = SNMP_GETREQUEST_DATA3[3] + 4; // Add four bytes to the varbind item to accommodate the 32 bit value being returned
      uint8_t packetLen = (PDULen + 7 + sizeof(SNMP_READCOMMUNITY_VALUE_7) - 1); // -1 to remove the null SNMP_READCOMMUNITY_VALUE_7 terminator
      SNMP_GETREQUEST_DATA0[1] = packetLen;
      int responseBytes = (packetLen + 2); // +2 to add back the header bytes
      uint8_t responsePayload[responseBytes];
      memcpy(responsePayload,SNMP_GETREQUEST_DATA0,7);
      memcpy(responsePayload+7,SNMP_READCOMMUNITY_VALUE_7,sizeof(SNMP_READCOMMUNITY_VALUE_7)-1);
      memcpy(responsePayload+7+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1,SNMP_GETREQUEST_DATA1,2);
      memcpy(responsePayload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1,SNMP_GETREQUEST_DATA2a,RIDLength+2); // Get the Request ID info
      memcpy(responsePayload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength+2,SNMP_GETREQUEST_DATA2b,6); // Get the Error info
      memcpy(responsePayload+17+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,SNMP_GETREQUEST_DATA3,6);
      memcpy(responsePayload+23+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,SNMP_GETUPTIME,8);
      memcpy(responsePayload+31+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,dataType,2);
      memcpy(responsePayload+33+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,value,4);
      udp.writeTo(responsePayload,responseBytes,caller,port);
      break;
    }
    case 1 : // Return hostname
    {
      uint8_t dataType[2] = {0x04,HOSTNAME_LEN}; // String, length of HOSTNAME
      uint8_t PDULen = 26 + RIDLength + HOSTNAME_LEN; // getResponse PDU length plus length of Request ID plus HOSTNAME
      SNMP_GETREQUEST_DATA1[1] = PDULen;
      SNMP_GETREQUEST_DATA3[1] = SNMP_GETREQUEST_DATA3[1] + HOSTNAME_LEN; // Add bytes to the varbind list to accommodate the hostname value being returned
      SNMP_GETREQUEST_DATA3[3] = SNMP_GETREQUEST_DATA3[3] + HOSTNAME_LEN; // Add bytes to the varbind item to accommodate the hostname value being returned
      uint8_t packetLen = (PDULen + 7 + sizeof(SNMP_READCOMMUNITY_VALUE_7) - 1); // -1 to remove the null SNMP_READCOMMUNITY_VALUE_7 terminator
      SNMP_GETREQUEST_DATA0[1] = packetLen;
      int responseBytes = (packetLen + 2); // +2 to add back the header bytes
      uint8_t responsePayload[responseBytes];
      memcpy(responsePayload,SNMP_GETREQUEST_DATA0,7);
      memcpy(responsePayload+7,SNMP_READCOMMUNITY_VALUE_7,sizeof(SNMP_READCOMMUNITY_VALUE_7)-1);
      memcpy(responsePayload+7+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1,SNMP_GETREQUEST_DATA1,2);
      memcpy(responsePayload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1,SNMP_GETREQUEST_DATA2a,RIDLength+2); // Get the Request ID info
      memcpy(responsePayload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength+2,SNMP_GETREQUEST_DATA2b,6); // Get the Error info
      memcpy(responsePayload+17+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,SNMP_GETREQUEST_DATA3,6);
      memcpy(responsePayload+23+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,SNMP_GETHOST,10);
      memcpy(responsePayload+33+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,dataType,2);
      memcpy(responsePayload+35+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,HOSTNAME,HOSTNAME_LEN);
      udp.writeTo(responsePayload,responseBytes,caller,port);
      break;
    }
    case 2 : // Return .1 degrees C
    {
      uint8_t dataType[2] = {0x02,0x02}; // Integer, 2 bytes
      uint8_t value[2];
      value[0] = (cTemp >> 8) & 0xFF;
      value[1] = cTemp & 0xFF;
      uint8_t PDULen = 28 + RIDLength + 2; // getResponse PDU length plus two bytes
      SNMP_GETREQUEST_DATA1[1] = PDULen;
      SNMP_GETREQUEST_DATA3[1] = SNMP_GETREQUEST_DATA3[1] + 2; // Add 2 bytes to the varbind list to accommodate the .1 degrees C value being returned
      SNMP_GETREQUEST_DATA3[3] = SNMP_GETREQUEST_DATA3[3] + 2; // Add 2 bytes to the varbind item to accommodate the .1 degrees C value being returned
      uint8_t packetLen = (PDULen + 7 + sizeof(SNMP_READCOMMUNITY_VALUE_7) - 1); // -1 to remove the null SNMP_READCOMMUNITY_VALUE_7 terminator
      SNMP_GETREQUEST_DATA0[1] = packetLen;
      int responseBytes = (packetLen + 2); // +2 to add back the header bytes
      uint8_t responsePayload[responseBytes];
      memcpy(responsePayload,SNMP_GETREQUEST_DATA0,7);
      memcpy(responsePayload+7,SNMP_READCOMMUNITY_VALUE_7,sizeof(SNMP_READCOMMUNITY_VALUE_7)-1);
      memcpy(responsePayload+7+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1,SNMP_GETREQUEST_DATA1,2);
      memcpy(responsePayload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1,SNMP_GETREQUEST_DATA2a,RIDLength+2); // Get the Request ID info
      memcpy(responsePayload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength+2,SNMP_GETREQUEST_DATA2b,6); // Get the Error info
      memcpy(responsePayload+17+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,SNMP_GETREQUEST_DATA3,6);
      memcpy(responsePayload+23+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,SNMP_GETTEMPC,12);
      memcpy(responsePayload+35+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,dataType,2);
      memcpy(responsePayload+37+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,value,2);
      udp.writeTo(responsePayload,responseBytes,caller,port);
      break;
    }
    case 3 : // Return degrees F
    {
      uint8_t dataType[2] = {0x02,0x02}; // Integer, 2 bytes *
      uint8_t value[2];
      value[0] = (fTemp >> 8) & 0xFF;
      value[1] = fTemp & 0xFF;
      uint8_t PDULen = 28 + RIDLength + 2; // getResponse PDU length plus one byte
      SNMP_GETREQUEST_DATA1[1] = PDULen;
      SNMP_GETREQUEST_DATA3[1] = SNMP_GETREQUEST_DATA3[1] + 2; // Add 2 bytes to the varbind list to accommodate the degrees F value being returned
      SNMP_GETREQUEST_DATA3[3] = SNMP_GETREQUEST_DATA3[3] + 2; // Add 2 bytes to the varbind item to accommodate the degrees F value being returned
      uint8_t packetLen = (PDULen + 7 + sizeof(SNMP_READCOMMUNITY_VALUE_7) - 1); // -1 to remove the null SNMP_READCOMMUNITY_VALUE_7 terminator
      SNMP_GETREQUEST_DATA0[1] = packetLen;
      int responseBytes = (packetLen + 2); // +2 to add back the header bytes
      uint8_t responsePayload[responseBytes];
      memcpy(responsePayload,SNMP_GETREQUEST_DATA0,7);
      memcpy(responsePayload+7,SNMP_READCOMMUNITY_VALUE_7,sizeof(SNMP_READCOMMUNITY_VALUE_7)-1);
      memcpy(responsePayload+7+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1,SNMP_GETREQUEST_DATA1,2);
      memcpy(responsePayload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1,SNMP_GETREQUEST_DATA2a,RIDLength+2); // Get the Request ID info
      memcpy(responsePayload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength+2,SNMP_GETREQUEST_DATA2b,6); // Get the Error info
      memcpy(responsePayload+17+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,SNMP_GETREQUEST_DATA3,6);
      memcpy(responsePayload+23+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,SNMP_GETTEMPF,12);
      memcpy(responsePayload+35+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,dataType,2);
      memcpy(responsePayload+37+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,value,2);
      udp.writeTo(responsePayload,responseBytes,caller,port);
      break;
    }
    case 4 : // Return humidity
    {
      uint8_t dataType[2] = {0x02,0x01}; // Integer, 1 byte
      uint8_t PDULen = 28 + RIDLength + 1; // getResponse PDU length plus one byte
      SNMP_GETREQUEST_DATA1[1] = PDULen;
      SNMP_GETREQUEST_DATA3[1] = SNMP_GETREQUEST_DATA3[1] + 1; // Add byte to the varbind list to accommodate the RH% value being returned
      SNMP_GETREQUEST_DATA3[3] = SNMP_GETREQUEST_DATA3[3] + 1; // Add byte to the varbind item to accommodate the RH% value being returned
      uint8_t packetLen = (PDULen + 7 + sizeof(SNMP_READCOMMUNITY_VALUE_7) - 1); // -1 to remove the null SNMP_READCOMMUNITY_VALUE_7 terminator
      SNMP_GETREQUEST_DATA0[1] = packetLen;
      int responseBytes = (packetLen + 2); // +2 to add back the header bytes
      uint8_t responsePayload[responseBytes];
      memcpy(responsePayload,SNMP_GETREQUEST_DATA0,7);
      memcpy(responsePayload+7,SNMP_READCOMMUNITY_VALUE_7,sizeof(SNMP_READCOMMUNITY_VALUE_7)-1);
      memcpy(responsePayload+7+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1,SNMP_GETREQUEST_DATA1,2);
      memcpy(responsePayload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1,SNMP_GETREQUEST_DATA2a,RIDLength+2); // Get the Request ID info
      memcpy(responsePayload+9+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength+2,SNMP_GETREQUEST_DATA2b,6); // Get the Error info
      memcpy(responsePayload+17+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,SNMP_GETREQUEST_DATA3,6);
      memcpy(responsePayload+23+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,SNMP_GETHUMIDITY,12);
      memcpy(responsePayload+35+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength,dataType,2);
      responsePayload[37+sizeof(SNMP_READCOMMUNITY_VALUE_7)-1+RIDLength] = pHumidity;
      udp.writeTo(responsePayload,responseBytes,caller,port);
      break;
    }
  }
}

void setup() {
  
  Serial.begin(115200);
  while (!Serial) {
      delay(100);
  }
  
// Initialize the BME680 temp & humidity sensor
  pinMode(I2C_SDA, INPUT_PULLUP); // Включаем внутренние подтягивающие резисторы
  pinMode(I2C_SCL, INPUT_PULLUP);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(10000);
  
  // Явно указываем библиотеке использовать наш I2C (&Wire)
  if (!bme.begin(0x76, &Wire))
  {
      Serial.println("Error connecting to BME680 sensor! Check wiring or change address to 0x77");
      sampleError = true;
  } else {
      bme.setTemperatureOversampling(BME680_OS_8X);
      bme.setHumidityOversampling(BME680_OS_2X);
      bme.setPressureOversampling(BME680_OS_4X);
      bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
      
      // Отключаем прожорливый нагреватель газа для стабильности
      bme.setGasHeater(0, 0); 
  }
  
  // Make an initial sensor reading request 
  timer.in(1000, sample);

  // Initialize Ethernet for WT32-ETH01
  ETH.begin(ETH_TYPE, ETH_ADDR, ETH_PHY_MDC, ETH_PHY_MDIO, ETH_POWER_PIN, ETH_CLK_MODE);
  ETH.config(ip, gateway, subnet);
  
  Serial.println("Waiting for Ethernet link...");
  while(!ETH.linkUp())
    {
      delay(1000);
    }
  Serial.println("Ethernet Connected!");

  // Initialize sampling timer
  timer.every(30000, sample); // Flag a sensor reading every 30 seconds

  // Begin listening for incoming GetRequest on UDP port 161
  if (udp.listen(161)) {
    Serial.print("UDP Listening on IP: ");
    Serial.println(ETH.localIP());
    // If we receive a packet, verify unicast, valid caller IP address and packet length, then parse and respond
    udp.onPacket([](AsyncUDPPacket packet) {
      // Discard broadcast or multicast messages
      if(!packet.isBroadcast() && !packet.isMulticast())
      {
        // Check for IP authentication and message size before processing any data
        if(authRequest(packet.remoteIP()) && packet.length() < (sizeof(SNMP_READCOMMUNITY_VALUE_7) + 43) && packet.length() > (sizeof(SNMP_READCOMMUNITY_VALUE_7) + 33))
        {
          switch (parseRequest(packet.data(),packet.length()))
          {
            case 0 : // Return uptime
            {
              sendGetResponse(0,packet.remoteIP(),packet.remotePort());
              blocking = false;
              break;
            }
            case 1 : // Return hostname
              sendGetResponse(1,packet.remoteIP(),packet.remotePort());
              blocking = false;
            break;
            case 2 : // Return .1 degrees C
              sendGetResponse(2,packet.remoteIP(),packet.remotePort());
              blocking = false;
            break;
            case 3 : // Return degrees F
              sendGetResponse(3,packet.remoteIP(),packet.remotePort());
              blocking = false;
            break;
            case 4 : // Return humidity
              sendGetResponse(4,packet.remoteIP(),packet.remotePort());
              blocking = false;
            break;
            default : // Return error
              blocking = false;
            break;
          }
        }
      }
    });
  }
}

void loop() {
  timer.tick(); // Temp & humidity sampling

  if (needMeasurement)
  {
    if (bme.performReading())
    {
      float aTemperature = bme.temperature;
      float aHumidity = bme.humidity;
      
      fTemp = ctof(aTemperature);                          
      cTemp = (int16_t)roundf(aTemperature * 10.0f);    
      pHumidity = (uint8_t)roundf(aHumidity);

      Serial.print("Temp: ");
      Serial.print(cTemp);
      Serial.print("C, ");
      Serial.print(fTemp);
      Serial.print("F | Humidity: ");
      Serial.println(pHumidity);

      sampleError = false;
    }
    else
    {
      Serial.println("Sensor error: Failed to perform reading");
      sampleError = true;
    }
    needMeasurement = false;
  }
}