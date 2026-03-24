#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <WebSocketsServer.h>

const char* WIFI_SSID = "BSNL 4G";
const char* WIFI_PASSWORD = "6572383012";

WebSocketsServer webSocket = WebSocketsServer(81);
ESP8266WebServer httpServer(80);

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Velocity Telemetry</title>
<style>
body{font-family:Arial;margin:40px;background:#f5f7fa}
.card{background:white;padding:20px;border-radius:10px;max-width:700px}
h2{color:#0066cc}
.velocity{font-size:22px;font-weight:bold}
</style>
</head>
<body>
<div class="card">
<h2>ESP8266 Velocity Stream</h2>
<div id="components">Waiting for data...</div>
<div id="velocity" class="velocity"></div>
</div>

<script>
const comps = document.getElementById("components");
const vel = document.getElementById("velocity");

const ws = new WebSocket("ws://" + location.hostname + ":81");

ws.onmessage = (event)=>{
 const msg = event.data;
 const parts = msg.split("||");
 // remove any Vz field if present and display only X/Y
 const compParts = parts[0].split('|').map(s=>s.trim()).filter(s=>!s.startsWith('Vz'));
 comps.textContent = compParts.join(' | ');
 vel.textContent = parts[1];
}
</script>
</body>
</html>
)rawliteral";

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire);

double vx=0, vy=0;
double axBias=0, ayBias=0;
unsigned long lastTime=0;
unsigned long lastReadTime=0;
uint8_t zuptCount=0;

const unsigned long READ_INTERVAL = 10;
const double ACCEL_THRESHOLD = 0.05;
const double LEAK_FACTOR = 0.995;
const uint16_t BIAS_SAMPLES = 1500;
const unsigned long BIAS_SAMPLE_DELAY_MS = 10;
const uint8_t ZUPT_WINDOW_SAMPLES = 15;

void calibrateBias()
{
 Serial.println("Calibrating accel bias: keep rover still for 15 seconds...");

 double sumX = 0;
 double sumY = 0;

 for(uint16_t i=0; i<BIAS_SAMPLES; i++)
 {
  imu::Vector<3> acc = bno.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL);
  sumX += acc.x();
  sumY += acc.y();
  delay(BIAS_SAMPLE_DELAY_MS);
 }

 axBias = sumX / BIAS_SAMPLES;
 ayBias = sumY / BIAS_SAMPLES;

 Serial.printf("Bias offsets -> X: %.5f Y: %.5f\n", axBias, ayBias);
}

void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length)
{
 if(type == WStype_CONNECTED)
 {
  IPAddress ip = webSocket.remoteIP(num);
  Serial.printf("Client %u connected %d.%d.%d.%d\n",num,ip[0],ip[1],ip[2],ip[3]);
 }
}

void connectWiFi()
{
 WiFi.mode(WIFI_STA);
 WiFi.begin(WIFI_SSID,WIFI_PASSWORD);

 Serial.println("Connecting WiFi");

 while(WiFi.status()!=WL_CONNECTED)
 {
  delay(500);
  Serial.print(".");
 }

 Serial.println();
 Serial.print("IP: ");
 Serial.println(WiFi.localIP());
}

void setup()
{
 Serial.begin(115200);
 delay(100);
 Serial.println("Startup: please keep the rover still — calibration will run shortly...");

 connectWiFi();

 webSocket.begin();
 webSocket.onEvent(onWebSocketEvent);

 httpServer.on("/",[](){
  httpServer.send_P(200,"text/html",INDEX_HTML);
 });

 httpServer.begin();

 Wire.begin(D2,D1);

 if(!bno.begin())
 {
  Serial.println("BNO055 not detected");
  while(1);
 }

 bno.setExtCrystalUse(true);
 calibrateBias();

 unsigned long now = millis();
 lastTime = now;
 lastReadTime = now;
}

void loop()
{
 webSocket.loop();
 httpServer.handleClient();

 unsigned long now = millis();

 if(now - lastReadTime >= READ_INTERVAL)
 {
  lastReadTime = now;

  imu::Vector<3> acc = bno.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL);

  double dt = (now-lastTime)/1000.0;
  lastTime = now;

    double ax = acc.x() - axBias;
    double ay = acc.y() - ayBias;

    double netAccel = sqrt(ax*ax + ay*ay);
    if(netAccel < ACCEL_THRESHOLD)
    {
     if(zuptCount < ZUPT_WINDOW_SAMPLES)
     {
        zuptCount++;
     }
     if(zuptCount >= ZUPT_WINDOW_SAMPLES)
     {
        vx = 0;
        vy = 0;
     }
    }
    else
    {
     zuptCount = 0;
    }
  if(abs(ax)<ACCEL_THRESHOLD) ax=0;
  if(abs(ay)<ACCEL_THRESHOLD) ay=0;

  double dvx = ax*dt;
  double dvy = ay*dt;

  vx += dvx;
  vy += dvy;

  vx *= LEAK_FACTOR;
  vy *= LEAK_FACTOR;

  double velocity = sqrt(vx*vx + vy*vy);
  double instant = sqrt(dvx*dvx + dvy*dvy);

   String msg =
   "Vx:" + String(vx,2) + " | "
   "Vy:" + String(vy,2) +
   " || Velocity: " + String(velocity,2) +
   " m/s | ΔV:" + String(instant,3);

  Serial.println(msg);

  webSocket.broadcastTXT(msg);
 }
}