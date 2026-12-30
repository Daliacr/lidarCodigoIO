#include <Arduino.h>
#include <ESP32Servo.h>
#include <DFRobot_TFmini.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <esp_sleep.h>

// El ESP32 tiene Serial2 por hardware en los pines 16 y 17 
#define RXD2 17 // Conectar al TX (Azul) del TFmini
#define TXD2 16 // Conectar al RX (Verde) del TFmini

#define PIN_SERVO_AZ 18 
#define PIN_SERVO_LA 19

#define INICIO 21
#define PARADA 22

//Definición de los sensores y actuadores
DFRobot_TFmini TFmini;
Servo MOTOR_AZ;
Servo MOTOR_LA;


//-----------------------Credenciales de Wifi -------------------
int status = WL_IDLE_STATUS; 
const char *NAME = "sagemcomDF20";
const char *PASS = "EDUZNU2N2CDNJN"; 

//---------------------------------------------------------------

//-----------------------Credenciales de MQTT -------------------
const char* MQTT_SERVER = "192.168.0.27";
const int MQTT_PORT = 1883;
const char* MQTT_USER = "";
const char* MQTT_PASSWORD = "";
const char* MQTT_TOPIC = "Lidar/Distance";
//---------------------------------------------------------------

//Inicialización de cliente MQTT
WiFiClient espClient;
PubSubClient client(espClient);

JsonDocument doc;

uint16_t  distanceT;//cm
int phi = 0;
int theta = 0;
volatile unsigned long t1, t2;
unsigned long t1_e ,t2_e;

volatile bool barrido = false;

//-----------------------Declaración de funciones -------------------
void wifiSetup();
void mqttSetup();
void servoSetup();
uint16_t leerTFmini();
void IRAM_ATTR inicio();
void IRAM_ATTR parada();
void sleepMode();
//-------------------------------------------------------------------

void setup() {

  pinMode(INICIO, INPUT); //Pin de inicio del barrido
  pinMode(PARADA, INPUT_PULLUP); //Pin de parada del barrido

  gpio_wakeup_enable(GPIO_NUM_21, GPIO_INTR_LOW_LEVEL); // Configura el pin 21 para despertar al ESP32
  esp_sleep_enable_gpio_wakeup();


  Serial.begin(115200);
  Serial.println("Iniciando");



  attachInterrupt(digitalPinToInterrupt(INICIO), inicio, FALLING);
  attachInterrupt(digitalPinToInterrupt(PARADA), parada, FALLING);
  wifiSetup();
  mqttSetup();
  servoSetup();

  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);
  uint8_t cmd_100Hz[] = {0x5A, 0x06, 0x03, 0x64, 0x00, 0xC7};
  Serial2.write(cmd_100Hz, sizeof(cmd_100Hz));
  delay(100);
  TFmini.begin(Serial2);
  Serial.println("Iniciando");
  delay(1000);


}

void loop() {
  
  client.loop(); 
  if (t1_e - t2_e > 10000 && !barrido) {
    sleepMode(); // Entrar en modo de bajo consumo si no hay actividad durante 10 segundos
  }

  while(barrido){
    if(t1_e - t2_e > 10000){
      wifiSetup();
      mqttSetup();
    }

    for(int phi = 0; phi <= 180; phi++)//Comienza el barrido 
    { 

      MOTOR_AZ.write(phi);

      
      doc["phi"] = phi;
      JsonArray distances = doc["distances"].to<JsonArray>();
      /*El array se irá enviado con el siguiente formato : 
      theta: <valor>, distances: [<valor1>, <valor2>, ...] */
      client.loop();
      if(phi%2 == 0) //Si el ángulo es par o cero irá hacia un lado si no al contrario
      { 
        for(int theta = 0; theta <= 180; theta++) //Movemos el angulo phi y creamos el vector de distancias
        {
          MOTOR_LA.write(theta);
          delay(25);        
          distanceT = leerTFmini(); 
          if(distanceT > 1200) distanceT = 0; //Descartar valores erroneos
          distances.add(distanceT); //Añadimos la distancia
          if(!barrido) break; 

        }
    }else{
      for(int theta = 181; theta > 0; theta--)
      {
          MOTOR_LA.write(theta);
          delay(25);                             
          distanceT = leerTFmini();
          if(distanceT > 1200) distanceT = 0;
          distances.add(distanceT);     
          if(!barrido) break;
        } 
      }

      //Serializamos el JSON y lo publicamos en el tópico MQTT
      char buffer[1024];
      size_t n = serializeJson(doc, buffer);
      client.publish(MQTT_TOPIC, buffer, n);
      if(!barrido) break; 
    }
    delay(200);
    //Enviamos un mensaje final para acabar
    doc["phi"] = 0;
    JsonArray distances = doc["distances"].to<JsonArray>();
    char buffer[1024];
    size_t n = serializeJson(doc, buffer);
    client.publish(MQTT_TOPIC, buffer, n);

    if(barrido)
    {
    for(int phi = 180; phi >= 0; phi--){ MOTOR_AZ.write(phi); delay(25);}
    for(int theta = 180; theta >= 0; theta--){ MOTOR_LA.write(theta); delay(25);}
    }
    
    barrido = false; //Termina el barrido
    t1_e = millis();
    t2_e = t1_e;
  }
  t1_e = millis();

}


 void wifiSetup()
 {
  WiFi.mode(WIFI_STA);
  WiFi.begin(NAME, PASS);
  while(status != WL_CONNECTED){
    Serial.println("Conectando wifi");
    delay(500);
    status = WiFi.status();
  }
  Serial.print("WiFi conectado. IP del ESP32: ");
}

void mqttSetup()
{
  client.setClient(espClient);
  client.setServer(MQTT_SERVER, MQTT_PORT);
  while (!client.connected()){
      Serial.println("Conectando MQTT...");
      if (client.connect("espClient_lidar", MQTT_USER, MQTT_PASSWORD)) {
        Serial.println("Conectado a MQTT");
      } else {
        Serial.print("Error al conectar a MQTT, rc=");
        Serial.print(client.state());
        delay(2000);
      }
  }
    client.setBufferSize(1024); 
}

void servoSetup()
{
//Alocamos los timer para confirmar el correcto funcionamiento 
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);


  MOTOR_AZ.setPeriodHertz(50);
  MOTOR_LA.setPeriodHertz(50);



  MOTOR_AZ.attach(PIN_SERVO_AZ, 500, 2500);
  MOTOR_LA.attach(PIN_SERVO_LA, 500, 2500);

  MOTOR_AZ.setTimerWidth(14);//Ajuste de resolución para evitar el salto de los impares
  MOTOR_LA.setTimerWidth(14);

}

uint16_t leerTFmini()
{
  uint8_t buf[9];

  // Descarta tramas viejas acumuladas para leer el dato más reciente
  while (Serial2.available() > 18) {
    Serial2.read();
  }

  unsigned long inicio = millis();
  while (millis() - inicio < 50) { // Timeout de seguridad de 50 ms
    if (Serial2.available() >= 9) {
      if (Serial2.read() == 0x59 && Serial2.peek() == 0x59) {
        buf[0] = 0x59;
        Serial2.readBytes(&buf[1], 8);
        uint8_t checksum = 0;
        for (int k = 0; k < 8; k++) checksum += buf[k];
        if (checksum == buf[8]) {
          return buf[2] | (buf[3] << 8);
        }
      }
    }
  }
  return 0; // Timeout o trama inválida
}

void IRAM_ATTR  inicio()
{
  t1 = millis();
  if(t1 - t2 > 100){ 
    barrido = true;
    
  }
  t2 = t1;
}

void IRAM_ATTR  parada()
{
  t1 = millis();
  if(t1 - t2 > 100){ 
    barrido = false;
    t1_e = millis();
    t2_e = t1_e;

  }
  t2 = t1;
}

void sleepMode()
{
// Don't sleep if the button is currently held LOW
    if (digitalRead(INICIO) == LOW) return;

    Serial.println("Entrando en modo de bajo consumo");


    // Eliminamos la trama del sensor y desconectamos Wifi
    Serial.flush();
    client.disconnect();
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);

    // Quitamos la interrupción del pin de inicio y configuramos el pin para despertar al ESP32
    detachInterrupt(digitalPinToInterrupt(INICIO));
    gpio_wakeup_enable(GPIO_NUM_21, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();

   
    esp_err_t result = esp_light_sleep_start();
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();

    //Al despertar, quitamos el despierte y ponemos la interrupción
    gpio_wakeup_disable(GPIO_NUM_21);
    while (digitalRead(INICIO) == LOW) {
      delay(10);
    }
    attachInterrupt(digitalPinToInterrupt(INICIO), inicio, FALLING);

    t1_e = millis();
    t2_e = t1_e;

    //Volvemos a conectar
    if (cause == ESP_SLEEP_WAKEUP_GPIO) {
      barrido = true;
      wifiSetup();
      mqttSetup();
    }
  }