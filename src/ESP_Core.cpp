/*

TODO :

v1.1 08/2026 nouveau core
v1.2 11/2026 Core avec reception message en veille

Interrogation des données par la liaison série uart0 (recep_message()) : 2-1 (type=2, reg=1)
Données minimales à configurer pour un ESP32 fonctionnel en réseau wifi:
   (Modification adresse IP : Message type 2 ou 4 (à envoyer sur port série 115200 bauds))
2-2:13              // 13 : mode wifi station   (AP:192.168.254.1)
4-50:192.168.251.31  // adresse IP du module  (et .30 pour Caméra ou Sonde thermometre)
4-51:192.168.251.1   // adresse IP de la gateway
4-52:255.255.255.0   // subnet IP
4-53:8.8.8.8         // DNS primaire
4-54:8.8.4.4         // DNS secondaire
4-55:garches        // nom routeur
4-56:xxxx           // mot de passe du routeur

liaison serie Uart1 pour STM32

A compiler pour :
Caméra : sur esp32-s3
capteur température : esp32 upesy
Serveur caméra/température : esp32-S3 avec SD card pour enregistrer les videos recus des caméras

Graphique 1 : par cycle : G1:temp_int(vert) G2:temp ext(bleu) G3:Nbdetect par cycle
Graphique 2 : par 24h :   G1:Temp int(vert) G2:temp_ext(bleu) G3:Nb detect/24h


Conso sonde : 37uA en veille, 17mA pdt 1sec => 19uA. Avec 2000mAh => 4 Années

Configuration des options de programmation :
- usb CDC on boot :  enable (pour permettre les serial.print)
- cpu frequency :
- code debug level : non ou info
-usb dfu on boot :
-usb firmware msc on boot :
- Events run on Core 1
- Arduino run on Core 0
- Flash mode : QIO 80MHz
- jtag adaptater :
- upload mode: Uart0
- usb mode : hardware cdc & jtag (usage basique)
- partition : custom (pour permettre code>1,5MOctets)

Messages recus :
A:
V0/1x : pour node : reveil periodique chaque x secondes
V2 : pour gateway : message periodique suite a reveil
K:accusé reception
1à5 : valeurs eeprom

Nota : Avantages Platformio : Ifdef, intellisense, temps compil, backtrace

Messages reçus par l'esp32 :
H:Heure/date : HLH, HLD, HLS, HEH, HED,HES
N:Nodes : NLi (liste)
V:Valeurs : VLFxx  VEFxx:yyy
A:Actions : MEM(memoire) LOG(log) RS0/1/2 PG0/1/2 LTK TSK RES HTT NOW NVS
   Pho, Vid, Tin
W:Webcam : WEZa : arret transfert de fichier
*/




#define DELAI_PING  180  // en secondes, pour le websocket
#define TIMEOUT_HTTP 10000 // en millisecondes, pour les requetes web par message
#define PERIODE_TEST_RESEAU 9  // en minutes

#define DEBUG_ETHERNET_WEBSERVER_PORT Serial

// Debug Level from 0 to 4
#define _ETHERNET_WEBSERVER_LOGLEVEL_ 1

#define temps_boucle_loop  2   // secondes
#define attente_init     10     // 10 secondes avant de demasquer les entrées
#define attente_mise_heure  40  // 40 secondes apres le temps d'init ci-dessus pour verifier/maj l'heure

static bool eth_connected = false;

#include <Arduino.h>
#include <stdlib.h>
#include <stdarg.h>
#include <new>
#include <time.h>
#include <ctype.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "variables.h"

#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <Preferences.h>  // pour nvs eeprom
#include <esp_crt_bundle.h>
#include <esp_http_client.h>

// #include <OneWire.h>   // ESP32
// #include <DallasTemperature.h>  // ESP32
// #include <OneWireNg_DS18B20.h>  // plus large
// #include <OneWireNg_CurrentPlatform.h>  // plus large

#include <DHT.h>
#include <PID_v1.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sntp.h>
#include "freertos/event_groups.h"

#include "esp_pm.h"


//#include <ESP32Time.h>
#include "site_web.h"
#include "time.h"
#include <base64.h>  // Nécessaire pour encoder les données binaires
#include <ArduinoOTA.h>  // nécessaire pour OTA
#include <Wire.h>
#ifdef Temp_int_HDC1080
  #include "ClosedCube_HDC1080.h"
#endif
#include "driver/rtc_io.h"

//#define TEMPORARY_GPIO_PINOUT_TEST  Test pour rechercher les pin disponibles

#ifdef SDCARD
  #include "SDMMC.h"
#endif

const char LOG_MONTHS[12][4] = {
    "Jan", "Fev", "Mar", "Avr", "Mai", "Jun",
    "Jul", "Aou", "Sep", "Oct", "Nov", "Dec"};


#ifdef __cplusplus
extern "C" {
#endif
#include "esp_log.h"
#ifdef __cplusplus
}
#endif
extern "C" {
  #include "esp_timer.h"
  #include "esp_sleep.h"
  #include "esp_system.h"
  #include "esp_partition.h"
  #include "esp_task_wdt.h"
  #include "nvs_flash.h"
  #include "esp_log.h"
  // #include "esp_rom/rtc.h"  // si tu le réactives
}

#include <Wire.h>
#include "esp_log.h"
#include "esp_timer.h"
//#include "fb_gfx.h"
#include "esp32-hal-ledc.h"
#include "sdkconfig.h"
#ifdef CAPT_I2C
  #include "i2c.h"
#endif

uint8_t err_wifi_repet;  // permet de resetter si le wifi ne se rétablit pas au bout de 4 jours
uint16_t Seuil_batt_arret_ESP;  // millivolt
int32_t duree_prec_fct;                  // duree du precedent fct, en minutes

    RTC_NOINIT_ATTR uint8_t pas_de_veille;

RTC_NOINIT_ATTR uint16_t prolong_veille;
RTC_NOINIT_ATTR uint8_t action_stockage;
RTC_NOINIT_ATTR uint8_t action_envoi;

uint8_t sdcard_ok, camera_ok;
S_Node Node[NB_NODES];

uint8_t init_masquage=1;
RTC_NOINIT_ATTR uint8_t vit_cpu;

uint8_t My_statut; // 0:inconnu 1:veille 2:balise 3:tj actif
RTC_NOINIT_ATTR uint16_t val_test;  // valeur test, pour essais

IPAddress ipServeur;

constexpr uint16_t MSG_TELEGRAM_TICKS_10M = 10;
constexpr uint16_t MSG_TELEGRAM_TICKS_1H = 55;
constexpr uint16_t MSG_TELEGRAM_TICKS_24H = 1319;
static uint16_t msg_telegram_ticks[NB_MSG_TELEGRAM];
static uint8_t msg_telegram_emetteurs[NB_MSG_TELEGRAM];
static uint8_t msg_telegram_tete;
static uint8_t msg_telegram_nb;
static portMUX_TYPE msg_telegram_mux = portMUX_INITIALIZER_UNLOCKED;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void OnDataSent(const wifi_tx_info_t* info, esp_now_send_status_t status);
#else
void OnDataSent(const uint8_t* mac_addr, esp_now_send_status_t status);
#endif
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len);

uint8_t envoi_data(Message_Struct mess_esp, uint8_t node);
uint8_t envoi_mess_esp(const char *data);
uint8_t envoi_mess_esp(const char *data, uint8_t emitter);
uint8_t envoi_now(uint8_t channel, esp_now_peer_info_t * peerInfo, Message_Struct *message);
uint8_t traitement_queue_data_gateway(uint8_t mise_veille, uint8_t node);
uint8_t ident_node(uint8_t emetteur, uint8_t *node);
void vTimerGatewayQueueCallback(TimerHandle_t xTimer);
uint8_t parseMacString(const char* str, uint8_t mac[6]);
void traitement_espnow_recv(EspNowRecvMsg_t &recv);
void setup_0();
void setup_nvs();
void setup_1();
void setup_2();
void setup_3();
void setupRoutes_appli();
uint8_t connectWiFiWithDiagnostic();
uint8_t reConnectWifi();
uint8_t testConnexionGoogle();
static void testBoardGpioPins();
void traitement_recalage_espnow(uint8_t node);
void Capteur_message_recu(St_Message_t &msg);
void traitement_message_recu_appli(Message_Struct &msg);
void traitement_reveil_periodique();
static void networkInitTask(void *parameter);
static void initializeNetworkAndServices();
static bool networkReadyForUpload();
static void sntpTimeSyncCallback(struct timeval *tv);
void traitement_rx_appli(uint8_t* message_in, uint8_t longueur_m);

// variable globale de 4000c en RAM pour dump log et autres requetes
char buffer_dmp[MAX_DUMP];  // max 250 logs, 16 octets chacun
volatile uint8_t ackExpectedSequence = 0;

volatile uint8_t ackReceived = false;  // global pour indiquer que le peer a acké
volatile int ackChannel = -1;       // canal où ça a marché
RTC_NOINIT_ATTR uint8_t num_sequentiel;  // pour Ack
int8_t last_rssi;
uint8_t esp_initialise=0;  // flag pour indiquer si ESP-NOW a été initialisé

#ifdef MODE_Wifi
  #include <AsyncTCP.h>
  #include <ESPAsyncWebServer.h>
  // Suppression des warnings de dépréciation pour ArduinoWebsockets
  #include <ArduinoWebsockets.h>

  // adresse IP pour le Wifi_Access Point
  const char *ssid_AP = "ESP32";  // Enter SSID here pour l'AP
  const char *password_AP = "";   //Enter Password here
  /* Put IP Address details */
  IPAddress local_ip_AP(192, 168, 254, 1);
  IPAddress gateway_AP(192, 168, 254, 1);
  IPAddress subnet_AP(255, 255, 255, 0);


  // Adresse IP pour le wifi_station (en mode debug)
  const char *ssid = "garches";               // Enter SSID du Routeur Wifi : garches:garches  kerners:kerners catalane:catalane  Theoule:SFR_EFF0
  const char *password = "196492380";    //Enter Password here
  IPAddress Slocal_ip(192, 168, 251, 50);  // Définir l'adresse IP statique souhaitée Garches:251.50 Catalane:248.5
  IPAddress Sgateway(192, 168, 251, 1);   // Définir la passerelle (généralement l'adresse du routeur)
  IPAddress Ssubnet(255, 255, 255, 0);    // Masque de sous-réseau
  IPAddress SprimaryDNS(8, 8, 8, 8);      // DNS Primaire (Google DNS)
  IPAddress SsecondaryDNS(8, 8, 4, 4);    // DNS Secondaire (Google DNS)

  RTC_NOINIT_ATTR uint8_t local_ip[4];  // Adresse IP statique
  RTC_NOINIT_ATTR uint8_t gateway[4];   // Passerelle
  RTC_NOINIT_ATTR uint8_t subnet[4];    // Masque de sous-réseau
  RTC_NOINIT_ATTR uint8_t primaryDNS[4];      // DNS primaire
  RTC_NOINIT_ATTR uint8_t secondaryDNS[4];    // DNS secondaire
  RTC_NOINIT_ATTR uint8_t ip_serveur[4];  // Adresse IP statique du serveur

  RTC_NOINIT_ATTR uint8_t etat_now;


#else  // WT32
  #include <ETH.h>
  #include <AsyncTCP.h>
  #include <ESPAsyncWebServer.h>
  #include <ArduinoWebsockets.h>

  // Ethernet : Select the IP address according to your local network
  IPAddress myIP(192, 168, 251, 16);
  IPAddress myGW(192, 168, 251, 1);
  IPAddress mySN(255, 255, 255, 0);
  IPAddress myDNS(8, 8, 8, 8);  // Google DNS Server IP


  #ifndef ETH_PHY_TYPE
    #define ETH_PHY_TYPE ETH_PHY_LAN8720
    #define ETH_PHY_ADDR 0
    #define ETH_PHY_MDC 23
    #define ETH_PHY_MDIO 18
    #define ETH_PHY_POWER -1
    #define ETH_CLK_MODE ETH_CLOCK_GPIO0_IN
  #endif
#endif

uint16_t test1=0;
uint16_t test2=0;
volatile bool debounceFlag = false;

// etat d'un system externe commandable par Pin_on et pin_off  : 0 éteint, 1:allumé
uint8_t systeme_marche=0;

RTC_NOINIT_ATTR uint8_t mode_reseau=13;  //  0:pas de reseau 11:wifi_AP_usine  12:wifi_AP   13:wifi_routeur  14:Ethernet filaire
#ifdef NO_RESEAU
  mode_reseau=0;
#endif

RTC_NOINIT_ATTR uint8_t My_Address;
RTC_NOINIT_ATTR char nom_routeur[16]="";
RTC_NOINIT_ATTR char mdp_routeur[25]="";
RTC_NOINIT_ATTR char mac_gw_str[20]=""; // 34:34:23:23:23:12
RTC_NOINIT_ATTR char latitude[16]="";
RTC_NOINIT_ATTR char longitude[16]="";
RTC_NOINIT_ATTR uint8_t mac_gw[6];   // B0:CB:D8:E9:0C:74  adresse mac esp_dest

unsigned long last_remote_Tint_time = 0, last_remote_Text_time=0, last_remote_heure_time=0;

RTC_NOINIT_ATTR int16_t  graphique [NB_Val_Graph][NB_Graphique];
RTC_NOINIT_ATTR uint16_t reveil_periodique;

// Status
RTC_NOINIT_ATTR uint32_t rtc_magic = 0xDEADBEEF;
uint8_t rtc_valid;  // 0:non valide-cold reset  1:reset apres deep sleep : RTC valide
uint16_t nb_err_reseau;
RTC_NOINIT_ATTR uint16_t cpt_cycle_batt; // Compteur cycles pour mesure batterie
uint16_t erreur_queue=0;
uint8_t num_err_queue[5];
uint8_t cpt_init=0;

// websocket
RTC_NOINIT_ATTR uint8_t websocket_on=0;     // 1:off 2:on
RTC_NOINIT_ATTR char ip_websocket[40]="";   // ws://webcam.hd.free.fr:8081";
RTC_NOINIT_ATTR uint8_t id_websocket=0;
using namespace websockets;
WebsocketsClient wsClient;  // Client WebSocket
bool isWebSocketConnected = false;
RTC_NOINIT_ATTR uint8_t DelaiWebsocket = 1;
uint16_t cpt_ws_timeout=0, cpt_ws_ping=0;

bool force_stay_awake = false; // Flag pour rester éveillé après appui bouton
uint8_t type_reveil;  //0:power on 1: réveil par timer, 2: réveil par PIR 3:inconnu 4:reveil par BTN 10:actif
unsigned long wake_up_time = 0; // Temps de réveil

//x seconds Watchdog
#define WDT_TIMEOUT 80  // reset watchdog dividé par 3 => 24 secondes
uint16_t param_wdt_delay = 1;

RTC_NOINIT_ATTR uint8_t boot_rapide;  // 0:lent 1:normal 2:rapide 3:très rapide


const char *ntpServer = "pool.ntp.org";
static const char *timeZone = "CET-1CEST,M3.5.0/2,M10.5.0/3";
const long gmtOffset_sec = 3600 * 1;      // fuseau horaire GMT+1h
const int daylightOffset_sec = 3600 * 1;  // heure d'été
struct tm timeinfo;
RTC_NOINIT_ATTR volatile uint8_t init_time = 0;  // 0:non initialise, 1:heure de secours, 3:WiFi/NTP, 4:UART/manuelle
static volatile bool wifi_time_synced = false;
RTC_NOINIT_ATTR uint8_t last_wifi_channel; // Mémorisation du canal Wifi en DeepSleep
RTC_NOINIT_ATTR uint8_t esp_now_actif;  // 0:esp_now inactif  1:actif
float Vbatt_ESP = 0.0;   // Stockage tension batterie

RTC_NOINIT_ATTR uint8_t periode_cycle;


//Freertos
QueueHandle_t eventQueue;  // File d'attente des événements sequenceur
QueueHandle_t QueueUart;   // file d'attente pour message uart en réception
QueueHandle_t QueueUart1;   // file d'attente pour message uart en réception
QueueHandle_t QueueEspNow;  // file d'attente pour messages ESP-NOW reçus
static EventGroupHandle_t networkEventGroup = NULL;
static constexpr EventBits_t NETWORK_READY_BIT = (1U << 0);
static volatile bool network_init_complete = false;
static volatile bool network_available = false;
static bool pending_file_upload = false;
static SemaphoreHandle_t gatewayQueueMutex = NULL;
static SemaphoreHandle_t gatewayProcessMutex = NULL;
static portMUX_TYPE gatewayInitMux = portMUX_INITIALIZER_UNLOCKED;

static bool ensure_gateway_queue()
{
  portENTER_CRITICAL(&gatewayInitMux);
  if (gatewayQueueMutex == NULL)
    gatewayQueueMutex = xSemaphoreCreateMutex();
  if (gatewayProcessMutex == NULL)
    gatewayProcessMutex = xSemaphoreCreateMutex();
  const bool initialized = gatewayQueueMutex != NULL &&
                           gatewayProcessMutex != NULL;
  portEXIT_CRITICAL(&gatewayInitMux);
  return initialized;
}

static void reset_node_buffer(uint8_t node)
{
  Node[node].head = 0;
  Node[node].tail = 0;
}

size_t node_buffer_used(uint8_t node)
{
  if (node >= NB_NODES ||
      Node[node].head >= NB_OCTETS_NODE_TX ||
      Node[node].tail >= NB_OCTETS_NODE_TX)
  {
    if (node < NB_NODES)
      reset_node_buffer(node);
    return 0;
  }
  return Node[node].tail >= Node[node].head
           ? Node[node].tail - Node[node].head
           : NB_OCTETS_NODE_TX - Node[node].head + Node[node].tail;
}

static uint8_t node_buffer_read(uint8_t node, size_t offset)
{
  return Node[node].queue_tx[(Node[node].head + offset) % NB_OCTETS_NODE_TX];
}

static void node_buffer_read_message(uint8_t node, Message_Struct *message,
                                     uint8_t messageSize)
{
  for (uint8_t i = 0; i < messageSize; ++i)
    reinterpret_cast<uint8_t *>(message)[i] = node_buffer_read(node, i + 1);
}

static void node_buffer_write_message(uint8_t node, const Message_Struct *message,
                                      uint8_t messageSize)
{
  if (log_detail>=4) Serial.printf("tail avant: %d\n\r", Node[node].tail);
  Node[node].queue_tx[Node[node].tail] = messageSize;
  Node[node].tail = (Node[node].tail + 1) % NB_OCTETS_NODE_TX;
  for (uint8_t i = 0; i < messageSize; ++i)
  {
    Node[node].queue_tx[Node[node].tail] =
        reinterpret_cast<const uint8_t *>(message)[i];
    Node[node].tail = (Node[node].tail + 1) % NB_OCTETS_NODE_TX;
  }
  if (log_detail>=4) Serial.printf("tail apres: %d\n\r", Node[node].tail);
}

static uint16_t gateway_buffer_message_count(uint8_t node)
{
  if (node >= NB_NODES)
    return 0;

  const size_t used = node_buffer_used(node);
  size_t offset = 0;
  uint16_t count = 0;
  while (offset < used)
  {
    const uint8_t messageSize =
        Node[node].queue_tx[(Node[node].head + offset) % NB_OCTETS_NODE_TX];
    if (messageSize < 4 || messageSize > 220 ||
        offset + 1 + messageSize > used)
    {
      reset_node_buffer(node);
      return 0;
    }
    offset += 1 + messageSize;
    ++count;
  }
  if (offset != used)
  {
    reset_node_buffer(node);
    count=0;
  }
  return count;
}

//timers
esp_timer_handle_t timer;
TimerHandle_t gatewayQueueTimer[NB_NODES] = {};

//taches
TaskHandle_t taskHandle = NULL;

// EEprom avec la partition NVS : permet une sauvegarde de variables
Preferences preferences_nvs;

// partition Log_flash pour permettre 250 logs : utilisation de 2 pages de 4ko = 8ko au total
#define PAGE_SIZE 4096     // Taille d'une page LOG_FLASH
#define LOG_ENTRY_SIZE 16   // 4 (timestamp) + 1 (code) + 3 (char) + 8 car
#define NB_ENTRY  255       // 1 de moins qu'indiqué. Nb de log par page : PAGE_SIZE/LOG_ENTRY_SIZE -2
//#define PAGE_1_START 0     // Début de la première page
//#define PAGE_2_START 4096  // Début de la deuxième page

uint8_t activePage=0;  // 0: non defini  1 ou 2
uint16_t activeIndex=0;  // 0:non défini


// partition Log_flashG pour permettre 250 Event24h Graphique : utilisation de 2 pages de 4ko = 8ko au total
#define PAGE_SIZEG 4096     // Taille d'une page LOG_FLASHG
#define LOG_ENTRY_SIZEG 16   // 4 (timestamp) + 1 (code) + 3 * uint16_t
#define NB_ENTRYG  255       // 1 de moins qu'indiqué. Nb de log par page : PAGE_SIZE/LOG_ENTRY_SIZE -2

uint8_t activePageG;  // 0: non defini  1 ou 2
uint16_t activeIndexG;  // 0:non défini




typedef struct __attribute__((packed)) {  // padding 16 : pour éviter  mauvaises surprises
  uint32_t timestamp;  // 4 octets
  uint8_t code;      // 1 octet
  uint8_t c1;          // 1 octet
  uint8_t c2;          // 1 octet
  uint8_t c3;    // 1 octet
  char message[LOG_ENTRY_SIZE-8];    // 8 octets
} LogEntry;

const esp_partition_t* logPartition;
size_t logOffset = 0;
uint8_t log_err=2;  // 1 si la partition log_flash n'est pas trouvée  2:autre problème
RTC_NOINIT_ATTR uint8_t log_detail;

typedef struct __attribute__((packed)) {  // padding 16 : pour éviter  mauvaises surprises
  uint32_t timestamp;  // 4 octets
  uint8_t code;      // 1 octet
  uint16_t c1;          // 2 octet
  uint16_t c2;          // 2 octet
  uint16_t c3;        // 2 octet
  uint8_t reste8;      // 1 octet
  uint32_t reste32;   // 4 octets
} LogEntryG;

#ifdef PARTITION_G
  const esp_partition_t* logPartitionG;
  size_t logOffsetG = 0;
  uint8_t log_errG=2;  // 1 si la partition log_flashG n'est pas trouvée  2:autre problème
  uint8_t log_detailG;
#endif

TimerHandle_t xTimer_Init;
TimerHandle_t xTimer_Masq;
TimerHandle_t xTimer_Websocket;
TimerHandle_t xTimer_Watchdog;
TimerHandle_t xTimer_3min;
TimerHandle_t xTimer_24H;
TimerHandle_t xTimer_Cycle;
//TimerHandle_t xTimer_Compresseur;
TimerHandle_t xTimer_Securite;
TimerHandle_t xTimer_ReveilPeriodique;



WiFiClient client;

RTC_NOINIT_ATTR uint8_t mode_rapide;

RTC_NOINIT_ATTR uint16_t nb_reset;
uint32_t time_reset0;  // temps lors du precedent reset
uint32_t time_reset1;  // temps lors reset actuel
static bool previousFunctionDurationSaved = false;
static bool previousFunctionDurationInProgress = false;
static portMUX_TYPE previousFunctionDurationMux = portMUX_INITIALIZER_UNLOCKED;

uint8_t etat_connect_ethernet = 0;

AsyncWebServer server(80);

struct HttpProtocolRequest {
  AsyncWebServerRequestPtr request;
  St_Message_t message;
};

struct HttpProtocolReply {
  uint16_t length;
  char data[MSG_SIZE + 1];
};

static SemaphoreHandle_t httpProtocolSemaphore = nullptr;
static QueueHandle_t httpProtocolReplyQueue = nullptr;

static portMUX_TYPE httpRequestLogMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t httpRequestLogSequence = 0;
static portMUX_TYPE testReseauEventMux = portMUX_INITIALIZER_UNLOCKED;
static bool testReseauEventPending = false;
static TimerHandle_t TestReseauTimer = NULL;
static bool wifiNetworkMonitoringEnabled = false;
static bool wifiNetworkTestPassed = false;
static uint8_t wifiReconnectsRemaining = 0;

uint32_t logRootHttpRequest(AsyncWebServerRequest *request)
{
  portENTER_CRITICAL(&httpRequestLogMux);
  uint32_t request_id = ++httpRequestLogSequence;
  portEXIT_CRITICAL(&httpRequestLogMux);

  String url = request->url();
  IPAddress client_ip = request->client()->remoteIP();
  Serial.printf(
      "[HTTP / #%lu] RX t=%lu url=%s client=%s core=%d heap=%u\n\r",
      (unsigned long)request_id,
      (unsigned long)millis(),
      url.c_str(),
      client_ip.toString().c_str(),
      xPortGetCoreID(),
      (unsigned)ESP.getFreeHeap());

  request->onDisconnect([request_id, url]() {
    Serial.printf(
        "[HTTP / #%lu] DISCONNECT t=%lu url=%s heap=%u\n\r",
        (unsigned long)request_id,
        (unsigned long)millis(),
        url.c_str(),
        (unsigned)ESP.getFreeHeap());
  });
  return request_id;
}

static void testReseauTimerCallback(TimerHandle_t)
{
  portENTER_CRITICAL(&testReseauEventMux);
  bool should_send = !testReseauEventPending;
  testReseauEventPending = true;
  portEXIT_CRITICAL(&testReseauEventMux);
  if (!should_send) {
    return;
  }

  systeme_eve_t event = { EVENT_TEST_RESEAU, 0 };
  if (eventQueue == NULL || xQueueSend(eventQueue, &event, 0) != pdTRUE) {
    portENTER_CRITICAL(&testReseauEventMux);
    testReseauEventPending = false;
    portEXIT_CRITICAL(&testReseauEventMux);
    Serial.printf("[RESEAU] ERREUR: impossible d'envoyer le controle au sequenceur\n\r");
  }
}

static void markWiFiNetworkReady(bool resetRetryBudget)
{
  if (resetRetryBudget)
    wifiReconnectsRemaining = 2;
  etat_connect_ethernet = 2;
  eth_connected = true;
  network_available = true;
  if (networkEventGroup != NULL)
    xEventGroupSetBits(networkEventGroup, NETWORK_READY_BIT);

  if (init_time != 4) {
    sntp_set_time_sync_notification_cb(sntpTimeSyncCallback);
    configTzTime(timeZone, ntpServer);
  }

  if (pending_file_upload) {
    systeme_eve_t event = { EVENT_NETWORK_INIT_DONE, 0 };
    if (eventQueue == NULL || xQueueSend(eventQueue, &event, 0) != pdTRUE)
      Serial.println("[RESEAU] ERREUR: impossible de notifier le retour du Wi-Fi.");
  }
}

static void checkWiFiNetwork()
{
  if (testConnexionGoogle() == 0) {
    wifiNetworkTestPassed = true;
    Serial.printf("[WiFi] test reseau reussi ip=%s\n\r",
                  WiFi.localIP().toString().c_str());
    markWiFiNetworkReady(true);
    return;
  }

  wifiNetworkTestPassed = false;
  ++nb_err_reseau;
  Serial.printf("[WiFi] test reseau en echec (status=%d), echecs du jour=%u.\n\r",
                (int)WiFi.status(), (unsigned)nb_err_reseau);
  if (wifiReconnectsRemaining == 0)
    return;

  --wifiReconnectsRemaining;
  Serial.printf("[WiFi] tentative de reconnexion; tentatives restantes=%u.\n\r",
                (unsigned)wifiReconnectsRemaining);
  if (reConnectWifi() == 0 && WiFi.status() == WL_CONNECTED) {
    Serial.println("[WiFi] liaison Wi-Fi retablie; verification Internet au prochain cycle.");
    markWiFiNetworkReady(false);
  }
}

static void startTestReseauTimer()
{
  if (TestReseauTimer == NULL) {
    Serial.printf("[RESEAU] ERREUR: TestReseauTimer non cree\n\r");
    return;
  }
  if (xTimerStart(TestReseauTimer, 0) != pdPASS) {
    Serial.printf("[RESEAU] ERREUR: impossible de demarrer TestReseauTimer\n\r");
  }
}


uint8_t cycle24h;
RTC_NOINIT_ATTR float  tempI_moy24h=0, tempE_moy24h=0, Hum_24h=0, HA_moy24h=0;
RTC_NOINIT_ATTR uint16_t cpt24_Tint=0, cpt24_Text=0,  cpt24_Hum=0, cpt24_HA=0;
RTC_NOINIT_ATTR uint16_t TextV=0, TintV=0, HumV=0, HAV=0;  // pour stockage dans la partition log_flashG

// OTA
bool otaEnabled = false;
unsigned long otaStartTime = 0;

#define DEBOUNCE_INTERVAL 30  // Temps anti-rebond en ms
#define VALIDATION_COUNT 2  // Nombre de lectures consécutives pour valider un changement
volatile unsigned long lastInterruptTime = 0;

TimerHandle_t debounceTimer;
volatile int lastButtonState[BTN_COUNT];  // États précédents
volatile int stableButtonState[BTN_COUNT]; // États stables validés
int pressCounter[BTN_COUNT]; // Compteurs de validation
int BTN_PIN[BTN_COUNT];  // Pins des boutons


#define configASSERT_CODE( x, code ) if( ( x ) == 0 ) { \
    taskDISABLE_INTERRUPTS();                           \
    writeLog('A', code, 0, 0, "ASSERT");         \
    Serial.print("ASSERT FAILED, code: ");              \
    Serial.println(code);                               \
    while(1) { }                                         \
}
// A utiliser comme cela : configASSERT_CODE(ptr != NULL, 3);   // code 3 = pointeur NULL

uint8_t resetReason0;
esp_sleep_wakeup_cause_t source_reveil;
char resetREASON0[50];
char duree_RESET[60];

// Gestion des erreurs
#define Nb_erreurs 10
uint8_t erreur_code[Nb_erreurs];
uint8_t erreur_valeur[Nb_erreurs];
uint8_t erreur_val2[Nb_erreurs];
uint8_t erreur_jour[Nb_erreurs];
uint8_t erreur_heure[Nb_erreurs];
uint8_t erreur_minute[Nb_erreurs];

// index
uint8_t index_val;



// heure ESP32
uint8_t an, ms, jM, jS, hr, mn, sd;
float heure;
uint16_t date_ac;
char heure_string[16] = "\"\"";
int periode_lecture_heure = 5;  // init :5 secondes  ensuite:30 sec


// securite modif
unsigned long temps_activ_secu;
uint8_t cpt_securite = 0;


unsigned long previousMillis_temp = 20000;  // 1er à 20s
unsigned long previousMillis_inittime;
char St_Uptime[35];
RTC_NOINIT_ATTR uint8_t skip_graph;



void init_time_ps();
static void savePreviousFunctionDuration();
int myLogPrinter(const char *fmt, va_list args);
const char* dumpTasksInfo();
void setupRoutes();
void startWebServer();
uint8_t testHttpServerLocal();
void recep_message(char *messa);
void connectWebSocket();
void printMemoryStatus();
void checkPartitions();
int readLastLogsBinary(uint8_t *buffer, int nombre);
void requete_status(char *json_response, uint8_t socket, uint8_t type);
uint8_t requete_Set(uint8_t type, const char* param, const char* valStr);
uint8_t requete_Get(uint8_t type, const char* var, float *valeur);
uint8_t requete_Get_String (uint8_t type, String var, char *valeur);
uint8_t requete_SetReg(int param, float valeurf, uint8_t secu);
uint8_t requete_SetRegM(uint8_t param, int valeur);
uint8_t requete_Set_String(int param, const char *texte);
uint8_t requete_Set_Action(const char *reg, uint16_t data);
uint16_t trouve_index (uint8_t page);
uint8_t requete_GetReg(int reg, float *valeur);
uint16_t trouve_indexG (uint8_t page);
char* requete_status_appli(char *json_response, char *p, uint8_t type);
void init_ram_variables_appli();
void init_rtc_variables_appli();
uint8_t connectWiFiRapide();
uint8_t connectWiFiRapide();
uint8_t setup_appli();



const char* verbose_reset_reason(int reason) {
  static char resetREAS[50]; // static car permet de conserver la variable au retour de la fonction
    switch (reason) {
    case 0: return "reset inconnu";
    case 1: return "power on";
    case 2: return "signal externe";
    case 3: return "soft:esp_restart";
    case 4: return "Exception";
    case 5: return "watchdog interrupt";
    case 6: return "watchdog tache";
    case 7: return "watchdog autre";
    case 8: return "reveil deep sleep";
    case 9: return "brown out-tension";
    case 10: return "periph SDIO";
    case 11: return "periph USB";
    case 12: return "reset JTAG";
    case 13: return "reset EFUSE";
    case 14: return "reset OTP";
    case 15: return "reset GPIO";
    case 16: return "reset CPU";
    case 17: return "reset CPU0";
    case 18: return "reset CPU1";
    case 19: return "reset CPU2";
    case 20: return "reset CPU3";
    default:
      snprintf(resetREAS, sizeof(resetREAS), "reset (code: %d)", reason);
    return resetREAS;
  }
}



#ifndef MODE_Wifi  // Pour Ethernet cablé
// WARNING: onEvent is called from a separate FreeRTOS task (thread)!
void onEvent(arduino_event_t event) {
  switch (event.event_id) {
    case ARDUINO_EVENT_ETH_START:
      Serial.println("ETH Started");
      // The hostname must be set after the interface is started, but needs
      // to be set before DHCP, so set it from the event handler thread.
      ETH.setHostname("esp32-ethernet");
      break;
    case ARDUINO_EVENT_ETH_CONNECTED:
      Serial.println("ETH Connected");
      etat_connect_ethernet = 2;
      break;
    case ARDUINO_EVENT_ETH_GOT_IP:
      Serial.println("ETH Got IP");
      Serial.println(ETH);
      eth_connected = true;
      etat_connect_ethernet = 2;
      break;
    case ARDUINO_EVENT_ETH_LOST_IP:
      Serial.println("ETH Lost IP");
      etat_connect_ethernet = 0;
      eth_connected = false;
      break;
    case ARDUINO_EVENT_ETH_DISCONNECTED:
      Serial.println("ETH Disconnected");
      etat_connect_ethernet = 0;
      eth_connected = false;
      break;
    case ARDUINO_EVENT_ETH_STOP:
      Serial.println("ETH Stopped");
      etat_connect_ethernet = 0;
      eth_connected = false;
      break;
    default: break;
  }
}
#endif


// timeout à la fin des 10 premières secondes apres l'initialisation
void vTimerInitCallback(TimerHandle_t xTimer)
{
  systeme_eve_t evt = { EVENT_INIT, 0 };
  if (log_detail >= 4) Serial.println("[INIT] expiration timer");
  if (eventQueue == NULL || xQueueSend(eventQueue, &evt, 0) != pdTRUE)
  {
      if (erreur_queue<5) num_err_queue[erreur_queue]=1;
      erreur_queue++;
      Serial.println("[INIT] erreur envoi EVENT_INIT");
  }
  else if (log_detail >= 3)
  {
      //Serial.println("[INIT] EVENT_INIT ");
  }
}

// timeout 5sec apres l'initialisation pour fin masquage entrees
void vTimerMasqCallback(TimerHandle_t xTimer)
{
  if (log_detail >= 3) Serial.println("fin masq entrees");
  init_masquage=0;
}

// timeout pour fin de securite modif
void vTimerSecuriteCallback(TimerHandle_t xTimer)
{
  cpt_securite = 0;
}

// Timer conservé pour un usage ultérieur.
void vTimer3minCallback(TimerHandle_t xTimer)
{
    systeme_eve_t evt = { EVENT_3min, 0 };
    if (xQueueSend(eventQueue, &evt, 0) != pdTRUE)
    {
      if (erreur_queue<5) num_err_queue[erreur_queue]=2;
      erreur_queue++;
    }
}

// timeout chaque 24 heures : (ping, keepalive)
void vTimer24HCallback(TimerHandle_t xTimer)
{
  Serial.println("BBB24h");
    systeme_eve_t evt = { EVENT_24H, 0 };  // Exemple : donnée = 123
    if (xQueueSend(eventQueue, &evt, 0) != pdTRUE)
    {
      if (erreur_queue<5) num_err_queue[erreur_queue]=3;
      erreur_queue++;
    }
}

// timeout chaque 15 minutes : cycle
void vTimerCycleCallback(TimerHandle_t xTimer)
{
  Serial.println("AAAcycle");
    systeme_eve_t evt = { EVENT_CYCLE, 0 };  // Exemple : donnée = 123
    if (xQueueSend(eventQueue, &evt, 0) != pdTRUE)
    {
      if (erreur_queue<5) num_err_queue[erreur_queue]=3;
      erreur_queue++;
    }
}


// timeout pour délai ecoute websocket
void vTimerWebsocketCallback(TimerHandle_t xTimer)
{
  systeme_eve_t evt = { EVENT_ECOUTE_WebSock, 0 };
  if (xQueueSend(eventQueue, &evt, 0) != pdTRUE)
    {
      if (erreur_queue<5) num_err_queue[erreur_queue]=4;
      erreur_queue++;
    }
}

// timeout pour watchdog
void vTimerWatchdogCallback(TimerHandle_t xTimer)
{
  systeme_eve_t evt = { EVENT_WATCHDOG, 0};
   if (xQueueSend(eventQueue, &evt, 0) != pdTRUE) {
   {
      if (erreur_queue<5) num_err_queue[erreur_queue]=5;
      erreur_queue++;
   }
}
}

void vTimerGatewayQueueCallback(TimerHandle_t xTimer)
{
    const uint8_t node = static_cast<uint8_t>(
        reinterpret_cast<uintptr_t>(pvTimerGetTimerID(xTimer)));
    systeme_eve_t evt = { EVENT_GATEWAY_QUEUE, node };
    if (xQueueSend(eventQueue, &evt, 0) != pdTRUE)
    {
      if (erreur_queue < 5) num_err_queue[erreur_queue] = 12;
      erreur_queue++;
    }
}

void vTimerRevPerCallback(TimerHandle_t xTimer)
{
  Serial.println("AAAReveilper");
  systeme_eve_t evt = { EVENT_REVEIL_PERIODIQUE, 0};
  if (xQueueSend(eventQueue, &evt, 0) != pdTRUE)
    {
      if (erreur_queue<5) num_err_queue[erreur_queue]=5;
      erreur_queue++;
    }
}


// timer debounce pour lire toutes les entrées
void IRAM_ATTR onButtonInterrupt() {
    // The GPIO interrupt can occur before the rest of setup has completed.
    if (debounceTimer != NULL) {
      xTimerStartFromISR(debounceTimer, NULL);  // Un seul timer pour tous les boutons
    }
}


static void queueUartFrame(const uint8_t *data, uint16_t length)
{
  if ((data == NULL) || (length == 0) || (length >= MSG_SIZE) || (QueueUart == NULL))
  {
    Serial.println("[UART] Trame invalide ou file non initialisee");
    return;
  }

  St_Message_t mess = {};
  memcpy(mess.msg, data, length);
  /*for (uint8_t i=0;i<length;i++)
    Serial.printf("%c%02X ", mess.msg[i], mess.msg[i]);*/
  //mess.msg[length] = '\0';
  mess.longueur = length;// + 1;
  //mess.interface = UART_ROUTE_DEBUG;

  if (xQueueSend(QueueUart, &mess, 0) != pdPASS)
  {
    if (erreur_queue < 5) num_err_queue[erreur_queue] = 6;
    erreur_queue++;
    log_erreur(Code_erreur_queue_full, 6, 0);
    return;
  }

  systeme_eve_t evt;
  evt.type = EVENT_UART;
  evt.data = mess.longueur;
  if (xQueueSend(eventQueue, &evt, 0) != pdPASS)
  {
    if (erreur_queue < 5) num_err_queue[erreur_queue] = 7;
    erreur_queue++;
    log_erreur(Code_erreur_queue_full, 7, 0);
  }
}

static bool decodeBinaryProtocolFrame(St_Message_t *message);

static constexpr uint32_t UART_RX_TIMEOUT_MS_ASC = 10000UL;
static constexpr uint32_t UART_RX_TIMEOUT_MS_BIN = 300UL;

void uartTask(void * parameter) {
  uint8_t uartInput[MSG_SIZE];
  uint16_t uartLong = 0;
  uint16_t binaryExpected = 0;
  bool binaryFrame = false;
  uint32_t lastByteMillis = 0;
  (void)parameter;

  for (;;) {
    // Protection contre les interférences WiFi
    if (WiFi.status() == WL_CONNECTED) {
      // Pause plus longue quand WiFi est actif pour éviter les conflits
      vTaskDelay(20 / portTICK_PERIOD_MS);
    } else {
      vTaskDelay(10 / portTICK_PERIOD_MS);
    }

    if (uartLong > 0) {
      const uint32_t timeoutMs =
          binaryFrame ? UART_RX_TIMEOUT_MS_BIN : UART_RX_TIMEOUT_MS_ASC;
      if ((uint32_t)(millis() - lastByteMillis) >= timeoutMs) {
        log_erreur(Code_erreur_uart_timeout, '1', binaryFrame ? 1 : 0);
        uartLong = 0;
        binaryExpected = 0;
        binaryFrame = false;
        lastByteMillis = 0;
      }
    }

    while (Serial.available())
    {
      const uint8_t c = (uint8_t)Serial.read();

      if (uartLong == 0) {
        if ((c == '\r') || (c == '\n'))
          continue;
        binaryFrame = (c & 0x80) != 0;
        if (binaryFrame) binaryExpected=5;
      }


      if (!binaryFrame && ((c == '\r') || (c == '\n'))) {
        uartInput[uartLong++] = c;
        queueUartFrame(uartInput, uartLong);
        uartLong = 0;
        binaryExpected = 0;
        continue;
      }

      //if (!binaryFrame && ((c < 32) || (c > 126)))
      //  continue;

      if (uartLong >= MSG_SIZE - 1) {
        Serial.println("[UART] Trame trop longue, trame abandonnee");
        uartLong = 0;
        binaryExpected = 0;
        binaryFrame = false;
        continue;
      }

      uartInput[uartLong++] = c;
      lastByteMillis = millis();

      if (binaryFrame && (uartLong == 3)) {
        const uint8_t payloadLength = uartInput[2];
        binaryExpected = (uint16_t)payloadLength + 3;
        if ((payloadLength < 2) || (binaryExpected > MSG_SIZE - 1)) {
          Serial.println("[UART] Longueur binaire invalide");
          uartLong = 0;
          binaryExpected = 0;
          binaryFrame = false;
          continue;
        }
      }

      if (binaryFrame && (uartLong == 4) && (uartInput[3] & 0x80)) {
        binaryExpected++;
        if (binaryExpected > MSG_SIZE - 1) {
          Serial.println("[UART] Longueur binaire invalide");
          uartLong = 0;
          binaryExpected = 0;
          binaryFrame = false;
          continue;
        }
      }

      if (binaryFrame && (binaryExpected != 0) && (uartLong == binaryExpected))
      {
        queueUartFrame(uartInput, uartLong);
        uartLong = 0;
        binaryExpected = 0;
        binaryFrame = false;
        lastByteMillis = 0;
      }
    }
  }
}

static void queueUart1Frame(const uint8_t *data, uint16_t length)
{
  if ((data == NULL) || (length == 0) || (length >= MSG_SIZE) || (QueueUart1 == NULL))
  {
    Serial.println("[UART1] Trame invalide ou file non initialisee");
    return;
  }

  St_Message_t mess = {};
  memcpy(mess.msg, data, length);
  //mess.msg[length] = '\0';
  mess.longueur = length;// + 1;
  //mess.interface = UART_ROUTE_STM32;

  if (xQueueSend(QueueUart1, &mess, 0) != pdPASS)
  {
    if (erreur_queue < 5) num_err_queue[erreur_queue] = 8;
    erreur_queue++;
    log_erreur(Code_erreur_queue_full, 8, 1);
    return;
  }

  systeme_eve_t evt;
  evt.type = EVENT_UART1;
  evt.data = mess.longueur;
  if (xQueueSend(eventQueue, &evt, 0) != pdPASS)
  {
    if (erreur_queue < 5) num_err_queue[erreur_queue] = 9;
    erreur_queue++;
    log_erreur(Code_erreur_queue_full, 9, 1);
  }
}

// Adresse locale .O si c'est un ESP sans adresse (attaché a un STM32)
static uint8_t protocolLocalAddress()
{
#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
  return UART_ADDRESS_ESP;
#elif !defined(END_NODE)
  return ADDRESS;  // gateway : my_adresse
#else
  return My_Address & 0x7F;
#endif
}

  // Retourne true si la destination est l'adresse locale du protocole
  // ou l'adresse UART de l'ESP (0) ; retourne false dans les autres cas.
static bool isLocalProtocolDestination(uint8_t destination)
{
  destination &= 0x7F;
  return (destination == protocolLocalAddress()) ||
         (destination == UART_ADDRESS_ESP);
}

/*static bool isDebugProtocolLine(const char *data, uint16_t length)
{
  if ((data == NULL) || (length < 4) || (((uint8_t)data[0] & 0x80) != 0))
    return false;

  const uint8_t sender = (uint8_t)data[1];
  if (!((sender >= 'A' && sender <= 'Z') ||
        (sender >= 'a' && sender <= 'z') ||
        (sender >= '0' && sender <= '9')))
    return false;

  const uint8_t destination = (uint8_t)data[0] & 0x7F;
  if (isLocalProtocolDestination(destination))
    return true;

  for (uint8_t i = 0; i < uartRouteTableCount; ++i)
  {
    if ((destination >= uartRouteTable[i].first) &&
        (destination <= uartRouteTable[i].last))
      return true;
  }
  return false;
}*/


void uart1Task(void * parameter) {
  uint8_t uartInput[MSG_SIZE];
  uint16_t uartLong = 0;
  uint16_t binaryExpected = 0;
  uint8_t binaryFrame = 0;
  uint32_t lastByteMillis = 0;
  (void)parameter;

  for (;;) {
    if (uartLong > 0) {
      const uint32_t timeoutMs =
          binaryFrame ? UART_RX_TIMEOUT_MS_BIN : UART_RX_TIMEOUT_MS_ASC;
      if ((uint32_t)(millis() - lastByteMillis) >= timeoutMs) {
        log_erreur(Code_erreur_uart_timeout, '2', binaryFrame ? 1 : 0);
        uartLong = 0;
        binaryExpected = 0;
        binaryFrame = 0;
        lastByteMillis = 0;
      }
    }

    while (Serial1.available()) {
      uint8_t c = (uint8_t)Serial1.read();

      if (uartLong == 0) {
        if ((c == '\r') || (c == '\n'))
          continue;
        binaryFrame = (c & 0x80) != 0;
      }

      if (!binaryFrame && ((c == '\r') || (c == '\n'))) {
        uartInput[uartLong++] = c;
        queueUart1Frame(uartInput, uartLong);
        uartLong = 0;
        binaryExpected = 0;
        continue;
      }

      if (!binaryFrame) {
        const uint8_t asciiValue = (uartLong == 1) ? (c & 0x7F) : c;
        if ((asciiValue < 32) || (asciiValue > 126)) {
          Serial.println("[UART1] Caractere non ASCII, trame abandonnee");
          uartLong = 0;
          binaryExpected = 0;
          continue;
        }
      }

      if (uartLong >= MSG_SIZE - 1) {
        Serial.println("[UART1] Trame trop longue, trame abandonnee");
        uartLong = 0;
        binaryExpected = 0;
        binaryFrame = 0;
        continue;
      }

      uartInput[uartLong++] = c;
      lastByteMillis = millis();

      if (binaryFrame && (uartLong == 3)) {
        uint8_t payloadLength = uartInput[2];
        binaryExpected = (uint16_t)payloadLength + 3;  // D,E,L,payload
        if ((payloadLength < 2) || (binaryExpected > MSG_SIZE - 1)) {
          Serial.println("[UART1] Longueur binaire invalide");
          uartLong = 0;
          binaryExpected = 0;
          binaryFrame = 0;
          continue;
        }
      }

      if (binaryFrame && (uartLong == 4) && (uartInput[3] & 0x80)) {
        binaryExpected++;
        if (binaryExpected > MSG_SIZE - 1) {
          Serial.println("[UART1] Longueur binaire invalide");
          uartLong = 0;
          binaryExpected = 0;
          binaryFrame = 0;
          continue;
        }
      }

      if (binaryFrame && (binaryExpected != 0) && (uartLong == binaryExpected)) {
        queueUart1Frame(uartInput, uartLong);
        uartLong = 0;
        binaryExpected = 0;
        binaryFrame = 0;
        lastByteMillis = 0;
      }
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

uint16_t selec_graph(uint8_t code, uint16_t ha, uint16_t hum,  uint16_t pir)
{
  if (code==0) return ha;
  else if (code==1) return hum;
  else return pir;
}



void taskHandler(void *parameter) {
    systeme_eve_t evt;
    #ifdef WatchDog
      esp_err_t status = esp_task_wdt_add(NULL);  //add current thread to WDT watch
      //Serial.printf("enreg wdt taskhandler : %i\n\r", status);
    #endif

    if (log_detail>=3) Serial.printf("Taskhandler : coeur %d\n\r", xPortGetCoreID());

    while (true) {
        // Attendre un 2 événement (bloque tant qu'il n'y a rien)
        if (xQueueReceive(eventQueue, &evt, portMAX_DELAY) == pdTRUE)
        {
            // Gestion des événements
            //Serial.println(evt.type);
            switch (evt.type) {

                case EVENT_INIT: {
                  // n'est déclenché au boot, au bout de 10s que si le temps n'est pas déja synchronisé
                  // le temps peut précédemment déja etre synchronisé soit parce que rtc=1, soit parce que init_time_ps a fonctionné
                  if (log_detail >=4) Serial.println("Event_init");
                  if (!cpt_init)
                  {
                    init_10_secondes();
                    if (init_time != 4) init_time_ps();
                    if (init_time >= 3)
                      xTimerStop(xTimer_Init,100); // arrêt si UART ou Wi-Fi a fourni l'heure
                    else
                    {
                      xTimerChangePeriod(xTimer_Init,attente_mise_heure*(1000/portTICK_PERIOD_MS),100);  // passage à 40 secondes
                      xTimerStart(xTimer_Init,100);
                      cpt_init++;
                    }
                  }
                  else
                  {
                    // 10sec+40secondes apres init : vérif heure
                    // au bout de 4 minutes : vérif chaque 30 minutes
                    if (cpt_init<100) cpt_init++;
                    if (mode_reseau == 11)
                      xTimerStop(xTimer_Init,100); // arret
                    else
                    {
                      if (log_detail>=3) Serial.println("verification de l'heure");
                      // Serial.flush();
                      if (init_time != 4) init_time_ps();
                      if (init_time>=3)  xTimerStop(xTimer_Init,100); // arret
                    }
                  }
                }
                break;
                case EVENT_TIME_SYNC:
                  savePreviousFunctionDuration();
                  if (init_time != 4) init_time_ps();
                  if (init_time >= 3) xTimerStop(xTimer_Init, 100);
                  break;
                case EVENT_UART: {
                    // Si on est en mode "Stay Awake", on prolonge de 30s à chaque message complet reçu
                    #ifdef ESP_VEILLE
                        // Si une commande UART arrive, on force le réveil si ce n'est pas déjà fait
                        if (!force_stay_awake) {
                            force_stay_awake = true;
                            Serial.println("INTERCEPTION UART: Activation du délai de 30s !");
                        }
                    #endif

                    if (force_stay_awake) {
                        wake_up_time = millis() + prolong_veille*1000; // Prolonger sur réception  message UART
                        if (log_detail>=5) Serial.printf("Activite UART detectee : prolongation du delai de %is.\n\r", prolong_veille);
                    }

                    St_Message_t uartMsg;
                    while (xQueueReceive(QueueUart, &uartMsg, 0) == pdTRUE) {
                        const uint16_t messageLength = uartMsg.longueur;
                            //uartMsg.longueur ? uartMsg.longueur - 1 : 0;
                        const bool binaryFrame =
                            (messageLength > 0) &&
                            ((((uint8_t)uartMsg.msg[0] & 0x80) != 0));
                        if (log_detail>=5) 
                        {
                          Serial.printf("Message UART (%d octets) : ", uartMsg.longueur);
                          for (uint16_t i = 0; i < messageLength && i < MSG_SIZE; i++) {
                            if (binaryFrame)
                              Serial.printf("%02X ", (uint8_t)uartMsg.msg[i]);
                            else
                              Serial.print(uartMsg.msg[i]);
                          }
                          Serial.println();
                        }
                        traitement_rx(uartMsg);
                    }
                    break;
                }

                case EVENT_UART1: {  // du STM32
                  //Serial.printf(">> Événement UART reçu: byte = %s\n\r", evt.msg);
                  // 1-12  1-12:48
                  St_Message_t uartMsg1;
                  while (xQueueReceive(QueueUart1, &uartMsg1, 0) == pdTRUE) {
                    if (log_detail>=2)
                    {
                      Serial.printf("Message UART1 (%d octets) : ", uartMsg1.longueur);
                      uint16_t messageLength = uartMsg1.longueur; // ? uartMsg1.longueur - 1 : 0;
                      for (uint16_t i = 0; i < messageLength && i < MSG_SIZE; i++) {
                        if (((uint8_t)uartMsg1.msg[0] & 0x80) != 0)
                          Serial.printf("%02X ", (uint8_t)uartMsg1.msg[i]);
                        else
                          Serial.print(uartMsg1.msg[i]);
                      }
                      Serial.println();
                    }
                    recep_message1(&uartMsg1);
                  }
                  break;
                }

                case EVENT_ESP_RECV: {
                  EspNowRecvMsg_t espRecv;
                  while (xQueueReceive(QueueEspNow, &espRecv, 0) == pdTRUE) {
                    traitement_espnow_recv(espRecv);
                  }
                  break;
                }

                case EVENT_ESP_RECALAGE:
                  traitement_recalage_espnow((uint8_t)evt.data);
                  break;

                case EVENT_REVEIL_PERIODIQUE:
                  traitement_reveil_periodique();
                  break;
                case EVENT_GATEWAY_QUEUE:
                  traitement_queue_data_gateway(1, static_cast<uint8_t>(evt.data));
                  break;
                #ifdef ENVOI_LORA
                  case EVENT_ENVOI_FICHIER_LORA:
                    demarrer_envoi_fichier_lora();
                    break;

                  case EVENT_RECEPTION_FICHIER:
                    traiter_reception_fichier_lora_event(evt.path);
                    break;
                #endif
                 case EVENT_TEST_RESEAU:
                    checkWiFiNetwork();
                    portENTER_CRITICAL(&testReseauEventMux);
                    testReseauEventPending = false;
                    portEXIT_CRITICAL(&testReseauEventMux);
                  break;

                case EVENT_GPIO_OFF:
                    if (log_detail>=3) Serial.printf("GPIO:off:%i\n\r", evt.data);
                    appli_event_off(evt);
                    break;

                case EVENT_GPIO_ON:  // 0:BTN0 1:BTN1
                    if (log_detail>=3) Serial.printf("GPIO:on:%i\n\r", evt.data);
                    appli_event_on(evt);
                    break;

                #ifdef CAMERA
                  case EVENT_NETWORK_INIT_DONE:
                    if (pending_file_upload)
                    {
                      pending_file_upload = false;
                      if (networkReadyForUpload())
                        envoyer_fichier();
                      else
                        Serial.println("[PHOTO] Réseau indisponible : fichier conservé sur la carte SD, envoi ignoré.");
                      photo_video_en_cours = 0;
                    }
                    break;

                  case EVENT_PRISE_VIDEO: {
                    uint8_t res = capture_video_sd();
                    if (res)  photo_video_en_cours=0;
                    break;
                  }

                  case EVENT_PRISE_PHOTO: {
                    //Serial.printf("debut photo");
                    uint8_t res = capture_photo_sd();
                    if (res)  photo_video_en_cours=0;
                    break;
                  }

                  case EVENT_ENCODE_LPC: {
                    uint8_t res = encodeFile();
                    if (res)  photo_video_en_cours=0;
                    else
                    {
                      systeme_eve_t evt = { EVENT_ENVOI_FICHIER, 0 };  // Exemple : donnée = 123
                      if (xQueueSend(eventQueue, &evt, 0) != pdTRUE)
                      {
                      if (erreur_queue<5) num_err_queue[erreur_queue]=9;
                      erreur_queue++;
                      }
                    }
                    break;
                  }

                  case EVENT_DECODE_LPC:
                    decodeFile();
                    break;
                  case EVENT_ENVOI_FICHIER:
                    if (networkReadyForUpload())
                    {
                      envoyer_fichier();
                      photo_video_en_cours=0;
                    }
                    else if (!network_init_complete)
                      pending_file_upload = true;
                    else
                    {
                      Serial.println("[PHOTO] Réseau indisponible : fichier conservé sur la carte SD, envoi ignoré.");
                      photo_video_en_cours=0;
                    }
                    break;

                #endif

                case EVENT_SENSOR:
                    Serial.printf(">> Événement Capteur: valeur = %lu\n\r", (unsigned long)evt.data);
                    break;

                case EVENT_ECOUTE_WebSock:   // chaque seconde
                  if (websocket_on==2) {
                    wsClient.poll();  // Vérifie les messages entrants
                    cpt_ws_ping++;

                    if (cpt_ws_ping>DELAI_PING)   // envoie un message ping toutes les 60 secondes
                    {
                      if (wsClient.available()) {
                        String jsonMessage = "1ping"; //"{\"action\":\"ping\"}";
                        wsClient.send(jsonMessage);
                        Serial.println("ping -> websocket");
                      }
                      else
                        Serial.println("60s");

                      cpt_ws_ping=0;
                   }
                    cpt_ws_timeout++;
                    if (cpt_ws_timeout> (DELAI_PING * 2.1))   // Vérifier si la connexion WebSocket est active : chaque 126 secondes
                    {
                      cpt_ws_timeout=0;
                      if (!isWebSocketConnected)
                      {
                        Serial.println("⏳ Timeout WebSocket ! Déconnexion détectée.");
                        connectWebSocket();
                      }
                      isWebSocketConnected=false;
                    }
                  }
                  break;

                case EVENT_WATCHDOG:   // chaque 7.5 secondes
                {
                  #ifdef WatchDog
                    //delay(param_wdt_delay * 100);
                    vTaskDelay(param_wdt_delay * 100 / portTICK_PERIOD_MS); //  pause pour faire reset watchdog

                    esp_task_wdt_reset();  // taskHandler
                    //Serial.println("reset watchdog Event");
                    vTaskDelay( 100/ portTICK_PERIOD_MS);  // Important de mettre au moins 1ms
                  #endif

                }
                break;

                case EVENT_3min:
                {
                  #ifndef NO_RESEAU
                    uint8_t test_goog = testConnexionGoogle();
                    uint8_t test_wifi=3;
                    if (mode_reseau != 14)
                      test_wifi = WiFi.status();
                    if ((test_wifi != 3) || (test_goog))
                    {
                      Serial.println("pas de connec reseau");
                      delay(100);
                      nb_err_reseau++;
                      if (mode_reseau!=14)
                      {
                        //server.end();  // sécuriser l'état précédent
                        reConnectWifi();
                        //startWebServer();
                      }
                    }
                    else
                      if (log_detail>=3) Serial.println("test reseau ok");
                  #endif
                }
                break;

                case EVENT_24H:
                {
                  #ifdef TELEGRAM
                    entretien_limite_nb_msg_telegram();
                  #endif
                  #ifdef WatchDog
                    esp_task_wdt_reset();
                  #endif
                  const bool wifiFailedAtDailyCheck =
                      wifiNetworkMonitoringEnabled && !wifiNetworkTestPassed;
                  const uint8_t dailyNetworkErrors = static_cast<uint8_t>(
                      nb_err_reseau > 255 ? 255 : nb_err_reseau);
                  if (wifiFailedAtDailyCheck)
                    log_erreur(Code_erreur_wifi, (uint8_t)WiFi.status(),
                               dailyNetworkErrors);
                  enreg_24h(0);

                  if (wifiNetworkMonitoringEnabled)
                  {
                    if (wifiFailedAtDailyCheck)
                    {
                      if (err_wifi_repet > 2)
                      {
                      #ifdef SDCARD
                          write_log_SD("Restart car plus de reseau");
                      #else
                          writeLog('S', 8, 0, 0, "Boot wi");
                      #endif
                        ESP.restart();
                      }
                      ++err_wifi_repet;
                    }
                    else
                    {
                      err_wifi_repet = 0;
                    }
                  }
                  break;
                }

                case EVENT_CYCLE:
                  event_cycle();
                  break;


                case EVENT_ERREUR:


                default:
                    Serial.println("evenement inconnu !");
                    break;
            } // fin du case
            if (erreur_queue) {
              log_erreur(Code_erreur_queue, erreur_queue, num_err_queue[0]);
              if (erreur_queue>1)
              {
                log_erreur(Code_erreur_queue, num_err_queue[1], num_err_queue[2]);
                if (erreur_queue>3)
                {
                  log_erreur(Code_erreur_queue, num_err_queue[3], num_err_queue[4]);
                }
              }
              erreur_queue = 0;
              for (uint8_t k=0; k<5; k++)  num_err_queue[k]=0;
            }

            // Remettre l'ESP32 en light sleep
            //Serial.println(">> Passage en light sleep...");
            //esp_light_sleep_start();
        }
    } // fin du while
}

// initialisation des variables RTC, lors d'un cold Reset
void init_rtc_variables()
{
  init_time = 0;
  wifi_time_synced = false;
  etat_now=0;
  cpt_cycle_batt = 1;
  for (uint8_t i=0; i<NB_Graphique; i++)
  {
    for (uint8_t j=0; j<NB_Val_Graph; j++)
    {
      graphique[j][i]=0;
    }
  }
  tempI_moy24h=0;
  tempE_moy24h=0;
  Hum_24h=0;
  HA_moy24h=0;
  cpt24_Tint=0;
  cpt24_Text=0;
  cpt24_Hum=0;
  cpt24_HA=0;
  TextV=0;
  TintV=0;
  HumV=0;
  HAV=0;
  vit_cpu = 240;
  reveil_periodique=0;
  init_rtc_variables_appli();
}

// init ram variables, à chaque boot (froid ou chaud)
void init_ram_variables()
{
  err_Tint=0;
  err_Text=0;
  err_Heure=0;
  nb_err_reseau=0;
  Tint=20.0;
  Text=10.0;
  init_ram_variables_appli();
}

static void sntpTimeSyncCallback(struct timeval *tv)
{
  (void)tv;
  if (init_time != 4)
  {
    wifi_time_synced = true;
    systeme_eve_t event = { EVENT_TIME_SYNC, 0 };
    if (eventQueue == NULL || xQueueSend(eventQueue, &event, 0) != pdTRUE)
      Serial.println("[HEURE] ERREUR: notification de synchronisation non envoyée; le timer réessaiera.");
  }
}

static bool networkReadyForUpload()
{
  const bool ready = networkEventGroup != NULL
      ? (xEventGroupGetBits(networkEventGroup) & NETWORK_READY_BIT) != 0
      : network_available;
  if (!ready)
    return false;

  #if defined(NO_RESEAU)
    return false;
  #elif defined(MODE_Wifi)
    return mode_reseau == 13 && WiFi.status() == WL_CONNECTED;
  #else
    return eth_connected;
  #endif
}

static IPAddress makeIPAddress(const uint8_t address[4])
{
  return IPAddress(address[0], address[1], address[2], address[3]);
}

static void storeIPAddress(uint8_t destination[4], const IPAddress& address)
{
  for (uint8_t i = 0; i < 4; ++i) {
    destination[i] = address[i];
  }
}

static IPAddress defaultIPAddressForKey(const char* key)
{
  if (key == nullptr) return IPAddress(0, 0, 0, 0);

  #ifdef MODE_Wifi
    if (strcmp(key, "ipAdd") == 0) return Slocal_ip;
    if (strcmp(key, "ipGat") == 0) return Sgateway;
    if (strcmp(key, "ipSub") == 0) return Ssubnet;
    if (strcmp(key, "ipDNS") == 0) return SprimaryDNS;
    if (strcmp(key, "ipDNS2") == 0) return SsecondaryDNS;
  #endif
  return IPAddress(0, 0, 0, 0);
}

// verification que les paramètres sont compris dans la plage, sinon, valeur par défaut
// ne met pas la valeur par défaut dans la VS
uint8_t nvs_read(Param &p);

uint8_t verif_read(Param &p)
{
  if (!p.rtc_vali)
    return nvs_read(p);

  switch (p.type) {
    case U8: {
      uint8_t v = *(uint8_t*)p.var;
      if (v < p.min16 || v > p.max16) {
        *(uint8_t*)p.var = (uint8_t)p.def_u16;
        Serial.printf("****RAZ parametre %s : defaut %u\n\r", p.key, *(uint8_t*)p.var);
        return 1;
      }
      return 0;
    }

    case U16: {
      uint16_t v = *(uint16_t*)p.var;
      if (v < p.min16 || v > p.max16) {
        *(uint16_t*)p.var = (uint16_t)p.def_u16;
        Serial.printf("****RAZ parametre %s : defaut %u\n\r", p.key, *(uint16_t*)p.var);
        return 1;
      }
      return 0;
    }

    case IP: {
      uint32_t v = *((uint32_t*)p.var);
      if (v < p.min16 || v > p.max16) {
        IPAddress ip = defaultIPAddressForKey(p.key);
        storeIPAddress((uint8_t*)p.var, ip);
        Serial.printf("****RAZ parametre %s : defaut %s\n\r", p.key, ip.toString().c_str());
        return 1;
      }
      return 0;
    }

    case STR: {
      char* ptr = (char*)p.var;
      if (ptr == nullptr || p.size == 0)
        return 1;
      const char *defaultValue = p.def_str ? p.def_str : "";
      const size_t maxLen = p.size - 1;
      if (strlen(ptr) == 0 || strlen(ptr) >= p.size) {
        strncpy(ptr, defaultValue, maxLen);
        ptr[maxLen] = '\0';
        if (p.order != 63 && p.order != 64)
          Serial.printf("****RAZ parametre %s : defaut %s\n\r", p.key, ptr);
        return 1;
      }
      return 0;
    }

    default:
      break;
  }

  return 1; // Type inconnu
}


uint8_t nvs_read(Param &p) {

  // Keep RTC-retained values only when the RTC state is valid.
  if (p.rtc_vali && rtc_valid) {
    if (p.key && p.key[0] != '\0') Serial.printf("parametre %s : rtc_valid -> skip NVS read\n\r", p.key);
    else Serial.printf("parametre (no-key) : rtc_valid -> skip NVS read\n\r");
    return 0; // nothing to read from NVS for RTC-backed parameters
  }

  switch (p.type) {

      // =========================
      case U8: {
        uint8_t v = preferences_nvs.getUChar(p.key, (uint8_t)(p.max16 + 1));
        uint8_t* ptr = (uint8_t*)p.var;

        if (v < p.min16 || v > p.max16) {
          v = (uint8_t)p.def_u16;
          preferences_nvs.putUChar(p.key, v);

          Serial.printf("**** RAZ NVS parametre %s : defaut %u\n\r", p.key, v);
          if (ptr) *ptr = v;
          return 1;
        }

        if (ptr) *ptr = v;
        if (log_detail>=3) Serial.printf("parametre %s : valeur %u\n\r", p.key, v);
        return 0;
      }

      // =========================
      case U16: {
        uint16_t v = preferences_nvs.getUShort(p.key, 0xFFFF);
        uint16_t* ptr = (uint16_t*)p.var;

        if (v < p.min16 || v > p.max16) {
          v = (uint16_t)p.def_u16;
          preferences_nvs.putUShort(p.key, v);

          Serial.printf("**** RAZ NVS parametre %s : defaut %u\n\r", p.key, v);
          if (ptr) *ptr = v;
          return 1;
        }

        if (ptr) *ptr = v;
        if (log_detail>=3) Serial.printf("parametre %s : valeur %u\n\r", p.key, v);
        return 0;
      }

      // =========================
      case IP: {
        uint8_t* ipBytes = static_cast<uint8_t*>(p.var);
        bool hasValue = p.key != nullptr && preferences_nvs.isKey(p.key);
        IPAddress ip = hasValue
          ? IPAddress(preferences_nvs.getULong(p.key, 0ul))
          : defaultIPAddressForKey(p.key);

        if (!hasValue) {
          preferences_nvs.putULong(p.key, (uint32_t)ip);
          Serial.printf("**** RAZ NVS parametre %s : defaut %s\n\r", p.key, ip.toString().c_str());
          if (ipBytes) storeIPAddress(ipBytes, ip);
          return 1;
        }

        uint32_t v = preferences_nvs.getULong(p.key, 0ul);
        if (v < p.min16 || v > p.max16) {
          ip = defaultIPAddressForKey(p.key);
          preferences_nvs.putULong(p.key, (uint32_t)ip);
          Serial.printf("**** RAZ NVS parametre %s : defaut %s\n\r", p.key, ip.toString().c_str());
        }
        if (ipBytes) storeIPAddress(ipBytes, ip);
        if (log_detail>=3) Serial.printf("parametre %s : valeur %s\n\r", p.key, ip.toString().c_str());
        return 0;
      }

      // =========================
      case STR: {
        char* ptr = (char*)p.var;
        if (ptr == nullptr || p.size == 0 || p.key == nullptr)
          return 1;
        const char *defaultValue = p.def_str ? p.def_str : "";
        const size_t maxLen = p.size - 1;
        String v = preferences_nvs.getString(p.key, "");

        // 1) vide = probablement jamais initialisé ou erreur
        if ((v.length() == 0) || v.length() >= p.size)
        {
          v = String(defaultValue);

          preferences_nvs.putString(p.key, v);

          strncpy(ptr, defaultValue, maxLen);
          ptr[maxLen] = '\0';

          if (p.order != 63 && p.order != 64)
            Serial.printf("**** RAZ NVS parametre %s : defaut %s\n\r", p.key, ptr);
          return 1;
        }

        // copie OK
        strncpy(ptr, v.c_str(), maxLen);
        ptr[maxLen] = '\0';

        if (log_detail >= 3 && p.order != 63 && p.order != 64)
          Serial.printf("parametre %s : valeur %s\n\r", p.key, ptr);
        return 0;
      }

      default:
        break;
  }

  return 1;
}

static constexpr size_t PARAM_VALUE_MAX = 80;

static Param *findParameterByOrder(uint8_t id)
{
  for (size_t i = 0; i < PARAMS_COUNT; ++i)
    if (PARAMS[i].order == id)
      return &PARAMS[i];
  return nullptr;
}

static uint8_t parametre_lire(uint8_t id, char *value, size_t valueSize)
{
  Param *parameter = findParameterByOrder(id);
  if ((parameter == nullptr) || (parameter->var == nullptr) ||
      (value == nullptr) || (valueSize == 0))
    return 1;

  int written = -1;
  switch (parameter->type)
  {
    case U8: {
      uint8_t number = *static_cast<uint8_t *>(parameter->var);
      if ((number < parameter->min16) || (number > parameter->max16))
        return 1;
      written = snprintf(value, valueSize, "%u", (unsigned)number);
      break;
    }
    case U16: {
      uint16_t number = *static_cast<uint16_t *>(parameter->var);
      if ((number < parameter->min16) || (number > parameter->max16))
        return 1;
      written = snprintf(value, valueSize, "%u", (unsigned)number);
      break;
    }
    case U32: {
      uint32_t number = *static_cast<uint32_t *>(parameter->var);
      if ((number < parameter->min16) || (number > parameter->max16))
        return 1;
      written = snprintf(value, valueSize, "%lu", (unsigned long)number);
      break;
    }
    case STR: {
      if (parameter->size == 0)
        return 1;
      const char *stored = static_cast<const char *>(parameter->var);
      size_t length = 0;
      while ((length < parameter->size) && (stored[length] != '\0'))
        ++length;
      if (length == parameter->size)
        return 1;
      size_t visibleLength = length;
      size_t maxVisibleLength = length;
      if (parameter->order == 63 || parameter->order == 65)
        maxVisibleLength = 3;
      else if (parameter->order == 64)
        maxVisibleLength = 5;
      if (visibleLength > maxVisibleLength)
        visibleLength = maxVisibleLength;
      if (visibleLength >= valueSize)
        return 1;
      memcpy(value, stored, visibleLength);
      value[visibleLength] = '\0';
      return 0;
    }
    case IP: {
      IPAddress address = makeIPAddress(
          static_cast<const uint8_t *>(parameter->var));
      String text = address.toString();
      if (text.length() >= valueSize)
        return 1;
      text.toCharArray(value, valueSize);
      return 0;
    }
    default:
      return 1;
  }

  return (written >= 0) && ((size_t)written < valueSize) ? 0 : 1;
}

static uint8_t parametre_ecrire(uint8_t id, const char *value)
{
  Param *parameter = findParameterByOrder(id);
  if ((parameter == nullptr) || (parameter->var == nullptr) ||
      (value == nullptr))
    return 1;

  size_t valueLength = strlen(value);
  if (valueLength > PARAM_VALUE_MAX)
    return 1;

  const bool persist = !parameter->rtc_vali && (parameter->key != nullptr) &&
                       (parameter->key[0] != '\0');
  switch (parameter->type)
  {
    case U8:
    case U16:
    case U32: {
      if (valueLength == 0)
        return 1;
      uint32_t number = 0;
      for (size_t i = 0; i < valueLength; ++i)
      {
        if ((value[i] < '0') || (value[i] > '9'))
          return 1;
        uint8_t digit = (uint8_t)(value[i] - '0');
        if (number > (UINT32_MAX - digit) / 10)
          return 1;
        number = number * 10 + digit;
      }
      if ((number < parameter->min16) || (number > parameter->max16))
        return 1;

      if (parameter->type == U8)
      {
        uint8_t stored = (uint8_t)number;
        if (persist && (preferences_nvs.putUChar(parameter->key, stored) == 0))
          return 1;
        *static_cast<uint8_t *>(parameter->var) = stored;
      }
      else if (parameter->type == U16)
      {
        uint16_t stored = (uint16_t)number;
        if (persist && (preferences_nvs.putUShort(parameter->key, stored) == 0))
          return 1;
        *static_cast<uint16_t *>(parameter->var) = stored;
      }
      else
      {
        if (persist &&
            (preferences_nvs.putULong(parameter->key,
                                      (unsigned long)number) == 0))
          return 1;
        *static_cast<uint32_t *>(parameter->var) = number;
      }

      if ((parameter->var == &periode_cycle) ||
          (parameter->var == &mode_rapide))
        modif_timer_cycle();
      if (id == 22)
        reset_node_buffer(0);
      return 0;
    }
    case STR: {
      if ((parameter->size == 0) || (valueLength == 0) ||
          (valueLength >= parameter->size))
        return 1;
      if (persist && (preferences_nvs.putString(parameter->key, value) == 0))
        return 1;
      memcpy(parameter->var, value, valueLength + 1);
      return 0;
    }
    case IP: {
      IPAddress address;
      if (!address.fromString(value))
        return 1;
      uint32_t packedAddress = (uint32_t)address;
      if ((packedAddress < parameter->min16) ||
          (packedAddress > parameter->max16))
        return 1;
      if (persist &&
          (preferences_nvs.putULong(parameter->key,
                                    (unsigned long)packedAddress) == 0))
        return 1;
      storeIPAddress(static_cast<uint8_t *>(parameter->var), address);
      return 0;
    }
    default:
      return 1;
  }
}

static uint8_t parametre_correspond_variable(uint8_t id,
                                             const void *variable)
{
  Param *parameter = findParameterByOrder(id);
  return (parameter != nullptr) && (parameter->var == variable);
}

void apply_log_detail(int log_detail)
{
esp_log_level_t lvl;
if (log_detail <= 0) lvl = ESP_LOG_NONE;
else if (log_detail == 1) lvl = ESP_LOG_ERROR;
else if (log_detail == 2) lvl = ESP_LOG_WARN;
else if (log_detail == 3) lvl = ESP_LOG_INFO;
else if (log_detail == 4) lvl = ESP_LOG_DEBUG;
else  lvl = ESP_LOG_VERBOSE;   // 5

esp_log_level_set("*", lvl);
// Optionnel : activer/désactiver des tags spécifiques plus finement
// if (log_detail >= 4) esp_log_level_set("mjpegw", ESP_LOG_DEBUG);
// else esp_log_level_set("mjpegw", ESP_LOG_NONE);
}



void resetI2C() {
  Wire.end();              // stop I2C

  delay(10);

  Wire.begin(PIN_SDA, PIN_SCL); // Forçage des pins SDA=8, SCL=9 pour ESP32 S3 DevKit V1
  Wire.setClock(100000);  // stable (100 kHz conseillé)
}

void i2cRecovery() {
  pinMode(PIN_SDA, OUTPUT);
  pinMode(PIN_SCL, OUTPUT);

  for (int i = 0; i < 9; i++) {
    digitalWrite(SCL, HIGH);
    delayMicroseconds(5);
    digitalWrite(SCL, LOW);
    delayMicroseconds(5);
  }

  // STOP condition
  digitalWrite(PIN_SDA, LOW);
  digitalWrite(PIN_SCL, HIGH);
  digitalWrite(PIN_SDA, HIGH);

  Wire.end();
  Wire.begin(PIN_SDA, PIN_SCL); // Forçage des pins SDA=8, SCL=9 pour ESP32 S3 DevKit V1
}

void i2cBootRecovery() {
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, INPUT_PULLUP);

  delay(50);

  Wire.end(); // sécurité

  // optionnel mais utile si bus bloqué
  i2cRecovery();  // ou simple reset clock SCL

  delay(20);
}

static void testBoardGpioPins()
{
  #ifdef ESP32_S3
    static const uint8_t testPins[] = {
      0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
      21, 38, 39, 40, 41, 42, 43, 44, 47, 48
    };
    static const size_t pinCount = sizeof(testPins) / sizeof(testPins[0]);
    bool stableHigh[pinCount];
    bool observedHigh[pinCount];
    uint32_t observedSince[pinCount];

    Serial.println("\n[GPIO TEST] Identification des broches ESP32-S3.");
    Serial.println("[GPIO TEST] Broches candidates: 0-18, 21, 38-42, 47-48.");
    Serial.println("[GPIO TEST] Exclues: GPIO19/20 (USB), GPIO22-25 (non disponibles sur S3), GPIO26-37 (flash/PSRAM), GPIO43/44 (UART), GPIO45/46 (strapping/sans pull-up exploitable).");
    Serial.println("[GPIO TEST] Utiliser une resistance d'environ 1 kohm entre la broche testee et GND.");
    Serial.println("[GPIO TEST] Envoyer 'q' sur le moniteur serie pour quitter (sortie automatique apres 5 minutes).");

    for (size_t i = 0; i < pinCount; ++i)
    {
      pinMode(testPins[i], INPUT_PULLUP);
      observedSince[i] = millis();
    }

    delay(50);
    for (size_t i = 0; i < pinCount; ++i)
    {
      stableHigh[i] = digitalRead(testPins[i]) == HIGH;
      observedHigh[i] = stableHigh[i];
      if (!stableHigh[i])
        Serial.printf("[GPIO TEST] GPIO %u est deja a LOW au demarrage; relacher puis re-tester.\n\r",
                      (unsigned int)testPins[i]);
    }

    const uint32_t startedAt = millis();
    while ((uint32_t)(millis() - startedAt) < 300000)
    {
      for (size_t i = 0; i < pinCount; ++i)
      {
        const bool currentHigh = digitalRead(testPins[i]) == HIGH;
        if (currentHigh != observedHigh[i])
        {
          observedHigh[i] = currentHigh;
          observedSince[i] = millis();
        }
        else if (currentHigh != stableHigh[i] &&
                 (uint32_t)(millis() - observedSince[i]) >= 50)
        {
          stableHigh[i] = currentHigh;
          Serial.printf("[GPIO TEST] GPIO %u %s.\n\r",
                        (unsigned int)testPins[i],
                        currentHigh ? "relachee (HIGH)" : "mise a la masse (LOW)");
        }
      }

      if (Serial.available())
      {
        const char command = (char)Serial.read();
        if (command == 'q' || command == 'Q')
          break;
      }

      delay(20);
    }

    for (size_t i = 0; i < pinCount; ++i)
      pinMode(testPins[i], INPUT);

    Serial.println("[GPIO TEST] Fin du test; initialisation normale du programme.");
  #else
    Serial.println("[GPIO TEST] Ce test est reserve a l'ESP32-S3.");
  #endif
}


void setup()
{
  if (boot_rapide > 3) boot_rapide=0;  // 0:lent 1:normal 2:rapide 3:très rapide
  if (log_detail > 4) log_detail=4;

  uint32_t t = millis();
  //if (boot_rapide < 2) delay(3000);  // pb de boot_rapide qui est aléatoire au boot


  // Cause reset :
  resetReason0 = (uint8_t) esp_reset_reason();
  Serial.begin(115200);
  if (setenv("TZ", timeZone, 1) != 0)
    Serial.println("[TIME] erreur configuration fuseau horaire");
  else
    tzset();
  #ifdef TEMPORARY_GPIO_PINOUT_TEST
    testBoardGpioPins();
  #endif

  if (log_detail>=2) Serial.printf("milli A: %lu  boot_rapide:%i log_detail:%i\n\r", t, boot_rapide, log_detail);  // 39ms


  // Cause réveil du deep/light_sleep (undefined si pas de reveil deep/light sleep)
  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause(); // 2:ext0(1pin) 3:Ext1(2pins) 7:GPIO 4:Timer
  uint8_t reveil=0;

  /* autre (Type_reveil=0, pas rtc): poweron => chargement nvs_rtc, puis comme timer
      rtc & type_reveil=1; timer  => pas de nvs, lecture temp. si stockage ram =>rien
                                    si envoi => réseau
                                    si 24h => partition log_flash_G
      type_reveil=4; ext1:BTN = nvs complet, demarrage reseau, 1 min.
      rtc & type_reveil=2; ext1:PIR = pas de nvs. si stockage flash => partition logèflash
      rtc & type_reveil=3(inconnu) => lecture_temp
      type_reveil=10 = tj_actif
      */
  if (wakeup_reason)
  {
    reveil = 3;  // inconnu
    if (wakeup_reason == ESP_SLEEP_WAKEUP_TIMER)
    {
      reveil = 1;
    }
    else if (wakeup_reason == ESP_SLEEP_WAKEUP_EXT0   || wakeup_reason == ESP_SLEEP_WAKEUP_GPIO || wakeup_reason == ESP_SLEEP_WAKEUP_EXT1 )
    {
      reveil = 4;
      uint64_t wakeup_pins = 0;
      if (wakeup_reason == ESP_SLEEP_WAKEUP_GPIO)
        // ESP32-S3 : pas d'API de statut GPIO wakeup (light sleep), on lit le niveau des broches (réveil niveau haut)
        wakeup_pins = ((uint64_t)digitalRead(PIN_REVEIL) << PIN_REVEIL) | ((uint64_t)digitalRead(PIN_REVEIL2) << PIN_REVEIL2);
      else
        wakeup_pins = esp_sleep_get_ext1_wakeup_status();
      if (log_detail>=3) Serial.printf("wakeup_pins: %016llX\n\r", wakeup_pins);
      if (wakeup_pins & (1ULL << PIN_REVEIL)) {
          if (log_detail>=3) Serial.println("Réveil par PIN1");
          force_stay_awake = true; // Réveil par bouton Reveil : on reste éveillé pour l'UART
          wake_up_time = millis() + prolong_veille*1000; // Prolonger si Bouton réveil est appuyé
          if (log_detail>=3) Serial.printf("\n*** RÉVEIL PAR BOUTON : Mode configuration UART actif pour %is ***\n\r", prolong_veille);
      }

      if (wakeup_pins & (1ULL << PIN_REVEIL2)) {
          Serial.println("Réveil par PIN2-PIR");  // PIR
          reveil = 2;
      }
    }
  }
  else
  {
      force_stay_awake = true; // Réveil par Cold reset : on reste eveillé 50 secondes
      wake_up_time = millis() + 50000;
  }

  strncpy(resetREASON0, verbose_reset_reason(resetReason0), sizeof(resetREASON0) - 1);
  resetREASON0[sizeof(resetREASON0) - 1] = '\0'; // Garantit la terminaison null

  // determination si la RTC reste valide (apres un reveil deepsleep)
  //Serial.printf("rtc_magic: %08X\n\r", rtc_magic);
  if (rtc_magic != 0x05343211 )
  {
    // RTC non valide = cold reset
    rtc_valid = 0;
    init_rtc_variables(); // initialisation des variables RTC, la ram normale est mise à 0
    rtc_magic = 0x05343211;
  }
  else
  {
    // RTC valide : hot reset (sortie deepsleep,watchdog, soft reset,..)
    rtc_valid = 1;
  }
  init_ram_variables(); // RTC conservé. initialisation de la ram normale (aléatoire)

  /* autre (Type_reveil=0, pas rtc): poweron => chargement nvs_rtc, puis comme timer
      rtc & type_reveil=1; timer  => pas de nvs, lecture temp. si stockage ram =>rien
                                    si envoi => réseau
                                    si 24h => partition log_flash_G
      type_reveil=4; ext1:BTN = nvs complet, demarrage reseau, 1 min.
      rtc & type_reveil=2; ext1:PIR = pas de nvs. si stockage flash => partition logèflash
      rtc & type_reveil=3(inconnu) => lecture_temp
      type_reveil=10; tj_actif
      */
  type_reveil=0;       // power_on
  if (reveil==4)  type_reveil=4;  //BTN
  else if (rtc_valid)
  {
    if (reveil==1) type_reveil=1; // Timer 15 min
    else if (reveil==2) type_reveil=2; // PIR
    else type_reveil=3;           // inconnu-watchdog-Exception
  }
  #ifndef ESP_VEILLE  // toujours actif
    type_reveil = 10;  // power on, toujours actif
  #endif

  // Optimisation processeur : autorise le processeur à s'arrêter si inactif
  /*esp_pm_config_esp32_t pm_config = {
      .max_freq_mhz = 80,
      .min_freq_mhz = 10,
      .light_sleep_enable = true
  };
  esp_pm_configure(&pm_config);*/

  // Optimisation consommation : arrêt Bluetooth
  //btStop();

  //source_reveil=esp_sleep_get_wakeup_cause();

  // Délai de stabilisation pour éviter les conflits UART/WiFi
  //delay(500);

  #ifndef ESP_VEILLE  // tj actif
    esp_log_level_set("*", ESP_LOG_WARN);  // niveau minimum   - ESP_LOG_INFO  ou rien
    esp_log_level_set("HTTPClient", ESP_LOG_WARN);
    esp_log_level_set("NetworkManager", ESP_LOG_WARN);
    esp_log_level_set("NetworkClient", ESP_LOG_WARN);

    esp_log_set_vprintf(&myLogPrinter);  // redirige les log vers ma fonction

    if (log_detail>=3) printMemoryStatus();

    checkPartitions();
  #endif

  //  -------  Initialisation Watchdog --------------

  #ifdef WatchDog
    esp_task_wdt_deinit();
    esp_task_wdt_config_t wdt_config = {
      .timeout_ms = WDT_TIMEOUT * 1000,                 // Converting ms
      .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,  // Bitmask of all cores, https://github.com/espressif/esp-idf/blob/v5.2.2/examples/system/task_watchdog/main/task_watchdog_example_main.c
      .trigger_panic = true                             // Enable panic to restart ESP32
    };
    esp_err_t ESP32_WDT_ERROR = esp_task_wdt_init(&wdt_config);
    //Serial.println("WAtchdog : " + String(esp_err_to_name(ESP32_WDT_ERROR)));
    //enableLoopWDT();  // active le reset-watchdog pour loop - inutile
    esp_err_t status = esp_task_wdt_add(NULL);  //add current thread to WDT watch
    //Serial.printf("enreg wdt loop : %i\n\r", status);
    delay(1000);
    esp_task_wdt_reset();  // setup
    //Serial.println("reset watchdog debut setup");
    delay(10);
  #endif

  for (uint8_t k=0; k<5; k++)  num_err_queue[k]=0;

  cpt_securite = 0;
  #ifdef Sans_securite
    cpt_securite = 10;
  #endif

  if (log_detail>=3) Serial.printf("milli E: %lu\n\r", millis());

  if (log_detail>=2) Serial.printf("**** Initialisation - reset: %s  type_rev:%i Sleep:%i rtc:%i\n\r",resetREASON0, type_reveil, wakeup_reason, rtc_valid );

  My_statut = 3; // initialisation du statut du node
  #ifdef ESP_VEILLE
    My_statut = 1;
  #endif

  setup_0();   //  --- valeur initiales des PIN et graphiques

  // ---------  Configuration des PIN Entrees/sorties       -------------------------------

  // Create this timer before attaching the GPIO interrupts. A GPIO transition
  // during setup must not submit a command with a null timer handle.
  debounceTimer = xTimerCreate("debounce", pdMS_TO_TICKS(DEBOUNCE_INTERVAL), pdFALSE, 0, debounceCallback);
  if (debounceTimer == NULL)  Serial.println("Erreur : timer debounceTimer non créé !");



  for (uint8_t i=0; i<BTN_COUNT; i++)
  {
    lastButtonState[i] = HIGH;  // États précédents
    stableButtonState[i] = HIGH; // États stables validés
    pressCounter[i] = 0; // Compteurs de validation
    pinMode(BTN_PIN[i], INPUT_PULLUP);  // Configurer les boutons en entrée avec pull-up interne
    attachInterrupt(digitalPinToInterrupt(BTN_PIN[i]), onButtonInterrupt, CHANGE);  // Déclencher l'interruption sur changement d'état
  }


  //if (type_reveil>=4) // bouton ou toujours actif
  {
    // ---------  Creation des taches et des queues -------------------

    // Création de la queue sequenceur (stocke max 10 événements de type int)
    eventQueue = xQueueCreate(50, sizeof(systeme_eve_t));
    if (eventQueue == NULL) Serial.println("[INIT] erreur creation eventQueue");

    // Test réseau et reconnexion limitée à deux tentatives par interruption.
     TestReseauTimer = xTimerCreate(
        "TestReseauTimer",
        pdMS_TO_TICKS(PERIODE_TEST_RESEAU * 60 * 1000),
        pdTRUE,
        NULL,
        testReseauTimerCallback);
    if (TestReseauTimer == NULL) {
      Serial.printf("[RESEAU] ERREUR: impossible de creer TestReseauTimer\n\r");
    }

    // création de la queue de reception des message uart
    QueueUart = xQueueCreate(20, sizeof(St_Message_t));

#ifdef STM32
    Serial1.begin(115200, SERIAL_8N1, PIN_RXSTM, PIN_TXSTM);
    QueueUart1 = xQueueCreate(20, sizeof(St_Message_t));
    if (QueueUart1 == NULL)
      Serial.println("[INIT] erreur creation QueueUart1");
#endif

    // création de la queue de reception des messages ESP-NOW
    QueueEspNow = xQueueCreate(4, sizeof(EspNowRecvMsg_t));

    // Initialisation des mutex du buffer RTC d'envoi ESP-NOW
    if (!ensure_gateway_queue())
      Serial.println("Erreur : mutex du buffer d'envoi ESP-NOW non créé !");
    for (uint8_t node = 0; node < NB_NODES; ++node)
    {
      gatewayQueueTimer[node] = xTimerCreate(
          "GatewayQueue", pdMS_TO_TICKS(100), pdFALSE,
          reinterpret_cast<void *>(static_cast<uintptr_t>(node)),
          vTimerGatewayQueueCallback);
      if (gatewayQueueTimer[node] == NULL)
        Serial.printf("Erreur : timer gatewayQueueTimer[%u] non créé !\n\r", node);
    }

    // Création de la tâche FreeRTOS
    //xTaskCreatePinnedToCore (taskHandler, "TaskHandler", 4096, NULL, 1, &taskHandle,0);
    if (xTaskCreate (taskHandler, "TaskHandler", 8192, NULL, 1, &taskHandle) != pdPASS)
      Serial.println("[INIT] erreur creation TaskHandler");

    xTaskCreate(uartTask, "UARTTask", 8192, NULL, 3, NULL);  // priorité 3 plus élevée pour éviter les interruptions WiFi

    #ifdef STM32
      if ((QueueUart1 != NULL) &&
          (xTaskCreate(uart1Task, "UART1Task", 8192, NULL, 3, NULL) != pdPASS))
        Serial.println("[INIT] erreur creation UART1Task");
    #endif


    // ------   Initialisation MODBUS       --------------

    // https://www.modbustools.com/download.html
    #ifdef MODBUS
    //gpio_reset_pin((gpio_num_t)MAX485_RE_NEG);
    //gpio_reset_pin((gpio_num_t)MAX485_DE);
      pinMode(MAX485_RE_NEG, OUTPUT);
      pinMode(MAX485_DE, OUTPUT);
      // Init in receive mode
      digitalWrite(MAX485_RE_NEG, 0);
      digitalWrite(MAX485_DE, 0);

      // Transmission mode: MODBUS-RTU, Baud rate: 9600bps, Data bits: 8, Stop bit: 1, Check bit: no
      Serial1.begin(MODBUS_SPEED, MODBUS_PARITY, PIN_RXModbus, PIN_TXModbus);  //Baudrate: 19200  Data bits: 8  Stop bits: 2  Parity: 0 (NONE)


      // Modbus:Slave address: the factory default is 01H (set according to the need, 00H to FCH)
      node.begin(1, Serial1);
      node.preTransmission(preTransmission);
      node.postTransmission(postTransmission);
    #endif  // MODBUS

  }

  // ------  NVS Eeprom  ---------------------

  // lecture nvs : 9 millisecondes pour 37 paramètres
  preferences_nvs.begin("NVS_App", false);
  savePreviousFunctionDuration();

  // incrémentation nb de reset en nvs
  nb_reset = preferences_nvs.getUShort("nb_reset", 0);
  nb_reset++;
  preferences_nvs.putUShort("nb_reset", nb_reset);


  if (!rtc_valid) // si rtc non valide (cold reset) => lecture de tous les paramètres nvs
  {
    if (log_detail>=4) Serial.printf("NVS : nb de parametres : %d\n\r", PARAMS_COUNT);
    // lecture de tous les paramètres nvs uint8_t, uint16_t, uint32_t(IP) et string
    for (size_t i = 0; i < PARAMS_COUNT; ++i)
    {
      nvs_read(PARAMS[i]);
      if (PARAMS[i].order==1)  // log_detail
      {
          apply_log_detail(log_detail);
          if (log_detail>=4) Serial.printf("log_detail:%i\n\r", log_detail);
      }
      if (PARAMS[i].order==61) // adresse Mac Gateway
      {
        if (!parseMacString(mac_gw_str, mac_gw))
        {
          Serial.println("MAC Serveur invalide");
        }
        else
        {
          if (log_detail>=3) Serial.printf("MAC Serveur valide : %X:%X:%X:%X:%X:%X\n\r", mac_gw[0], mac_gw[1], mac_gw[2], mac_gw[3], mac_gw[4], mac_gw[5]);
        }
      }
    }
    //log_detail=4;
    //apply_log_detail(log_detail);
  }
  else  // vérification de cohérence des parametres nvs
  {
    for (size_t i = 0; i < PARAMS_COUNT; ++i) {
      verif_read(PARAMS[i]);
    }
  }


  #ifdef NO_RESEAU
    mode_reseau=0;
  #endif

  uint8_t err_ip=0;
  if (!nom_routeur[0]) {
    err_ip=1;
    Serial.println("pas de routeur");
  }

  if ((!local_ip[0]) || (!gateway[0]))  err_ip=1;
  if ((!subnet[0]) || (!primaryDNS[0]) || (!secondaryDNS[0]))  err_ip=1;

  if (err_ip) {
    mode_reseau=11;  // si une info manquante => activation en Access_point
    Serial.printf("Err=>activ access point %d %d %d %d %d\n\r", local_ip[0], gateway[0], subnet[0], primaryDNS[0], secondaryDNS[0]);
  }
  #ifdef Wifi_AP
    mode_reseau=11;
  #endif


  if ((type_reveil>=3) || (!type_reveil))
  {
    if (type_reveil>=3)
    {
    }

    // lecture du Bouton BTN0 : si actif pendant 1 secondes => Wifi_AP
    /*int buttonState = digitalRead(BTN_PIN[0]);
    if (!buttonState)
    {
      delay(1000);
      Serial.println("Test appui long BTN0 pour Wifi_AP");
      buttonState = digitalRead(BTN_PIN[0]);
      if (!buttonState)
      {
        Serial.println("Appui BTN0 => Wifi_AP");
        mode_reseau=11;
      }
    }*/
  }
  if (log_detail>=2) Serial.printf("milli F: %lu\n\r", millis());

  setup_1();  // --------------   initialisation sonde temperature--10ms----------

  if (log_detail>=3) Serial.printf("milli G: %lu\n\r", millis());

  if (setup_appli())  // la suite n'est faite que si setup_appli renvoie 1
  {

    if (log_detail>=4) Serial.printf("milli G2: %lu\n\r", millis());

    // -------------- partition "log_flash" custom  pour Write-log -------------------

    logPartition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x99, "log_flash");


    if (!logPartition) {
      Serial.println("Partition 'log_flash' non trouvee !");
      log_err=1;
    }
    else
    {
      log_err=0; // ok
      if (log_detail>=4)
      {
        Serial.println("Partition 'log_flash' trouvee.");
        delay(500 + random(1, 1001) );
      }

      if (boot_rapide < 3) 
      {
        //#ifdef SDCARD // heure et SDcard non encore initialisés
        //  write_log_SD("Reset raison:%i rtc:%i wakeup:%i", resetReason0, rtc_valid, wakeup_reason);
        //#else
          writeLog('R', resetReason0, rtc_valid, wakeup_reason, "Reset"); // 120 millis
        //#endif
      }
      if (boot_rapide < 2) delay(500);

      if (log_detail>=4)
      {
        readLastLogsBinary((uint8_t*)buffer_dmp, 10);
        delay(200);
      }
    }

    if (log_detail>=3) Serial.printf("milli G3: %lu\n\r", millis());

    #ifdef PARTITION_G
      // Recherche de la partition "log_flashG" custom
      logPartitionG = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x98, "log_flashG");

      if (!logPartitionG) {
        Serial.println("Partition 'log_flash_G' non trouvee !");
        log_errG=1;
      }
      else
      {
        log_errG=0;
        if (log_detail>=4) Serial.println("Partition 'log_flash_G' trouvee.");
      }
    #endif
    if (log_detail>=2) Serial.printf("milli H: %lu\n\r", millis());

    // -------------   Configuration des timers FreeRTOS (max 49 jours)   --------------------

    // Timer à l'initialisation pour masquer 10 secondes  init heure, puis 30 sec
    xTimer_Init= xTimerCreate ("Init", (uint32_t)attente_init*(1000/portTICK_PERIOD_MS), pdTRUE, (void *) 0, vTimerInitCallback);
    if (xTimer_Init == NULL)  Serial.println("Erreur : timer xTimer_Init non cree !");

    // Timer à l'initialisation pour masquer 5 secondes  les entrees
    xTimer_Masq= xTimerCreate ("Masq", (uint32_t)5*(1000/portTICK_PERIOD_MS), pdFALSE, (void *) 0, vTimerMasqCallback);
    if (xTimer_Masq == NULL)  Serial.println("Erreur : timer xTimer_Masq non cree !");

    // Timer conservé, non démarré; réservé à un usage ultérieur.
    xTimer_3min= xTimerCreate ("3min", (uint32_t)9*60*(1000/portTICK_PERIOD_MS), pdTRUE, (void *) 0, vTimer3minCallback);
    if (xTimer_3min == NULL)  Serial.println("Erreur : timer xTimer_3min non cree !");

    // Timer chaque 24heures
    xTimer_24H= xTimerCreate ("24H", (uint32_t)24*60*60*(1000/portTICK_PERIOD_MS), pdTRUE, (void *) 0, vTimer24HCallback);
    if (xTimer_24H == NULL)  Serial.println("Erreur : timer xTimer_24h non cree !");



    // Timer cycle : lecture temp exterieur par internet
    uint16_t perio = periode_cycle*60;  // minutes -> secondes
    if (mode_rapide==12) perio = periode_cycle;   // en secondes
    xTimer_Cycle= xTimerCreate ("Cycle", (uint32_t)perio*(1000/portTICK_PERIOD_MS), pdTRUE, (void *) 0, vTimerCycleCallback);
    if (xTimer_Cycle == NULL)  Serial.println("Erreur : timer xTimer_cycle non cree !");


    // Timer de Délai pour fin de modifs autorisée (securité) : 15 minutes
    xTimer_Securite= xTimerCreate ("Securite",15*60*(1000/portTICK_PERIOD_MS), pdFALSE, (void *) 0, vTimerSecuriteCallback);
    if (xTimer_Securite == NULL)  Serial.println("Erreur : timer xTimer_Securite non cree !");

    // Timer de Délai pour websocket
    xTimer_Websocket= xTimerCreate ("Websocket", (uint32_t)DelaiWebsocket*(1000/portTICK_PERIOD_MS), pdTRUE, (void *) 0, vTimerWebsocketCallback);
    if (xTimer_Websocket == NULL)  Serial.println("Erreur : timer xTimer_Websocket non cree !");

    // Timer de Délai pour watchdog : 13 sec
    xTimer_Watchdog= xTimerCreate ("Watchdog", (uint32_t)WDT_TIMEOUT*(300/portTICK_PERIOD_MS), pdTRUE, (void *) 0, vTimerWatchdogCallback);
    if (xTimer_Watchdog == NULL)  Serial.println("Erreur : timer xTimer_Watchdog non cree !");

        // Timer de Délai pour watchdog : 13 sec
    xTimer_ReveilPeriodique= xTimerCreate ("VeillePer", (uint32_t)(1000/portTICK_PERIOD_MS), pdTRUE, (void *) 0, vTimerRevPerCallback);
    if (xTimer_ReveilPeriodique == NULL)  Serial.println("Erreur : timer xTimer_Reveil Periodique non cree !");



    #ifdef WatchDog
      esp_task_wdt_reset();
      Serial.println("reset watchdog milieu setup");
      delay(10);  // Important de mettre au moins 1ms
      xTimerStart(xTimer_Watchdog,100);
    #endif

    if (log_detail>=2) Serial.printf("milli I: %lu\n\r", millis());

    if (xTimerStart(xTimer_Init,100) != pdPASS)
      Serial.println("[INIT] erreur demarrage xTimer_Init");
    xTimerStart(xTimer_24H,100);
    xTimerStart(xTimer_Masq,100); // 5 sec pour fin masquage entrees
    xTimerStart(xTimer_Cycle,100); // 20ms

    if (!reveil_periodique>=10 && reveil_periodique <=600)  // periode entre 10 secondes et 10 minutes
    {
        xTimerChangePeriod(xTimer_ReveilPeriodique, reveil_periodique*(1000/portTICK_PERIOD_MS),100);
        xTimerStart(xTimer_ReveilPeriodique,100); // 20ms
    }

    //xTimerStart(xTimer_Compresseur,100);

    if (boot_rapide < 3) delay(1000); // Attente 1 sec pour que les boutons se stabilisent

    if (log_detail>=2) Serial.printf("milli J: %lu\n\r", millis());

    // Reset du watchdog avant de démarrer le réseau
    #ifdef WatchDog
      esp_task_wdt_reset();
    #endif
    //vTaskDelay(4000 / portTICK_PERIOD_MS); // Attente 4 sec pour que les boutons se stabilisent

    if (websocket_on==2)
    {
      xTimerStart(xTimer_Websocket,100);
    }

    #ifdef SDCARD
      if (!sd_init())
      {
        sdcard_ok = 1;
        init_capt_from_sd();
        lecture_liste_detection();
      }  // 50ms
    #endif

    if (log_detail>=2) Serial.printf("milli J1: %lu\n\r", millis());

    #ifdef CAMERA
    //vTaskDelay(val_test / portTICK_PERIOD_MS); // Attente 100ms avant setup camera
    if (!setup_camera()) camera_ok=1;  //480ms
    #endif

    if (log_detail>=2) Serial.printf("milli J2: %lu\n\r", millis());

    uint16_t Cpu_freq = getCpuFrequencyMhz();
    setCpuFrequencyMhz(vit_cpu);
    if (log_detail>=3) Serial.printf("CPU Freq: avant:%i  apres:%u\n\r", Cpu_freq, (unsigned int)getCpuFrequencyMhz());

    networkEventGroup = xEventGroupCreate();
    if (networkEventGroup == NULL)
      Serial.println("[RESEAU] ERREUR: impossible de créer le groupe d'événements réseau.");

    //lancement tâche parallèle pour initialisation réseau
    TaskHandle_t networkTaskHandle = NULL;
    BaseType_t networkTaskResult = xTaskCreate(
        networkInitTask, "NetworkInit", 8192, NULL, 1, &networkTaskHandle);
    if (networkTaskResult != pdPASS)
    {
      Serial.println("[RESEAU] ERREUR: tâche réseau non créée; initialisation synchrone de secours.");
      initializeNetworkAndServices();
    }
  }

  if (log_detail>=2) Serial.printf("fin setup: %i ms\n\r", millis());
  #ifdef SDCARD
    write_log_SD("RESET  raison:%i reveil:%i rtc:%i wakeup:%i prec_reset:%ih rapide:%i log_detail:%i time:%i",
       resetReason0, type_reveil,rtc_valid, wakeup_reason,  boot_rapide, duree_prec_fct/60, log_detail, init_time);
  #endif

  #ifdef WATCHDOG
    esp_task_wdt_delete(NULL); // desinscription de la tache setup/loop de la surveillance watchdog : permet d'éviter le reset_wdt dans la tache loop
  #endif

  debut_appli();

}

static void networkInitTask(void *parameter)
{
  (void)parameter;
  #ifdef WatchDog
    esp_task_wdt_add(NULL);
  #endif

  initializeNetworkAndServices();

  #ifdef WatchDog
    esp_task_wdt_reset();
    esp_task_wdt_delete(NULL);
  #endif
  vTaskDelete(NULL);
}

static void initializeNetworkAndServices()
{
  bool networkAvailable = false;

  if (log_detail>=4) Serial.printf("mode reseau avant wifi:%i\n\r", mode_reseau);

  #ifndef NO_RESEAU
    #ifdef MODE_Wifi
      #ifdef DEBUG
        mode_reseau=13;
      #endif

      if (log_detail>=3) Serial.printf("reseau:%i\n\r", mode_reseau);

      if ((mode_reseau==11) || (mode_reseau==12))
      {
        WiFi.setAutoReconnect(false);
        WiFi.mode(WIFI_AP_STA);
        Serial.printf("lancement mode access point:%i au 192.168.254.1\n\r", mode_reseau);
        if (!WiFi.softAP(ssid_AP, password_AP))
          Serial.println("[RESEAU] ERREUR: démarrage du point d'accès impossible.");
        WiFi.softAPConfig(local_ip_AP, gateway_AP, subnet_AP);
        Serial.println(" Starting AP Wifi Web server " + String(ARDUINO_BOARD));
        etat_connect_ethernet = 1;
      }
      else
      {
        wifiNetworkMonitoringEnabled = true;
        wifiReconnectsRemaining = 2;
        #ifdef DEBUG
          storeIPAddress(local_ip, Slocal_ip);
          storeIPAddress(gateway, Sgateway);
          storeIPAddress(subnet, Ssubnet);
          storeIPAddress(primaryDNS, SprimaryDNS);
          storeIPAddress(secondaryDNS, SsecondaryDNS);

          strncpy(nom_routeur, ssid, sizeof(nom_routeur) - 1);
          nom_routeur[sizeof(nom_routeur) - 1] = '\0';
          strncpy(mdp_routeur, password, sizeof(mdp_routeur) - 1);
          mdp_routeur[sizeof(mdp_routeur) - 1] = '\0';
        #endif

        if (log_detail>=2) Serial.printf("milli J3: %lu\n\r", millis());
        uint8_t wifiResult = boot_rapide > 2
            ? connectWiFiRapide()
            : connectWiFiWithDiagnostic();

        if (wifiResult == 0 && WiFi.status() == WL_CONNECTED)
        {
          networkAvailable = true;
          etat_connect_ethernet = 2;
          eth_connected = true;
        }
        else
        {
          etat_connect_ethernet = 0;
          eth_connected = false;
          WiFi.setAutoReconnect(false);
          WiFi.disconnect(false, false);
          Serial.printf("[RESEAU] Wi-Fi indisponible après le délai limité; arrêt des tentatives (status=%d). Les fichiers resteront sur la carte SD.\n\r",
                        (int)WiFi.status());
        }
        if (log_detail>=4) Serial.printf("milli J4: %lu\n\r", millis());
      }
    #else
      Serial.print("\nStarting AdvancedWebServer on " + String(ARDUINO_BOARD));
      Network.onEvent(onEvent);
      ETH.begin();
      ETH.config(myIP, myGW, mySN, myDNS);
      vTaskDelay(pdMS_TO_TICKS(1000));

      if (eth_connected)
      {
        Serial.println("Connecté Ethernet");
        etat_connect_ethernet = 2;
        networkAvailable = true;
      }
      else
      {
        Serial.println("pas connecté Ethernet");
      }

      Serial.print(F("HTTP EthernetWebServer is @ IP : "));
      Serial.println(ETH.localIP());
    #endif

    if (networkAvailable && init_time != 4)
    {
      sntp_set_time_sync_notification_cb(sntpTimeSyncCallback);
      configTzTime(timeZone, ntpServer);
    }

    if (log_detail>=3)Serial.printf("[HTTP] initial server.begin t=%lu heap=%u WiFi=%d\n\r",
                  (unsigned long)millis(),
                  (unsigned)ESP.getFreeHeap(),
                  (int)WiFi.status());
    setupRoutes();
    server.begin();
    if (wifiNetworkMonitoringEnabled)
      startTestReseauTimer();
    if (log_detail>=3) Serial.printf("[HTTP] initial server started t=%lu ip=%s heap=%u\n\r",
                  (unsigned long)millis(),
                  WiFi.localIP().toString().c_str(),
                  (unsigned)ESP.getFreeHeap());

    if (log_detail>=2) Serial.printf("milli L: %lu\n\r", millis());
  #endif

  if (log_detail>=3) printMemoryStatus();
  if (boot_rapide < 1) vTaskDelay(pdMS_TO_TICKS(100));

  #ifdef WatchDog
    esp_task_wdt_reset();
  #endif

  if (log_detail>=4) printMemoryStatus();
  setup_2();
  if (log_detail>=2) Serial.printf("milli M: %lu\n\r", millis());

  #ifdef OTA
    ArduinoOTA.setHostname("ESP32_Tempa");
    ArduinoOTA.setPassword("Corail2025");

    ArduinoOTA.onStart([]() {
      String type;
      if (ArduinoOTA.getCommand() == U_FLASH) type = "sketch";
      else type = "filesystem";
      Serial.println("Mise à jour OTA: " + type);
    });

    ArduinoOTA.onEnd([]() {
      Serial.println("\nFin");
    });

    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
      Serial.printf("Progression: %u%%\r", (progress / (total / 100)));
    });

    ArduinoOTA.onError([](ota_error_t error) {
      Serial.printf("Erreur[%u]: ", error);
      if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
      else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
      else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
      else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
      else if (error == OTA_END_ERROR) Serial.println("End Failed");
    });

    ArduinoOTA.begin();
    if (boot_rapide < 2)
    {
      if (log_detail>=3) Serial.println("Fenetre OTA 5 secondes...");
      unsigned long start = millis();
      while (millis() - start < 5000)
      {
        ArduinoOTA.handle();
        vTaskDelay(pdMS_TO_TICKS(10));
      }
    }
  #endif

  setup_3();

  if (networkAvailable && networkEventGroup != NULL)
    xEventGroupSetBits(networkEventGroup, NETWORK_READY_BIT);

  network_available = networkAvailable;
  network_init_complete = true;
  #ifdef CAMERA
  systeme_eve_t event = { EVENT_NETWORK_INIT_DONE, 0 };
  if (eventQueue == NULL || xQueueSend(eventQueue, &event, 0) != pdTRUE)
    Serial.println("[RESEAU] ERREUR: impossible de notifier le séquenceur de la fin d'initialisation réseau.");
  #endif
}

uint8_t parseMacString(const char* str, uint8_t mac[6])
{
  if (str == nullptr || mac == nullptr) {
    return false;
  }

  unsigned int v[6];

  if (sscanf(str, "%x:%x:%x:%x:%x:%x",
             &v[0], &v[1], &v[2],
             &v[3], &v[4], &v[5]) != 6) {
    return false;
  }

  for (int i = 0; i < 6; ++i) {
    if (v[i] > 0xFF) {
      return false;
    }
    mac[i] = static_cast<uint8_t>(v[i]);
  }

  return true;
}

void heartBeatPrint()
{
  static int num = 1;

  Serial.print(F("."));

  if (num == 80) {
    Serial.println();
    num = 1;
  } else if (num++ % 10 == 0) {
    Serial.print(F(" "));
  }
}




//************ lecture de l'heure sur ESP32 ************************************
uint8_t lectureHeure() {
  if (!getLocalTime(&timeinfo,2000)) {
    Serial.println("erreur lecture date_heure");
    return 1; // ou gestion d'erreur
  }

  //time_t now = time(nullptr);
  //timeinfo = localtime(&now);
  hr = timeinfo.tm_hour;
  mn = timeinfo.tm_min;
  sd = timeinfo.tm_sec;
  snprintf(heure_string, sizeof(heure_string), "\"%.2d:%.2d:%.2d\"", hr, mn, sd);
  heure = hr + (float)mn / 60 + (float)sd / 3600;
  int nb_annees = timeinfo.tm_year + 1900 - 2020;
  date_ac = timeinfo.tm_yday + 365 * nb_annees + (nb_annees + 3) / 4;  // Nombre de jours depuis le 1/1/2020
  //Serial.println(heure_string);
  last_remote_heure_time = millis();
  return 0;
}




// Activation du Light Sleep
//Serial.println("Passage en Light Sleep...");
//esp_light_sleep_start();


void sauve_nvs_8bytes(uint8_t *tableau, char *titre) {
  Serial.print("sauve_nvs_tab:");
  if (!tableau) return;
  Serial.println(*tableau);
  // transfert dans un tableau temporaire
  // compte longueur :
  uint8_t sizeN;
  char buffer[NB_Val_Graph];  // prepare a buffer for the data
  // sonde autonome :
  for (sizeN = 0; sizeN < NB_Val_Graph; sizeN++) {
    if (*(tableau + sizeN))
      buffer[sizeN] = *(tableau + sizeN);
    else
      break;
  }
  preferences_nvs.putBytes(titre, buffer, sizeN);
}

void sauve_nvs_16bytes(uint16_t *tableau, char *titre) {
  Serial.print("sauve_nvs_tab:");
  if (!tableau) return;
  Serial.println(*tableau);
  // transfert dans un tableau temporaire
  // compte longueur :
  uint8_t sizeN;
  char buffer[NB_Val_Graph * 2];  // prepare a buffer for the data
  // sonde autonome :
  for (sizeN = 0; sizeN < NB_Val_Graph; sizeN++) {
    if (*(tableau + sizeN)) {
      buffer[sizeN * 2] = (*(tableau + sizeN)) >> 8;
      buffer[sizeN * 2 + 1] = (*(tableau + sizeN)) & 0xFF;
      Serial.print("sauve ");
      Serial.print(sizeN, DEC);
      Serial.print(":");
      Serial.println(*(tableau + sizeN), DEC);
    } else
      break;
  }
  preferences_nvs.putBytes(titre, buffer, sizeN * 2);
}

// fonction à robustifier car le buffer[BufLen] est affecté dans la pile ce qui peut poser problème si c'est supérieur à 200 octets
void load_nvs_8bytes(uint8_t *tableau, char *titre) {
  size_t BufLen = preferences_nvs.getBytesLength(titre);
  Serial.print(titre);
  Serial.print(":Size:");
  Serial.println(BufLen);
  if ((BufLen) && (BufLen <= NB_Val_Graph))  // si dif 0  => load tableau blob sonde 0
  {
    char buffer[BufLen];  // prepare a buffer for the data
    preferences_nvs.getBytes(titre, buffer, BufLen);
    // transfert dans tableau
    uint8_t i;
    for (i = 0; i < (BufLen); i++)
      *(tableau + i) = buffer[i];
  }
}

void load_nvs_16bytes(uint16_t *tableau, char *titre) {
  size_t BufLen = preferences_nvs.getBytesLength(titre);
  /*Serial.print(titre);
  Serial.print(":Size:");
  Serial.println(BufLen);*/
  if ((BufLen) && (BufLen <= NB_Val_Graph * 2))  // si dif 0  => load tableau blob sonde 0
  {
    char buffer[BufLen];  // prepare a buffer for the data
    preferences_nvs.getBytes(titre, buffer, BufLen);
    // transfert dans tableau
    uint8_t i;
    for (i = 0; i < (BufLen / 2); i++) {
      *(tableau + 2 * i) = ((uint16_t)(buffer[2 * i]) << 8) + buffer[2 * i + 1];
      Serial.print("buff ");
      Serial.print(i, DEC);
      Serial.print(":");
      Serial.println(*(tableau + 2 * i), DEC);
    }
  }
}

void log_erreur(uint8_t code, uint8_t valeur, uint8_t val2)  // Code:1:Tint, 2:Text, 3:TPac
{
  Serial.printf("erreur:%i:%i\n\r", code, valeur);
  uint8_t i;
  for (i = Nb_erreurs - 1; i; i--) {
    erreur_code[i] = erreur_code[i - 1];
    erreur_valeur[i] = erreur_valeur[i - 1];
    erreur_val2[i] = erreur_val2[i - 1];
    erreur_jour[i] = erreur_jour[i - 1];
    erreur_heure[i] = erreur_heure[i - 1];
    erreur_minute[i] = erreur_minute[i - 1];
  }
  erreur_code[0] = code;
  erreur_valeur[0] = valeur;
  erreur_val2[0] = val2;
  getLocalTime(&timeinfo, 400);
  delay(50);
  erreur_jour[0] = timeinfo.tm_mday;
  erreur_heure[0] = timeinfo.tm_hour;
  erreur_minute[0] = timeinfo.tm_min;

  Serial.printf("date de l'erreur:%i:%i:%i\n\r", timeinfo.tm_mday, timeinfo.tm_hour, timeinfo.tm_min);
  delay(100);

  if (code >3)  
  {
    #ifdef SDCARD
      write_log_SD("Erreur : Code:%i val1:%i val2:%i", code, valeur, val2);
    #else
      writeLog('E', code, valeur, val2, "Err"); // pas de write pour Tint, Text, Heure
    #endif
  }
}

void printHexByte(byte b) {
  Serial.print((b >> 4) & 0xF, HEX);
  Serial.print(b & 0xF, HEX);
  Serial.print(' ');
}

uint8_t read_modbus(uint8_t param, int16_t *valeur)  // lecture des input register - commence à 0x3000 - 2 octets
{

  uint8_t result = 0;  // ok
  *valeur=12;

  //Serial.printf(".");
  //Serial.printf("lectmodbus param:%i\n\r", param);
  //vTaskDelay(100/ portTICK_PERIOD_MS);
#ifdef MODBUS
  uint8_t lg = 1;
  ModReadBuffer[0] = 0;
  //result = node.readHoldingRegisters( param, lg); 224=ku8MBInvalidSlaveID
  result = node.readInputRegisters(param, lg);
  //Serial.printf("read result = %i param=%i\n\r", result, param);
  vTaskDelay(30/ portTICK_PERIOD_MS);

  // do something with data if read is successful
  if (result == node.ku8MBSuccess) {
    for (uint8_t j = 0; j < lg; j++) {
      ModReadBuffer[j] = node.getResponseBuffer(j);
      //printHexByte(ModReadBuffer[j]);
    }
    //Serial.print("\n\r");
  vTaskDelay(30/ portTICK_PERIOD_MS);
  }
  *valeur = ModReadBuffer[0];

#endif //MODBUS
  return result;
}

/* Format réponse :
  B0 : adresse node
  B1 : code fonction
  B2 : longueur en octets
  B3 à BX : données
  2 Bytes:CRC
  */

uint8_t save_modbus(uint16_t param, uint16_t valeur) {
  // registre 0, valeur:2
  uint8_t result = 0;
#ifdef MODBUS
  result = node.writeSingleRegister(param, valeur);
  Serial.printf("write result = %i par=%i val=%i\r\n\r", result, param, valeur);

#endif
  return result;
}

#ifdef MODBUS
void preTransmission() {
  digitalWrite(MAX485_RE_NEG, 1);
  digitalWrite(MAX485_DE, 1);
}

void postTransmission() {
  digitalWrite(MAX485_RE_NEG, 0);
  digitalWrite(MAX485_DE, 0);
}
#endif


void onMessageCallback(WebsocketsMessage message) {
  Serial.println("📩 Message reçu du WebSocket VPS : " + message.data());

  isWebSocketConnected = true;

  // Créer un document JSON pour analyser le message
  JsonDocument doc;


  // Parser le message JSON
  DeserializationError error = deserializeJson(doc, message.data());

  // Vérifier si l'analyse a réussi
  if (error) {
    Serial.print("Erreur de parsing JSON:");
    Serial.println(error.c_str());
    return;
  }

  const char* action = doc["action"];
  const char* reqId = doc["_reqId"];  // Récupère l'ID de la requête
  Serial.print("Action : ");
  Serial.println(action);

  uint8_t res = 1;

  if (!strncmp(action, "pong",5)) {
    // pong recu
  }

  else if (!strncmp(action, "favicon",8)) {
    // demande favicon
    String encoded = base64::encode(favicon, sizeof(favicon));
    JsonDocument responseDoc;
    responseDoc["_reqId"] = reqId;
    responseDoc["response"] = encoded;
    String out;
    serializeJson(responseDoc, out);
    wsClient.send(out);
  }

  else if (!strncmp(action, "verif",6)) {
    JsonDocument responseDoc;
    responseDoc["_reqId"] = reqId;
    responseDoc["response"] = "OK";
    String out;
    serializeJson(responseDoc, out);
    wsClient.send(out);
  }

  else if (!strncmp(action, "GetPage",8))  {
    // Récupération de la page web
    int totalLength = strlen(index_html);
    int chunk_size = 300;
    for (int i = 0; i < totalLength;) {
      String chunk;
      int endIdx = i + chunk_size;
      if (endIdx > totalLength) endIdx = totalLength;
      while ((endIdx > i) &&  ((index_html[endIdx] & 0xC0) == 0x80)) endIdx--; // UTF-8

      if (endIdx > i) {
        if (i == 0)
          chunk = "HTM1" + String(index_html).substring(i, endIdx);
        else
          chunk = "HTML" + String(index_html).substring(i, endIdx);

        wsClient.send(chunk);
        i = endIdx;
        delay(10);
      }
    }
    wsClient.send("ENDP");  // Signal de fin
  }

  else if (!strncmp(action, "GetLogs",8)) {
    // Renvoi des logs binaires encodés base64
    int count = 10; // valeur par défaut
    //count = doc["count"].as<int>();
    if (doc["count"]) {
    //if (doc["count"].is<int>()) {
        count = doc["count"].as<int>();
    }
    int maxLogs = MAX_DUMP / LOG_ENTRY_SIZE -3;
    if (count <= 0 || count > maxLogs) count = maxLogs;
    int nbLogs = readLastLogsBinary((uint8_t*)buffer_dmp, count);
    int totalSize = nbLogs * LOG_ENTRY_SIZE;

    String encoded = base64::encode((uint8_t*)buffer_dmp, totalSize);
    JsonDocument responseDoc;
    responseDoc["_reqId"] = reqId;
    responseDoc["response"] = encoded;
    String out;
    serializeJson(responseDoc, out);
    wsClient.send(out);
  }

  else if (!strncmp(action, "status",7)) {
    if (log_detail>=4) printMemoryStatus();
    uint8_t type = doc["type"];
    if (type) type = 1; else type = 0;

    requete_status(buffer_dmp, 1, type);
    delay(100);

    int totalLength = strlen(buffer_dmp);
    for (int i = 0; i < totalLength; i += 300) {
      String chunk;
      if (i)
        chunk = "STAT" + String(buffer_dmp).substring(i, i + 300);
      else
        chunk = "STA1" + String(buffer_dmp).substring(i, i + 300);

      wsClient.send(chunk);
      delay(20);
    }
    wsClient.send("ENDS");  // Signal de fin
  }

  else if ((!strncmp(action, "Set",4)) || (!strncmp(action, "Get",4))) {
    uint8_t type = doc["type"];
    const char* varStr = doc["reg"];
    const char* valStr = doc["val"];

    Serial.print("type: ");
    Serial.println(type);
    Serial.print("Var : ");
    Serial.println(varStr);
    Serial.print("Valeur : ");
    Serial.println(valStr);

    if (strncmp(action, "Set",4) == 0)
    {
      if (varStr != nullptr && valStr != nullptr)   // Gestion d'erreur : chaîne manquante dans JSON
      {
        res = requete_Set(type, varStr, valStr);

        uint8_t res2 = 1;
        float valeur = 0;
        char valeur_S[50] = "";

        if (type < 4) res2 = requete_Get(type, varStr, &valeur);
        else res2 = requete_Get_String(type, varStr, valeur_S);

        JsonDocument responseDoc;
        responseDoc["_reqId"] = reqId;

        if (!res2) {
          if (type == 1) responseDoc["reg"] = varStr;
          if (type == 2) responseDoc["reg"] = "get_reg_value";
          if (type == 3) responseDoc["reg"] = "get-regM-value";
          if (type == 4) responseDoc["reg"] = "get-regT-value";

          if (type < 4) responseDoc["val"] = valeur;
          else responseDoc["val"] = valeur_S;
        } else {
          responseDoc["error"] = "lecture après set impossible";
        }

        String out;
        serializeJson(responseDoc, out);
        Serial.println(out);
        wsClient.send(out);
      }
    }

    if (!strncmp(action, "Get",4)) {
      float valeur = 0;
      char valeur_S[50] = "";

      if (type < 4) res = requete_Get(type, varStr, &valeur);
      else res = requete_Get_String(type, varStr, valeur_S);

      JsonDocument responseDoc;
      responseDoc["_reqId"] = reqId;

      if (!res) {
        if (type == 1) responseDoc["reg"] = varStr;
        if (type == 2) responseDoc["reg"] = "get-reg-value";
        if (type == 3) responseDoc["reg"] = "get-regM-value";
        if (type == 4) responseDoc["reg"] = "get-regT-value";

        if (type < 4) responseDoc["val"] = valeur;
        else responseDoc["val"] = valeur_S;
      }
      else {
        responseDoc["error"] = "erreur lecture";
      }

      String out;
      serializeJson(responseDoc, out);
      Serial.println(out);
      wsClient.send(out);
    }
  }
}

// Fonction pour connecter l'ESP32 au WebSocket VPS
void connectWebSocket()
{
  uint8_t internet_available=0;
  #ifdef MODE_Wifi
    if (WiFi.status() == WL_CONNECTED)  internet_available=1;
  #else
    if (ETH.linkUp()) internet_available=1;
  #endif

  if (internet_available)
  {
    Serial.println("🔗 Connexion au WebSocket du VPS...");
    wsClient.close();
    vTaskDelay(1000/ portTICK_PERIOD_MS);
    if (wsClient.connect(ip_websocket)) {
      Serial.println("✅ Connecté au WebSocket !");
      isWebSocketConnected = true;
      wsClient.send("ID:" + String(id_websocket));
      wsClient.onMessage(onMessageCallback);  // Définition du callback pour les messages reçus
    } else {
      Serial.println("❌ Échec de connexion WebSocket !");
    }
  }
}


uint8_t requete_Set(uint8_t type, const char* param, const char* valStr)
{
  uint8_t res = 1;
  uint8_t res2=1;
  int val = atoi(valStr);
  float valf = atof(valStr);
  uint8_t paramV = atoi(param);

  if (type==2)  // set registre
  {
    res = requete_SetReg(paramV, valf, cpt_securite);
  }
  if (type==3)  // set registre Modbus
  {
  }
  if (type==4)  // set registre texte
  {
    res = requete_Set_String(paramV, valStr);
  }
  if (type==5)  // Action
  {
    res = requete_Set_Action(param, int(valStr));
  }
  // type 1 SET
  if (type==1)  // set variable
  {
    if (cpt_securite) {
      if (strcmp(param, "minute_m") == 0) {
        //Serial.println(&timeinfo, "%A, %B %d %Y %H:%M:%S");
        getLocalTime(&timeinfo,400);
        //Serial.println(&timeinfo, "%A, %B %d %Y %H:%M:%S");
        timeinfo.tm_min = val;
        //Serial.println(&timeinfo, "%A, %B %d %Y %H:%M:%S");
        time_t sec = mktime(&timeinfo);  // make time_t
        //localtime(&sec); // set time
        timeval tv;
        tv.tv_sec = sec;
        tv.tv_usec = 0;
        settimeofday(&tv, NULL);
        getLocalTime(&timeinfo,400);
        Serial.println(&timeinfo, "%A, %B %d %Y %H:%M:%S");
        savePreviousFunctionDuration();
        res = 0;
      }

      else if (strcmp(param, "heure_m") == 0) {
        getLocalTime(&timeinfo,400);
        timeinfo.tm_hour = val - 1;
        const time_t sec = mktime(&timeinfo);  // make time_t
        timeval tv;
        tv.tv_sec = sec;
        tv.tv_usec = 0;
        settimeofday(&tv, NULL);
        getLocalTime(&timeinfo,400);
        Serial.println(&timeinfo, "%A, %B %d %Y %H:%M:%S");
        savePreviousFunctionDuration();
        res = 0;
      }

    }

    if (strcmp(param, "coche_secu") == 0)  // pour activation modif
    {
      res = 0;
      cpt_securite = 0;
      if (val)  // pre-activ_secu
        temps_activ_secu = millis();
    }
    if (strcmp(param, "code_secu") == 0) {
      res = 0;
      unsigned long temps = millis() - temps_activ_secu;
      //#ifdef DEBUG
      Serial.println(temps);
      //#endif
      cpt_securite = 0;
      if ((strcmp(valStr, "Temp2025") == 0) && (temps < 14000) && (temps > 3000))  // entre 3sec et 14sec
      {
        #ifndef Sans_securite
          xTimerStop(xTimer_Securite,100);
          xTimerChangePeriod(xTimer_Securite,(uint32_t)15*60*(1000/portTICK_PERIOD_MS),100);
          xTimerStart(xTimer_Securite,100);  // permet de couper la securite au bout de 2 minutes
        #endif
        cpt_securite = 1;
        Serial.println("Secu actif");
      }
      temps_activ_secu = 0;
    }
    if (cpt_securite)
      res2 = requete_Set_appli (param, valf);
  }
  if (log_detail>=4) Serial.printf("res:%i res2:%i\n\r", res, res2);
  return (res+res2-1);
}

uint8_t requete_Get(uint8_t type, const char* var, float *valeur)
{
  uint8_t res=1;
  uint8_t res2=1;

  if (type==2) // get registre
  {
    int paramV = atoi(var);
    res = requete_GetReg(paramV, valeur);
    //Serial.println(*valeur);
    //Serial.println(res);
  }
  if (type==3)  // get registre modbus
  {
  }
  if (type==1)  // get variable
  {
      if (strncmp(var, "codeR_secu",11) == 0) {
        res = 0;
        if (cpt_securite)  *valeur=1.0f;
        else *valeur=0.0f;
      }
      res2 = requete_Get_appli(var, valeur);
  }
  //return (res+res2-1);
  return (res == 0 || res2 == 0) ? 0 : 1;
}

// type 4
uint8_t requete_Get_String (uint8_t type, String var, char *valeur)
{
  int paramV = var.toInt();

  uint8_t res = 1;
  uint8_t res2 = 1;
  uint8_t len = 50;

  if (len == 0 || valeur == nullptr) return 1;  // sécurité de base

  // First attempt: generic lookup in PARAMS for matching order
  size_t n = PARAMS_COUNT;
  for (size_t i = 0; i < n; ++i) {
    Param &p = PARAMS[i];
    if (p.order != (uint8_t)paramV) continue;

    // If string type, copy directly
    if (p.type == STR) {
      if (p.var != nullptr) {
        strncpy(valeur, (const char*)p.var, len);
        valeur[len-1] = '\0';
        res = 0;
      } else if (p.def_str != nullptr) {
        strncpy(valeur, p.def_str, len);
        valeur[len-1] = '\0';
        res = 0;
      }
    }
    else if (p.type == IP) {
      if (p.var != nullptr) {
        IPAddress ip = makeIPAddress(static_cast<const uint8_t*>(p.var));
        ip.toString().toCharArray(valeur, len);
        res = 0;
      }
    }
    else if (p.type == U16) {
      if (p.var != nullptr) {
        uint16_t v = *((uint16_t*)p.var);
        snprintf(valeur, len, "%u", (unsigned)v);
        res = 0;
      }
    }
    else if (p.type == U8) {
      if (p.var != nullptr) {
        uint8_t v = *((uint8_t*)p.var);
        snprintf(valeur, len, "%u", (unsigned)v);
        res = 0;
      }
    }

    if (!res) break; // found and filled
  }

  if (paramV == 60)  // registre 60 : adresse MAC GW (ce module)
  {
    res = 0;
    strncpy(valeur, WiFi.macAddress().c_str(), 18);
    Serial.printf("MAC GW ce module: %s\n\r", valeur);
  }
  if (paramV == 61)  // registre 61 : adresse MAC Gateway
  {
    res = 0;
    snprintf(valeur, 18,
           "%02X:%02X:%02X:%02X:%02X:%02X",
           mac_gw[0], mac_gw[1], mac_gw[2],
           mac_gw[3], mac_gw[4], mac_gw[5]);
  }

  res2 = requete_Get_String_appli(type, var, valeur);


  return (res+res2-1);
}

// fournit l'identifiant du node et l'ajoute si nécessaire
// 0:node trouvé
// 1:échec
// 2:nouveau node ajouté
uint8_t conversion_node(uint8_t emetteur, uint8_t *node)
{
  emetteur = emetteur & 0x7F;  // suppression bit 7

  // Implémentation de la conversion du nœud
  for (uint8_t i = 0; i < NB_NODES; i++) {
    if (Node[i].Add_node == emetteur) {
      *node = i;
      if (log_detail>=3) Serial.printf("Node %c trouve a l'index %d\n\r", emetteur, i);
      return 0; // Succès
    }
  }
  // verif s'il reste des places vides pour de nouveaux nodes
  for (uint8_t i = 0; i < NB_NODES; i++) {
    if (log_detail>=2) Serial.printf("Node[%d] = %02X\n\r", i, Node[i].Add_node);
    if (Node[i].Add_node == 0) { // place vide
      Node[i].Add_node = emetteur;
      Node[i].type_node = 0;
      *node = i;
      Node[i].nb_mess_recu = 0; // initialiser l'état du nœud
      Node[i].Nstatut = 0b01; // mode A (veille)
      Node[i].dernier_timestamp_reçu = 0;
      Node[i].dernier_tick6s = 0;
      Node[i].offset_valide = false;
      Node[i].num_sequentiel =0;
      Node[i].head = 0;
      Node[i].tail = 0;
      return 2; // Succès
    }
  }
  return 1; // Échec
}

// fournit l'identifiant du node s'il existe
// 0:node trouvé
// 1:échec
uint8_t ident_node(uint8_t emetteur, uint8_t *node)
{
  // Implémentation de la conversion du nœud
  for (uint8_t i = 0; i < NB_NODES; i++) {
    if (Node[i].Add_node == emetteur) {
      *node = i;
      if (log_detail>=3) Serial.printf("Node %c trouve a l'index %d\n\r", emetteur, i);
      return 0; // Succès
    }
  }
  return 1; // Échec
}

// structure le message et l'envoie
uint8_t envoi_mess_esp(const char *data)
{
  return envoi_mess_esp(data, My_Address);
}

uint8_t envoi_mess_esp(const char *data, uint8_t emitter)
{

  if (data == nullptr) return 1;   // pas de message

  size_t textLength = strlen(data);
  if (textLength >= MAX_PAYLOAD+3 || textLength < 3) return 1;  // message  trop court

  if (log_detail>=2)
  {
    Serial.printf("Envoi:");
    for (uint8_t i=0; i<textLength; i++)
    {
      Serial.printf("%02X ", data[i]);
    }
    Serial.printf("\n\r");
  }

  uint8_t node = 0;

  if (conversion_node(static_cast<uint8_t>(data[0]), &node) != 0)   // node pas actif
        return 1;

  uint8_t payloadLength = (uint8_t)textLength - 3;

  if (payloadLength >= MAX_PAYLOAD)  return 1; // message trop long

    Message_Struct message = {};
    message.destinataire = static_cast<uint8_t>(data[0]) | 0x80;
    message.emetteur = emitter;
    message.longueur = static_cast<uint8_t>( textLength)+1;
    message.statut = 0b01;  // bit 0-1 : mode du nœud veille
    if (My_statut == 3)  message.statut = 0b11; // mode actif

    message.statut |= 0b01000; // bit 3 à 1 : pas d'ack
    Node[node].num_sequentiel++;
    message.num_seq = Node[node].num_sequentiel;
    message.code = static_cast<uint8_t>(data[1]);
    message.code2 = static_cast<uint8_t>(data[2]);
    memcpy(message.payload, data +3, textLength-3);

    const uint8_t result = envoi_data(message, node);
    return result == 7 ? 0 : result;
}

static bool extractNumeriquePrefix(const uint8_t* message, uint32_t maxValue,
                                   uint32_t& result)
{
  result = 0;
  if (message == nullptr)
    return false;

  uint32_t value = 0;
  bool hasDigit = false;

  for (size_t i = 0; message[i] != '\0'; ++i)
  {
    const uint8_t character = message[i];
    if ((character < '0') || (character > '9'))
      break;

    const uint8_t digit = character - '0';
    if (value > (maxValue - digit) / 10)
      return false;

    value = value * 10 + digit;
    hasDigit = true;
  }

  if (!hasDigit)
    return false;

  result = value;
  return true;
}

// extraction à partir d'une valeur décimale en ASCII
bool Extract_numerique(const uint8_t* message, uint8_t& value)
{
  uint32_t parsedValue = 0;
  const bool decoded = extractNumeriquePrefix(message, 255, parsedValue);
  value = decoded ? static_cast<uint8_t>(parsedValue) : 0;
  return decoded;
}

bool Extract_numerique(const uint8_t* message, uint16_t& value)
{
  uint32_t parsedValue = 0;
  const bool decoded = extractNumeriquePrefix(message, 65535, parsedValue);
  value = decoded ? static_cast<uint16_t>(parsedValue) : 0;
  return decoded;
}

// execution d'une action avec une valeur - type 5
uint8_t requete_Set_Action(const char *reg, uint16_t data)
{
  uint8_t res = 1;
  uint8_t res2 = 1;


    // affichage des log
    if (strcmp(reg, "LOG") == 0)
    {
      res = 0;
      uint16_t nb_log=10;
      nb_log = data; //strtoul(data, NULL, 10);
      if (nb_log>(MAX_DUMP/LOG_ENTRY_SIZE-3)) nb_log=MAX_DUMP/LOG_ENTRY_SIZE-3;
      readLastLogsBinary((uint8_t*)buffer_dmp, nb_log);
    }

  if (cpt_securite)
  {
    // enregistrement d'un log
    if (strcmp(reg, "LOW") == 0)
    {
      res = 0;
      uint8_t val1 =  data; //strtoul(data, NULL, 10);
      #ifdef SDCARD
        write_log_SD("Log manuel : val:%i", val1);
      #endif
      writeLog('Z', 2, val1, 0, "Log");
      strcpy(buffer_dmp, "OK");
    }

    // Test : log une erreur fictive
    if (strcmp(reg, "LOE") == 0)
    {
      res=0;
      log_erreur(Code_erreur_depass_tab_status, 9, 0);
    }

    // affichage de la mémoire dispo
    if (strcmp(reg, "MEM") == 0)
    {
      res=0;
      printMemoryStatus();

    }

    // efface la memoire NVS
    if (strcmp(reg, "ZNV") == 0)
    {
      res=0;
      esp_err_t err = nvs_flash_erase();
      nvs_flash_init();
      strcpy(buffer_dmp, "NVS erased");
      if (err == ESP_OK) {
        Serial.println("NVS erased successfully.");
      } else {
        Serial.printf("Error erasing NVS: 0x%x\n\r", err);
      }
    }

    // affichage de la charge CPU
    if (strcmp(reg, "CPU") == 0)
    {
     /* res=0;
      idleTaskHandle = xTaskGetIdleTaskHandleForCPU(0);  // CPU 0 (ESP32 est dual core)
      vTaskDelay(pdMS_TO_TICKS(1000)); // Attendre 1 seconde

      // Utiliser uxTaskGetSystemState pour avoir les temps CPU
      TaskStatus_t *taskStatusArray;
      volatile UBaseType_t taskCount;
      volatile uint32_t totalRunTime;

      taskCount = uxTaskGetNumberOfTasks();
      taskStatusArray = pvPortMalloc(taskCount * sizeof(TaskStatus_t));

      if (taskStatusArray != NULL)
      {
          // Récupérer les infos des tâches
          taskCount = uxTaskGetSystemState(taskStatusArray, taskCount, &totalRunTime);

          uint32_t idleRunTime = 0;
          for (int i = 0; i < taskCount; i++) {
              if (strcmp(taskStatusArray[i].pcTaskName, "IDLE") == 0) {
                  idleRunTime = taskStatusArray[i].ulRunTimeCounter;
                  break;
              }
          }
          free(taskStatusArray);

          // totalRunTime est en "ticks" CPU, idleRunTime aussi
          // Charge CPU estimée = 1 - (idleRunTime / totalRunTime)
          float cpuLoad = 1.0f - ((float)idleRunTime / (float)totalRunTime);
          printf("CPU Load: %.2f%%\n\r", cpuLoad * 100);
      }*/
    }


    // redémarrage soft avec rtc=0
    if (strcmp(reg, "RS0") == 0)
    {
      res=0;
      #ifdef SDCARD
        write_log_SD("Reboot manuel RS0 - rtc=0");
      #else
        writeLog('S', 9, 0, 0, "Boot S");
      #endif
      delay(1000);
      rtc_magic = 0x08843211;
      esp_restart();  // Redémarrage logiciel en redemarrant la RTC RAM
    }

    // redémarrage soft avec rtc=1
    if (strcmp(reg, "RS1") == 0)
    {
      res=0;
      #ifdef SDCARD
        write_log_SD("Reboot manuel RS1 - soft");
      #else
        writeLog('S', 9, 0, 0, "Boot S");
      #endif
      delay(1000);
      esp_restart();  // Redémarrage logiciel sans effacer la RTC RAM
    }

    // plantage CPU
    if (strcmp(reg, "RS2") == 0)
    {
      res=0;
      uint8_t var1=0;
      int *ptr = nullptr;
      #ifdef SDCARD
        write_log_SD("Reboot manuel RS2 - crash");
      #else
        writeLog('S', 9, 0, 0, "Boot P");
      #endif
      Serial.println("Crash imminent...");
      delay(2000);

      uint8_t var2 = 58 / var1; // provoque un crash
      *ptr = 42+var2;  // provoque aussi un crash
    }

    // passage veille profonde deepsleep
    if (strcmp(reg, "VEI") == 0)
    {
      res=0;
      uint64_t sleep_time = (uint64_t)periode_cycle * 60 * 1000000;
      if (mode_rapide==12)
      sleep_time = (uint64_t)periode_cycle * 1000000;
      passage_deep_sleep(sleep_time, 1);  // commande mise en veille VEI
    }

    if (strcmp(reg, "PG0") == 0)
    {
      res=0;
      uint8_t err = testConnexionGoogle();
      delay(200);
      snprintf(buffer_dmp, 20, "res google:%i", err);    
      if (log_detail>=3) Serial.printf("res google:%i\n\r",err);
    }

    if (strcmp(reg, "PG1") == 0)
    {
      res=0;
      uint8_t err = testHttpServerLocal();
      delay(200);
      snprintf(buffer_dmp, 20, "res local:%i", err);    
      if (log_detail>=3) Serial.printf("res local:%i\n\r",err);
    }

    if (strcmp(reg, "PG2") == 0)
    {
      res=0;
      uint8_t etat = WiFi.status();
      delay(200);
      snprintf(buffer_dmp, 20, "wifi status:%i", etat);    
      if (log_detail>=3) Serial.printf("wifi status:%i\n\r",etat);
    }

    // liste taches
    if (strcmp(reg, "TSK") == 0)
    {
      res=0;
      dumpTasksInfo();
      delay(200);
    }
    // liste les taches
    if (strcmp(reg, "LTK") == 0)
    {
      res=0;
      //vTaskList(buffer_dmp);
    }


    // relance reseau wifi
    if (strcmp(reg, "RES") == 0)
    {
      res=0;
      uint8_t err = reConnectWifi();
      delay(200);
      snprintf(buffer_dmp, 20, "relance wifi :%i", err);    
      Serial.printf("relance wifi:%i\n\r",err);
    }

    // relance serveur http
    if (strcmp(reg, "HTT") == 0)
    {
      res=0;
      server.end();  // sécuriser l'état précédent
      startWebServer();
      delay(200);
      strcpy(buffer_dmp, "relance serveur web");
      Serial.printf("relance serveur web\n\r");
    }

    // relance serveur http
    if (strcmp(reg, "NOW") == 0)
    {
      res=0;
      delay(200);
      strcpy(buffer_dmp, "ok now");
      //Serial.printf("envoi esp_now T=20.2\n\r");
      delay(1000);
    }

        // print variables NVS
    if (strcmp(reg, "NVS") == 0)
    {
      res=0;
      for (size_t i = 0; i < PARAMS_COUNT; ++i) {
        if (PARAMS[i].key && PARAMS[i].key[0] != '\0' &&
            PARAMS[i].order != 63 && PARAMS[i].order != 64) {
          switch (PARAMS[i].type) {
            case U8:
              Serial.printf("parametre %s : %u\n\r", PARAMS[i].key, *(uint8_t*)PARAMS[i].var);
              break;
            case U16:
              Serial.printf("parametre %s : %u\n\r", PARAMS[i].key, *(uint16_t*)PARAMS[i].var);
              break;
            case U32:
              Serial.printf("parametre %s : %lu\n\r", PARAMS[i].key, *(uint32_t*)PARAMS[i].var);
              break;
            case STR:
              Serial.printf("parametre %s : %s\n\r", PARAMS[i].key, (const char*)PARAMS[i].var);
              break;
            case IP: {
              uint8_t* ipBytes = static_cast<uint8_t*>(PARAMS[i].var);
              if (ipBytes) {
                IPAddress ip = makeIPAddress(ipBytes);
                Serial.printf("parametre %s : valeur %s\n\r", PARAMS[i].key, ip.toString().c_str());
              }
              break;
            }
            default:
              Serial.printf("parametre %s : <type inconnu>\n\r", PARAMS[i].key);
              break;
          }
        }
      }
    }

    res2 = requete_action_appli(reg, data);
  }

  return (res+res2-1);
}

// type 4
uint8_t requete_Set_String(int param, const char *texte)
{
  //Serial.printf("set2:p:%i lg:%i  %s\n\r",param, strlen(texte), texte);

  uint8_t res = 1;
  uint8_t res2 = 1;

  //Serial.println(strlen(texte));
  //Serial.println(param);

  if ((cpt_securite) && (texte != nullptr) && (strlen(texte) >= 1) && (strlen(texte) <= 40))
  {
    IPAddress ip;

    if (param == 50)  // registre 50 : Adresse IP
    {
      if (ip.fromString(texte))
      {
        res = 0;
        uint32_t IP32 = (uint32_t)ip;  // transforme en uint32_t
        //IP32 = (ip[0] << 24) | (ip[1] << 16) | (ip[2] << 8) | ip[3];
        //Serial.printf("ip:%s %08X\n\r", ip.toString().c_str(), IP32);
        preferences_nvs.putULong("ipAdd", IP32);
        storeIPAddress(local_ip, ip);
      }
    }
    if (param == 51)  // registre 51 : Adresse gateway
    {
      if (ip.fromString(texte))
      {
        res = 0;
        uint32_t IP32 = (uint32_t)ip;  // transforme en uint32_t
        preferences_nvs.putULong("ipGat", IP32);
        storeIPAddress(gateway, ip);
      }
    }
    if (param == 52)  // registre 52 : Adresse subnet
    {
      if (ip.fromString(texte))
      {
        res = 0;
        uint32_t IP32 = (uint32_t)ip;  // transforme en uint32_t
        preferences_nvs.putULong("ipSub", IP32);
        storeIPAddress(subnet, ip);
      }
    }
    if (param == 53)  // registre 53 : Adresse DNS
    {
      if (ip.fromString(texte))
      {
        res = 0;
        uint32_t IP32 = (uint32_t)ip;  // transforme en uint32_t
        preferences_nvs.putULong("ipDNS", IP32);
        storeIPAddress(primaryDNS, ip);
      }
    }
    if (param == 54)  // registre 54 : Adresse DNS2
    {
      if (ip.fromString(texte))
      {
        res = 0;
        uint32_t IP32 = (uint32_t)ip;  // transforme en uint32_t
        preferences_nvs.putULong("ipDNS2", IP32);
        storeIPAddress(secondaryDNS, ip);
      }
    }
    if ((param == 55) && (strlen(texte) <= 15)) // registre 55 : nom routeur
    {
      res = 0;
      preferences_nvs.putString("Rout", texte);
      strncpy(nom_routeur, texte, sizeof(nom_routeur) - 1);
      nom_routeur[sizeof(nom_routeur) - 1] = '\0';  // Assure la terminaison
    }
    if ((param == 56) && (strlen(texte) <= 24)) // registre 56 : mdp routeur
    {
      res = 0;
      preferences_nvs.putString("Mdp", texte);
      strncpy(mdp_routeur, texte, sizeof(mdp_routeur) - 1);
      mdp_routeur[sizeof(mdp_routeur) - 1] = '\0';  // Assure la terminaison
    }

    if (param == 57)  // registre 57 : websocket On
    {
      if (isdigit(*texte))
      {
        uint8_t WSOn = atoi(texte);
        if ((WSOn==1) || (WSOn==2))
        {
          res = 0;
          preferences_nvs.putUChar("WSOn", WSOn);
          websocket_on = WSOn;
          if (WSOn==1)    xTimerStop(xTimer_Websocket,100);
          else     xTimerStart(xTimer_Websocket,100);
        }
      }
    }
    if (param == 58)  // registre 58 : adresse websocket
    {
      res = 0;
      preferences_nvs.putString("WSock", texte);
      strncpy(ip_websocket, texte, sizeof(ip_websocket) - 1);
      ip_websocket[sizeof(ip_websocket) - 1] = '\0';  // Assure la terminaison
    }
    if (param == 59)  // registre 59 : websocket id : 1 à 10
    {
      if (isdigit(*texte))
      {
        uint8_t IDWS = atoi(texte);
        if ((IDWS) && (IDWS <10))
        {
          res = 0;
          preferences_nvs.putUChar("WSId", IDWS);
          id_websocket = IDWS;
        }
      }
    }

    res2 = requete_Set_String_appli(param, texte);

  }
  return (res+res2-1);
}

static bool setRtcDateFromNumericValue(int32_t numericDate)
{
  if (numericDate < 10100 || numericDate > 311299)
    return false;

  uint8_t day = numericDate / 10000;
  uint8_t month = (numericDate / 100) % 100;
  uint16_t year = 2000 + (numericDate % 100);

  if (month < 1 || month > 12 || day < 1 || day > 31)
    return false;

  const uint8_t monthDays[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  uint8_t maxDay = monthDays[month - 1];
  if (month == 2) {
    bool leap = (year % 4 == 0 && (year % 100 != 0 || year % 400 == 0));
    if (leap) {
      maxDay++;
    }
  }
  if (day > maxDay)
    return false;

  struct tm localTime;
  if (!getLocalTime(&localTime, 1000)) {
    time_t now = time(nullptr);
    if (now == ((time_t)-1) || localtime_r(&now, &localTime) == NULL) {
      localTime.tm_hour = 0;
      localTime.tm_min = 0;
      localTime.tm_sec = 0;
    }
  }

  localTime.tm_mday = day;
  localTime.tm_mon = month - 1;
  localTime.tm_year = year - 1900;

  time_t sec = mktime(&localTime);
  if (sec < 0)
    return false;

  timeval tv;
  tv.tv_sec = sec;
  tv.tv_usec = 0;
  settimeofday(&tv, NULL);

  getLocalTime(&timeinfo, 1000);
  Serial.printf("RTC date set %02u/%02u/%04u %02u:%02u:%02u\n\r",
                day, month, year,
                localTime.tm_hour, localTime.tm_min, localTime.tm_sec);
  return true;
}

static bool setRtcTimeFromNumericValue(int32_t numericTime)
{
  if (numericTime < 0 || numericTime > 235959)
    return false;

  int hours;
  int minutes;
  int seconds;

  if (numericTime <= 99) {
    hours = numericTime;
    minutes = 0;
    seconds = 0;
  } else if (numericTime <= 9999) {
    hours = numericTime / 100;
    minutes = numericTime % 100;
    seconds = 0;
  } else {
    seconds = numericTime % 100;
    minutes = (numericTime / 100) % 100;
    hours = numericTime / 10000;
  }

  if (hours < 0 || hours > 23 || minutes < 0 || minutes > 59 || seconds < 0 || seconds > 59)
    return false;

  struct tm localTime;
  if (!getLocalTime(&localTime, 1000)) {
    localTime = timeinfo;
    localTime.tm_sec = 0;
    localTime.tm_min = 0;
    localTime.tm_hour = 0;
  }

  localTime.tm_hour = hours;
  localTime.tm_min = minutes;
  localTime.tm_sec = seconds;

  time_t sec = mktime(&localTime);
  if (sec < 0)
    return false;

  timeval tv;
  tv.tv_sec = sec;
  tv.tv_usec = 0;
  settimeofday(&tv, NULL);

  getLocalTime(&timeinfo, 1000);
  Serial.printf("RTC time set %02u:%02u:%02u\n\r", hours, minutes, seconds);
  return true;
}


// type 2
uint8_t requete_GetReg(int reg, float *valeur) {
  uint8_t res = 1;
  uint8_t res2 = 1;

  // First try generic lookup in PARAMS table
  size_t n = PARAMS_COUNT;
  for (size_t i = 0; i < n; ++i) {
    Param &p = PARAMS[i];
    if (p.order != (uint8_t)reg) continue;

    // If it's a string entry, cannot return numeric here
    if (p.type == STR) {
      // Let requete_GetReg_appli or string-get handler handle it
      break;
    }

    if (p.var == nullptr) break;

    switch (p.type) {
      case U8:
        *valeur = (float)(*((uint8_t*)p.var));
        res = 0;
        break;
      case U16:
        *valeur = (float)(*((uint16_t*)p.var));
        res = 0;
        break;
      case U32:
        *valeur = (float)(*((uint32_t*)p.var));
        res = 0;
        break;
      default:
        break;
    }

    if (!res) break; // found and set
  if (reg == 13)  // registre 13 : activation OTA
  {
    res = 0;
    *valeur = otaEnabled;
  }
  if (reg == 43)  // registre 43 : puissance d'emission wifi
  {
    res = 0;
    int8_t power;
    esp_wifi_get_max_tx_power(&power);
    *valeur = power/4;  // Convertir en dBm  : unité = 0.25 dBm => diviser par 4

  }
  if (reg == 44)  // registre 44 : wifi_sleep
  {
    wifi_ps_type_t mode;
    esp_err_t err = esp_wifi_get_ps(&mode);
    if (err == ESP_OK) {
      res = 0;
      *valeur =  (float)mode;
    }
  }
  if (reg == 45) // registre 45 : niveau de reception wifi
  {
    res = 0;
    *valeur = WiFi.RSSI();
  }
}

  res2 = requete_GetReg_appli(reg, valeur);

  //if (!res) *valeur = (float)val16;
  if (log_detail>=4) Serial.printf("val_get: %i %f %i\n\r", reg, *valeur, skip_graph);
  return (res+res2-1);
}

// type 2
uint8_t requete_SetReg(int param, float valeurf, uint8_t secu)
{
  int32_t valeur = int32_t(valeurf);
  uint8_t res = 1;
  uint8_t res2= 1;


  if (secu)
  {
    // Keep special-case behavior for reset (param 3)
    if (param == 4)  // registre 4 : reset par watchdog
    {
      if (valeur == 13) {
        //ESP.restart();
        res = 0;
        #ifdef SDCARD
          write_log_SD("Reboot manuel par watchdog");
        #else
          writeLog('S', 9, 0, 0, "Boot W");
        #endif
        delay(500);
        //param_wdt_delay = WDT_TIMEOUT * 12;
        esp_restart();  // Redémarrage logiciel sans effacer la RTC RAM
      }
    }

    // Try to find the parameter in the generic PARAMS table by order and write via NVS
    {
      size_t n = PARAMS_COUNT;
      for (size_t i = 0; i < n; ++i)
      {
        Param &p = PARAMS[i];
        if (p.order != (uint8_t)param) continue;

        // Only numeric params are handled by SetReg (U8/U16/U32)
        if (p.type == STR) {
          // can't set strings via numeric SetReg
          break;
        }

        uint32_t minv = p.min16;
        uint32_t maxv = p.max16;

        // If min/max both zero, treat as no-range check (allow any value)
        bool in_range = true;
        if (minv != 0 || maxv != 0) {
          if ((int32_t)valeur < (int32_t)minv || (int32_t)valeur > (int32_t)maxv) in_range = false;
        }

        if (!in_range) {
          // Out of range -> do not write
          break;
        }

        // Perform the write according to type
        if (p.type == U8)
        {
          if (p.var != nullptr) {
            uint8_t v = (uint8_t)valeur;
            *((uint8_t*)p.var) = v;
            if (p.key != nullptr && p.key[0] != '\0') preferences_nvs.putUChar(p.key, v);
            res = 0;
            // If changing cycle related value trigger timer update when appropriate
            if (p.var == (void*)&periode_cycle || (p.var == (void*)&mode_rapide)) {  //strcmp(p.key, "cycle") == 0)
              modif_timer_cycle();
            }
          }
        }
        else if (p.type == U16)
        {
          if (p.var != nullptr) {
            uint16_t v = (uint16_t)valeur;
            *((uint16_t*)p.var) = v;
            if (p.key != nullptr && p.key[0] != '\0') preferences_nvs.putUShort(p.key, v);
            res = 0;
            if (p.var == (void*)&periode_cycle || strcmp(p.key, "cycle") == 0) {
              modif_timer_cycle();
            }
          }
        }
        else if (p.type == U32)
        {
          if (p.var != nullptr) {
            uint32_t v = (uint32_t)valeur;
            *((uint32_t*)p.var) = v;
            if (p.key != nullptr && p.key[0] != '\0') preferences_nvs.putULong(p.key, v);
            res = 0;
          }
        }

        // handled one entry -> break
        break;
      }
    }
    if (param==1)  // log_detail
    {
      if (log_detail<5)
      {
        apply_log_detail(log_detail);
        Serial.printf("log_detail:%i\n\r", log_detail);
        //esp_log_level_t lvl = esp_log_level_get("mjpegw");
        //Serial.printf("get level = %d\n\r", (int)lvl);
      }
    }
    if (param == 11)  // registre 11 : réglage date numérique ddmmyy
    {
      if (setRtcDateFromNumericValue(valeur))
      {
        init_time = 4;
        savePreviousFunctionDuration();
        res = 0;
      }
    }

    if (param == 12)  // registre 12 : réglage heure numérique hhmmss/hhmm/hh
    {
      if (setRtcTimeFromNumericValue(valeur))
      {
        init_time = 4;
        savePreviousFunctionDuration();
        res = 0;
      /*  uint8_t hh;
        uint8_t mm;
        uint8_t ss;
        if (valeur <= 99) {
          hh = valeur;
          mm = 0;
          ss = 0;
        } else if (valeur <= 9999) {
          hh = valeur / 100;
          mm = valeur % 100;
          ss = 0;
        } else {
          hh = valeur / 10000;
          mm = (valeur / 100) % 100;
          ss = valeur % 100;
        }
        heure = hh + (float)mm / 60.0 + (float)ss / 3600.0;
        //preferences_nvs.putUChar("Heure", hh);*/
      }
    }

    if (param == 13)  // registre 13 :
    {
      if (valeur==0)
      {
        res = 0;
        otaEnabled = false;
      }
      if (valeur==1)
      {
        res = 0;
        otaEnabled = true;
        otaStartTime = millis();
      }
    }
    if (param == 22)  // registre 22 : adresse Node
    {
      reset_node_buffer(0);  // évite de conserver des messages avec l'ancienne adresse Node
    }
    if (param == 43)  // registre 43 : puissance d'emission wifi
    {
      if ((valeur >= -12) && (valeur <= 20))  // entre -12dBm et +20dBm
      {
        res = 0;
        wifi_power_t power = (wifi_power_t)(valeur * 4);  // Convertir en unité de 0.25 dBm
        esp_wifi_set_max_tx_power(power);
      }
    }
    if (param == 44)  // registre 44 : wifi_sleep :0(none), 1(light), 2(max)
    {
      if ((valeur>=0) && (valeur <=3))
      {
        res = 0;
        esp_wifi_set_ps((wifi_ps_type_t)valeur);  //  mode de sommeil Wi-Fi
      }
    }


    res2 = requete_SetReg_appli(param, valeurf);

  }
  //return (res+res2-1);
  return (res == 0 || res2 == 0) ? 0 : 1;
}



// activation de 2 PIn pour allumage et extinction
/*void systeme_activ(uint8_t ordre) {
  if (ordre == 1) {
    digitalWrite(PIN_on, HIGH);  // Allume contact : appuie 0,5 seconde
    delay(500);
    digitalWrite(PIN_on, LOW);
    systeme_marche = 1;
  } else {
    digitalWrite(PIN_off, HIGH);  // Eteint contact  :appui 0,5 seconde
    delay(500);
    digitalWrite(PIN_off, LOW);
    systeme_marche = 0;
  }
}*/

// type=0:tout  type=1:maj uniquement (sans tableaux)
void requete_status(char *json_response, uint8_t socket, uint8_t type)
{

  force_stay_awake = true;
  wake_up_time = millis() + 60000;  // prolonger si demande page web

  // Vérification de sécurité du pointeur
  if (json_response == nullptr) {
    Serial.println("ERREUR: json_response est NULL");
    return;
  }

  // Protection contre les lectures simultanées du DHT22
  static bool lecture_en_cours = false;
  static unsigned long derniere_lecture = 0;

  #ifdef ESP_VEILLE
    // Attendre au moins 2 secondes
   /* if (mill - derniere_lecture < DHT22_MIN_INTERVAL_MS) {
      // Utiliser la dernière valeur lue si trop fréquent
      // Tint reste inchangée
    } else {
      // Éviter les lectures simultanées
      if (!lecture_en_cours)
      {
        lecture_en_cours = true;
        derniere_lecture = mill;

        uint8_t Tint_erreur=0;
        Tint_erreur = lecture_Tint(&Tint, &Humid);

        if (Tint_erreur) {
          log_erreur(Code_erreur_Tint, Tint_erreur,0);
          if (Tint_erreur < 10)
            Tint = 20;
        }
        lecture_en_cours = false;
      }
    }*/
  #endif

  uint8_t Tint_erreur=0;
  Tint_erreur = lecture_Tint(&Tint, &Humid);

  //uint8_t Text_erreur=0;
  //Text_erreur = lecture_Text(&Text);
  //if (Text_erreur) Text = 15;


  const uint64_t uptimeSeconds =
      static_cast<uint64_t>(esp_timer_get_time()) / 1000000ULL;
  if (uptimeSeconds < 3600ULL)
  {
    const unsigned minutes = static_cast<unsigned>(uptimeSeconds / 60ULL);
    snprintf(St_Uptime, sizeof(St_Uptime), "%u min", minutes);
  }
  else if (uptimeSeconds < 86400ULL)
  {
    const unsigned hours = static_cast<unsigned>(uptimeSeconds / 3600ULL);
    snprintf(St_Uptime, sizeof(St_Uptime), "%u heure%s",
             hours, hours == 1 ? "" : "s");
  }
  else
  {
    const uint32_t days = static_cast<uint32_t>(uptimeSeconds / 86400ULL);
    snprintf(St_Uptime, sizeof(St_Uptime), "%u jour%s",
             static_cast<unsigned>(days), days == 1 ? "" : "s");
  }


  TickType_t now = xTaskGetTickCount();
  TickType_t expir = xTimerGetExpiryTime(xTimer_Cycle);
  uint32_t Proch_periode = (expir - now) / configTICK_RATE_HZ;  // nb de secondes avant prochaine mesure temp piscine DSB
  //TickType_t Proch_periode = (expir - now) * portTICK_PERIOD_MS/1000;    // nb de secondes avant prochaine mesure temp piscine DSB


  if (init_time) lectureHeure();

  char *p = json_response;
  *p++ = '{';
  if (socket)   p += sprintf(p, "\"action\":\"status\",");  // ajout de action=status si c'est un message socket
  p += sprintf(p, "\"version\":\"%s\",", Version);
  p += sprintf(p, "\"reset0\":\"%s\",", resetREASON0);
  p += sprintf(p, "\"heure_string\":%s,", heure_string);
  p += sprintf(p, "\"uptime\":\"%s\",", St_Uptime);
  p += sprintf(p, "\"nb_reset\":%i,", nb_reset);
  p += sprintf(p, "\"duree_prec_fct\":\"%s\",", duree_RESET);
  uint8_t modif=0;
  if (cpt_securite) modif=1;
  p += sprintf(p, "\"codeR_secu\":%i,", modif);
  p += sprintf(p, "\"codeT_secu\":%i,", modif);
  p += sprintf(p, "\"coche_secu\":%i,", modif);

  p += sprintf(p, "\"periode_cycle\":%d,", periode_cycle);
  p += sprintf(p, "\"PPE\":%i,", Proch_periode);

  p += sprintf(p, "\"Text\":%.1f,", Text);
  p += sprintf(p, "\"Tint\":%.2f,", Tint);
  p += sprintf(p, "\"Humid\":%.2f,", Humid);


  uint8_t batSI = 0;
  float vbatt = readBatteryVoltage();

  if (((vbatt*1000) < Seuil_batt_sonde)  && (vbatt)) batSI=1;
  p += sprintf(p, "\"batSI\":%i,", batSI);
  p += sprintf(p, "\"batS\":%.2f,", vbatt);

  p += sprintf(p, "\"Hum_V\":%i,", HumV); // veille
  p += sprintf(p, "\"TextV\":%i,", TextV);  // Temp ext de la veille
  p += sprintf(p, "\"TintV\":%i,", TintV);  // Temp ext de la veille

  // ajout des paramètres de l'application
  p = requete_status_appli(json_response, p, type);

  p += sprintf(p, "\"TintV\":%i,", TintV);  // Temp ext de la veille

  #ifndef Graph_Specifique

    // Tableaux : E(erreurs) T(temp)
    if (!type)  // pas d'envoi des graphiques si type=1(maj)
    {
      // Nota: les 0 sont sautés
      uint8_t i,j;  // 10 car par valeur => 1000 car par graphique
      for (j = 0; j < NB_Graphique; j++) {
        // valeurs de temperature
        for (i = 0; i < NB_Val_Graph; i++) {
          //printf("val %d : %u\n\r",i, temp_pisc_hist[i]);
          if (graphique[i][j]) {
            int remaining = MAX_DUMP - (p - json_response) -2;
            int n = snprintf(p, remaining, "\"T%d%d\":%i,", j, i, graphique[i][j]);
            if (n >= remaining || n < 0) {
            // Plus assez de place dans le buffer ou erreur
              break;
            }
            p+=n;
          }
        }
      }
    }
  #endif

  // Tableaux : log erreurs
  uint8_t i;
  for (i = 0; i < Nb_erreurs; i++) {
    if (erreur_code[i]) {
      int remaining = MAX_DUMP - (p - json_response) -2;
      int n = snprintf(p, remaining, "\"E%d\":\"%d %d %d %d %d %d\",", i, erreur_code[i], erreur_valeur[i], erreur_val2[i], erreur_jour[i], erreur_heure[i], erreur_minute[i]);
      if (n >= remaining || n < 0) {
      // Plus assez de place dans le buffer ou erreur
        break;
      }
      p+=n;
    }
  }

  uint32_t nb_car;
  nb_car = (uint32_t)p - (uint32_t)json_response;
  //nb_car = *p - nb_car;
  if (log_detail>=4)Serial.printf("nb car status:%lu  max:%i\n\r", (uint32_t)nb_car, MAX_DUMP);
  if ((nb_car) >= MAX_DUMP-2)  // erreur dépassement de tableau
  {
    uint8_t depass;
    depass = ((nb_car) >> 6);  // division par 64
    log_erreur(Code_erreur_depass_tab_status, depass, 0);
  }

  p--;
  *p++ = '}';
  *p++ = 0;

}

void printMemoryStatus()
{
    size_t internalFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    size_t largestBlock = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    size_t totalFree = esp_get_free_heap_size();

    snprintf(buffer_dmp, MAX_DUMP,
              "Memoire interne:%u   contigu:%u  total:%u",
              (unsigned int)internalFree,
              (unsigned int)largestBlock,
              (unsigned int)totalFree);
    if (log_detail>=3)
    {
      Serial.printf("Memoire interne:%d   contigu:%d  total:%d \n\r", internalFree, largestBlock, totalFree );
      delay(10);
    }
}

void activation_writelog()
{
  if ((log_err) || (!logPartition))
  {
    logPartition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x99, "log_flash");

    if (!logPartition) {
      Serial.println("Partition 'log_flash' non trouvée !");
      log_err=1;
    }
    else
    {
      log_err=0; // ok
      Serial.println("Partition 'log_flash' trouvée.");
    }
  }

  #ifdef PARTITION_G
  if ((log_errG) || (!logPartitionG))
  {
    logPartitionG = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x98, "log_flashG");

    if (!logPartitionG) {
      Serial.println("Partition 'log_flashG' non trouvée !");
      log_errG=1;
    }
    else
    {
      log_errG=0; // ok
      Serial.println("Partition 'log_flashG' trouvée.");
    }
  }
  #endif
}

// Fonction pour calculer le checksum Contact ID
/*    Les codes de message à 15 chiffres (numéro de compte au code de zone) du système d'alarme sont accumulés en nombres binaires. Si un bit de ces données est nul, il est ajouté sous forme de nombre binaire 0AH.
    Cette somme accumulée est divisée par 15.
    Le chiffre entier du quotient est ajouté par 1 puis multiplié par 15.
    La différence après soustraction de la somme accumulée de ce produit est le code de contrôle.
*/
char calculateChecksum(String data)
{
  int sum = 0;

    // 1. Accumuler la somme, en traitant les '0' comme 0x0A
    for (int i = 0; i < data.length(); i++) {
        char c = data[i];
        int value = (c == '0') ? 10 : (c - '0');
        sum += value;
    }

    // 2. Division entière
    int quotient = sum / 15;

    // 3. Calcul du produit
    int produit = (quotient + 1) * 15;

    // 4. Calcul du code de contrôle
    int checksum = produit - sum;

    // 5. Retourner le checksum sous forme de caractère ASCII ('0' à '9')
    return (char)(checksum + '0');
}


uint16_t crc16_arc(const uint8_t *data, size_t length)
{
    uint16_t crc = 0x0000;  // Init à 0x0000 pour CRC16-ARC
    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0xA001;  // 0xA001 est 0x8005 inversé
            else
                crc >>= 1;
        }
    }
    return crc;
}

uint8_t validIp(const char *stringIP, IPAddress *ip)
{
  uint8_t err=0;
  Serial.printf("IP2: %s %s\n\r", stringIP, ip->toString().c_str());
  if (stringIP == NULL) err=1;  // Vérifier si NULL
  else
  {
    int segments = 0;  // Nombre d'octets (0-255)
    int dots = 0;      // Nombre de points trouvés
    int segmentIndex = 0;  // Pour savoir quel octet on est en train de remplir

    while ((*stringIP) && (!err)) {
        if (*stringIP == '.') {
            if (segments == 0 || segments > 255) err=2;  // Valeur hors limite
            (*ip)[segmentIndex++] = segments;
            dots++;
            segments = 0;  // Réinitialiser pour le prochain octet
        }
        else if (isdigit(*stringIP)) {
            segments = segments * 10 + (*stringIP - '0');  // Construire le nombre
            if (segments > 255) err=3;  // Vérifier la plage 0-255
        }
        else {
            err=4;  // Caractère invalide
        }
        stringIP++;
    }

  // Assigner le dernier segment après la boucle
    if (segments >= 0 && segments <= 255 && !err) {
        (*ip)[segmentIndex] = segments;
        segmentIndex++;
    }

    // Vérifier si l'IP a exactement 3 points et 4 segments valides
    if (dots != 3 || segmentIndex != 4) err=5;
  }
  Serial.printf("err:%i\n\r", err);
  Serial.printf("IP3:  %s\n\r", ip->toString().c_str());
  delay(200);
  return err;
}

// type : 1, 2, 3, 4 ou A    :   1-12 -> get   1-12:34 -> set   A12:45 -> action
// type 1 : variable        => requete_Get
// type 2 : registre        => requete_GetReg   & requete_GetReg_appli
// type 3 : registre modbus => read_modbus
// type 4 : texte           =>  requete_Get_String  & requete_Get_String_appli
// type 5(A) : action
// type 6 : message vers ESP ou autre
static bool parseSixDigits(const uint8_t *text, uint8_t values[6])
{
  if ((text == NULL) || (values == NULL))
    return false;

  for (uint8_t i = 0; i < 6; i++)
  {
    if ((text[i] < '0') || (text[i] > '9'))
      return false;
    values[i] = text[i] - '0';
  }
  return true;
}

static void getProtocolBaseTime(struct tm *localTime)
{
  time_t now = time(nullptr);
  if ((init_time != 0) && (now != (time_t)-1) &&
      (localtime_r(&now, localTime) != NULL))
    return;

  memset(localTime, 0, sizeof(*localTime));
  localTime->tm_year = 126;
  localTime->tm_mon = 1;
  localTime->tm_mday = 1;
}

static bool commitProtocolLocalTime(struct tm *localTime)
{
  localTime->tm_isdst = -1;
  time_t timestamp = mktime(localTime);
  if (timestamp < 0)
    return false;

  timeval tv = {};
  tv.tv_sec = timestamp;
  if (settimeofday(&tv, NULL) != 0)
    return false;

  localtime_r(&timestamp, &timeinfo);
  return true;
}

static bool setProtocolTime(const uint8_t *text)
{
  uint8_t digits[6];
  if (!parseSixDigits(text, digits))
    return false;

  uint8_t hours = digits[0] * 10 + digits[1];
  uint8_t minutes = digits[2] * 10 + digits[3];
  uint8_t seconds = digits[4] * 10 + digits[5];
  if ((hours > 23) || (minutes > 59) || (seconds > 59))
    return false;

  struct tm localTime = {};
  getProtocolBaseTime(&localTime);
  localTime.tm_hour = hours;
  localTime.tm_min = minutes;
  localTime.tm_sec = seconds;
  if (!commitProtocolLocalTime(&localTime))
    return false;
  init_time = 4;
  savePreviousFunctionDuration();
  return true;
}

static bool setProtocolDate(const uint8_t *text)
{
  uint8_t digits[6];
  if (!parseSixDigits(text, digits))
    return false;

  uint8_t day = digits[0] * 10 + digits[1];
  uint8_t month = digits[2] * 10 + digits[3];
  uint16_t year = 2000 + digits[4] * 10 + digits[5];
  if ((month < 1) || (month > 12) || (day < 1))
    return false;

  const uint8_t monthDays[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  uint8_t maxDay = monthDays[month - 1];
  if ((month == 2) && ((year % 4 == 0) && ((year % 100 != 0) || (year % 400 == 0))))
    maxDay++;
  if (day > maxDay)
    return false;

  struct tm localTime = {};
  getProtocolBaseTime(&localTime);
  localTime.tm_mday = day;
  localTime.tm_mon = month - 1;
  localTime.tm_year = year - 1900;
  if (!commitProtocolLocalTime(&localTime))
    return false;
  init_time = 4;
  savePreviousFunctionDuration();
  return true;
}

static bool setProtocolTimestamp(uint32_t timestamp)
{
  timeval tv = {};
  tv.tv_sec = (time_t)timestamp;
  if (settimeofday(&tv, NULL) != 0)
    return false;

  init_time = 4;
  localtime_r(&tv.tv_sec, &timeinfo);
  savePreviousFunctionDuration();
  return true;
}

static const uint8_t LOCAL_DISPATCH_MAX_DEPTH = 2; // requete initiale + un message local genere
static uint8_t localDispatchDepth = 0;

// trouve la route pour le destinataire   0xFF sinon
static uint8_t findUartRoute(uint8_t destination)
{
  for (uint8_t i = 0; i < uartRouteTableCount; ++i)
  {
    if ((destination >= uartRouteTable[i].first) &&
        (destination <= uartRouteTable[i].last))
      return uartRouteTable[i].route;
  }
  return 0;
}

static bool publishHttpProtocolReply(const uint8_t *frame, uint16_t frameLength)
{
  if ((frame == nullptr) || (frameLength < 2) ||
      (httpProtocolReplyQueue == nullptr))
    return false;

  HttpProtocolReply reply = {};
  const uint16_t payloadLength = frameLength - 2;
  const uint16_t copyLength =
      (payloadLength >= sizeof(reply.data))
          ? sizeof(reply.data) - 1
          : payloadLength;
  memcpy(reply.data, frame + 2, copyLength);
  reply.length = copyLength;
  if ((reply.length > 0) && (reply.data[reply.length - 1] == '\r'))
    --reply.length;
  reply.data[reply.length] = '\0';

  if (xQueueSend(httpProtocolReplyQueue, &reply, 0) != pdTRUE)
  {
    Serial.println("[HTTP ROUTE] Reponse perdue: file pleine");
    return false;
  }
  return true;
}

static void httpProtocolRequestTask(void *parameter)
{
  HttpProtocolRequest *context =
      static_cast<HttpProtocolRequest *>(parameter);

  const bool detectionListRequest =
      (context->message.longueur >= 5) &&
      (context->message.msg[2] == 'W') &&
      (context->message.msg[3] == 'L') &&
      (context->message.msg[4] == 'D');

  traitement_rx(context->message);

  HttpProtocolReply reply = {};
  bool replyReceived = false;
  if (!detectionListRequest)
  {
    replyReceived =
        (httpProtocolReplyQueue != nullptr) &&
        (xQueueReceive(httpProtocolReplyQueue, &reply,
                       pdMS_TO_TICKS(TIMEOUT_HTTP)) == pdTRUE);
  }
  if (!detectionListRequest && !replyReceived)
    Serial.println("[HTTP ROUTE] Aucune reponse protocolaire recue avant expiration");

  std::shared_ptr<AsyncWebServerRequest> request = context->request.lock();
  if (request != nullptr)
  {
    if (detectionListRequest)
      request->send(200, "text/plain", String(buffer_dmp));
    else if (replyReceived)
      request->send(200, "text/plain", String(reply.data));
    else
      request->send(504, "text/plain", "Protocol response timeout");
  }
  else
  {
    Serial.println("[HTTP ROUTE] Client deconnecte avant l'envoi de la reponse");
  }

  delete context;
  xSemaphoreGive(httpProtocolSemaphore);
  vTaskDelete(nullptr);
}

static uint8_t writeRoutedProtocolFrame(uint8_t destination, const uint8_t *frame,
                                        uint16_t frameLength, bool appendAsciiTerminator)
{
  const uint8_t route = findUartRoute(destination);
  size_t written = 0;
  if (route == HTTP_ROUTE)
    return publishHttpProtocolReply(frame, frameLength) ? 0 : 4;

  if (route == UART_ROUTE_DEBUG)
  {
    written = Serial.write(frame, frameLength);
    if ((written != frameLength) ||
        (appendAsciiTerminator && (Serial.write('\r') != 1)))
    {
      Serial.println("[UART ROUTE] Echec transfert vers UART_DEBUG");
      return 4;
    }
    return 0;
  }
  if (route == UART_ROUTE_STM32)
  {
    written = Serial1.write(frame, frameLength);
    if ((written != frameLength) ||
        (appendAsciiTerminator && (Serial1.write('\r') != 1)))
    {
      Serial.println("[UART ROUTE] Echec transfert vers UART_STM32");
      return 4;
    }
    return 0;
  }
  if (route == ESPNOW_ROUTE)
  {
    if ((frame == nullptr) || (frameLength < 3))
    {
      Serial.println("[ESP-NOW ROUTE] Trame trop courte");
      return 2;
    }

    if ((frame[0] & 0x80) != 0)
    {
      if (frameLength < 4)
      {
        Serial.println("[ESP-NOW ROUTE] Trame binaire trop courte");
        return 2;
      }

      const uint8_t messageLength = frame[2];
      const uint16_t nativeFrameLength =
          static_cast<uint16_t>(messageLength) + 3;
      if ((messageLength < 4) || (messageLength > MAX_PAYLOAD + 4))
      {
        Serial.println("[ESP-NOW ROUTE] Longueur binaire invalide");
        return 2;
      }
      const bool hasCrc =
          (frameLength == nativeFrameLength + 1) && ((frame[3] & 0x80) != 0);
      if (((frameLength != nativeFrameLength) && !hasCrc) ||
          (frameLength > MSG_SIZE - 1))
      {
        Serial.println("[ESP-NOW ROUTE] Trame binaire invalide");
        return 2;
      }

      if (hasCrc)
      {
        uint8_t crc = 0;
        for (uint16_t i = 3; i < nativeFrameLength; ++i)
          crc += frame[i];
        if (crc != frame[nativeFrameLength])
        {
          Serial.println("[ESP-NOW ROUTE] CRC binaire incorrect");
          return 2;
        }
      }

      uint8_t node = 0;
      if (ident_node(destination, &node) != 0)
      {
        Serial.printf("[ESP-NOW ROUTE] Node %c non enregistre\n\r",
                      destination);
        return 3;
      }

      Message_Struct message = {};
      memcpy(&message, frame, nativeFrameLength);
      if (hasCrc)
        reinterpret_cast<uint8_t *>(&message)[3] &= 0x7F;
      const uint8_t result = envoi_data(message, node);
      if (result != 0 && result != 7)
        Serial.printf("[ESP-NOW ROUTE] Echec envoi au Node %c: %u\n\r",
                      destination, static_cast<unsigned>(result));
      return result == 7 ? 0 : result;
    }

    uint16_t bodyLength = frameLength - 2;
    if (appendAsciiTerminator && bodyLength > 0 &&
        frame[frameLength - 1] == '\r')
      --bodyLength;

    const bool interfaceAddress = destination == '4';
    const uint16_t messageLength = bodyLength + (interfaceAddress ? 0 : 1);
    if (messageLength < 3 || messageLength > MAX_PAYLOAD + 2)
    {
      Serial.println("[ESP-NOW ROUTE] Message ASCII invalide");
      return 2;
    }

    char message[MAX_PAYLOAD + 3] = {};
    if (interfaceAddress)
      memcpy(message, frame + 2, bodyLength);
    else
    {
      message[0] = static_cast<char>(destination);
      memcpy(message + 1, frame + 2, bodyLength);
    }

    const uint8_t result = envoi_mess_esp(message, frame[1]);
    if (result != 0)
      Serial.printf("[ESP-NOW ROUTE] Echec envoi message ASCII: %u\n\r",
                    static_cast<unsigned>(result));
    return result;
  }

  Serial.printf("[UART ROUTE] Destination '%c' absente de la table\n\r", destination);
  return 3;
}

static uint8_t envoie_mess_ASC_v(uint8_t emitter, const char *format,
                                 va_list args)
{
  if (format == NULL)
    return 1;


  char formatted[MSG_SIZE] = {};
  int formattedLength = vsnprintf(formatted, sizeof(formatted), format, args);
  if ((formattedLength < 1) || (formattedLength > (int)sizeof(formatted) - 2))
  {
    Serial.println("[UART TX] Message ASCII trop long ou format invalide");
    return 2;
  }

  if (log_detail>=3) Serial.printf("Envoi: lg=%d  %s\n\r", formattedLength, formatted);

  const bool hasTrailingCr = formatted[formattedLength - 1] == '\r';
  const uint8_t rawDestination = (uint8_t)formatted[0];
#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
  const uint8_t destination = rawDestination & 0x7F;
#else
  const uint8_t destination = rawDestination;
#endif
  if ((destination < 32) || (destination > 126))
  {
    Serial.println("[UART TX] Adresse de destination ASCII invalide");
    return 2;
  }

  const int payloadEnd = formattedLength - (hasTrailingCr ? 1 : 0);
  for (int i = 1; i < payloadEnd; ++i)
  {
    if (((uint8_t)formatted[i] < 32) || ((uint8_t)formatted[i] > 126))
    {
      Serial.println("[UART TX] Le payload ASCII contient un caractere invalide");
      return 2;
    }
  }

  uint8_t frame[MSG_SIZE] = {};
  frame[0] = destination;
  frame[1] = emitter;
  memcpy(&frame[2], &formatted[1], formattedLength - 1);
  const uint16_t frameLength = (uint16_t)formattedLength + 1;

  if (isLocalProtocolDestination(destination))
  {
    if (localDispatchDepth >= LOCAL_DISPATCH_MAX_DEPTH)
    {
      Serial.println("[UART ROUTE] Boucle locale 1 evitee");
      return 5;
    }

    St_Message_t localMessage = {};
    memcpy(localMessage.msg, frame, frameLength);
    localMessage.longueur = frameLength + 1;
    traitement_rx(localMessage);
    return 0;
  }

  return writeRoutedProtocolFrame(destination, (const uint8_t *)frame,
                                  frameLength, !hasTrailingCr);
}

uint8_t envoie_mess_ASC(uint8_t param, const char *format, ...)
{
  (void)param;
  va_list args;
  va_start(args, format);
  uint8_t result = envoie_mess_ASC_v(protocolLocalAddress(), format, args);
  va_end(args);
  return result;
}

uint8_t reponse_mess_ASC(const uint8_t* message_in,	const char* format, ...)
{
  //if ((request->longueur < 2))
  //  return 1;

  uint8_t emitter = protocolLocalAddress();
#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
  emitter |= (uint8_t)message_in[1] & 0x80;
#endif

  va_list args;
  va_start(args, format);
  uint8_t result = envoie_mess_ASC_v(emitter, format, args);
  va_end(args);
  return result;
}

// la longueur est le nb d'octets apres la longueur : x2RO
// 12OK :  31 02 4F 4B => B1 55 02 4F 4B (lg=2, en fait:5)
uint8_t envoie_mess_bin_source(uint8_t *mess, uint8_t emitter)
{
  if ((mess == NULL)) return 1;

	uint8_t payload_length = mess[1];
	const uint8_t has_crc = (mess[2] & 0x80) != 0;
	uint16_t frame_length = (uint16_t)payload_length + 2 + has_crc;

	if ((payload_length < 2) || (frame_length >= MSG_SIZE - 1)) {
		return 2; // Erreur : dépassement de buffer
	}

  const uint8_t destination = (uint8_t)mess[0] & 0x7F;
  const uint8_t *payload = (const uint8_t *)&mess[2];

	// decalage pour insérer l'emetteur
	//memcpy(mess.data+1, buf, len); // decalage de 11TE
	memmove(&mess[1], &mess[0], frame_length);
	frame_length++; // pour emetteur  : 5
  mess[0] = destination | 0x80;
  mess[1] = emitter;
  mess[2] = payload_length;

  /*uint8_t frame[MSG_SIZE] = {};
  frame[0] = destination | 0x80;
  frame[1] = emitter;
  frame[2] = ;
  memcpy(&frame[3], payload, payloadLength);*/

  if (has_crc)
  {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < payload_length; ++i)
      crc += payload[i];
    mess[3 + payload_length] = crc;
  }

  if (isLocalProtocolDestination(destination))
  {
    if (localDispatchDepth >= LOCAL_DISPATCH_MAX_DEPTH)
    {
      Serial.println("[UART ROUTE] Boucle locale 2 evitee");
      return 5;
    }

    St_Message_t localMessage = {};
    memcpy(localMessage.msg, mess, frame_length);
    localMessage.longueur = frame_length;
    traitement_rx(localMessage);
    return 0;
  }

  return writeRoutedProtocolFrame(destination, mess, frame_length, false);
}

// la longueur est le nb d'octets apres le code message : x2ROK
uint8_t envoie_mess_bin(uint8_t *mess)
{
  return envoie_mess_bin_source(mess, protocolLocalAddress());
}

static uint8_t reponse_mess_bin(uint8_t *request, uint8_t *mess)
{
  //if ((request == NULL) || (request->longueur < 2) || (mess == NULL))
  //  return 1;

  uint8_t emitter = protocolLocalAddress();
#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
  emitter |= (uint8_t)request[1] & 0x80;
#endif
  return envoie_mess_bin_source(mess, emitter);
}

static bool sendProtocolTimestamp(uint8_t *request,
                                 uint8_t destination, uint32_t timestamp)
{
  uint8_t payload[7] = {
    'H', 'E', 'S',
    (uint8_t)timestamp,
    (uint8_t)(timestamp >> 8),
    (uint8_t)(timestamp >> 16),
    (uint8_t)(timestamp >> 24)
  };
  uint8_t message[10] = {};
  message[0] = (char)destination;
  message[1] = (char)sizeof(payload);
  memcpy(&message[2], payload, sizeof(payload));
  return reponse_mess_bin(request, message) == 0;
}

static bool tryReceiveDateTimeMessage(const char *message)
{
  if (message == NULL)
    return false;

  size_t length = strlen(message);
  if ((length >= 3) && (memcmp(message, "HEH", 3) == 0))
  {
    if ((length != 9) || !setProtocolTime((const uint8_t *)&message[3]))
      Serial.println("[TIME] HEH invalide (attendu HEHhhmmss)");
    return true;
  }
  if ((length >= 3) && (memcmp(message, "HED", 3) == 0))
  {
    if ((length != 9) || !setProtocolDate((const uint8_t *)&message[3]))
      Serial.println("[TIME] HED invalide (attendu HEDjjmmaa)");
    return true;
  }
  return false;
}

void recep_message(char *messa) // recept_uart
{
  if (tryReceiveDateTimeMessage(messa))
    return;

  uint8_t type;
  uint8_t res;
  char reg[11];
  char data[200];  // Variable pour stocker ce qu'il y a après ":"
  data[0]='\0';
  uint8_t err=1;
  uint8_t len = strlen(messa);
  if (len >= sizeof(data)) len = sizeof(data) - 1;  // Évite un dépassement
  //uint8_t a_param=0;  // 0 ou 1 : paramètre ou non
  //uint16_t param=0;

  if ((messa[0]=='A') || ((messa[0]>='1') && (messa[0]<='4')))
  {
    #ifndef Sans_securite
      if (xTimer_Securite != NULL)
      {
          xTimerStop(xTimer_Securite,100);
          xTimerChangePeriod(xTimer_Securite,(uint32_t)15*60*(1000/portTICK_PERIOD_MS),100);
          xTimerStart(xTimer_Securite,100);  // permet de couper la securite au bout de 2 minutes
      }
    #endif
    cpt_securite = 1;
  }

  if (messa[0]=='A')  // AREICV:23
  {
      char *ptr = strchr(messa, ':');
      if (ptr != NULL)
      {  // Action avec paramètre
        //a_param=1;
        size_t len_data = strlen(ptr);
        if (len-len_data-1 >= sizeof(reg)) err=1;
        else
        {
          memcpy(reg, messa+1, len-len_data-1); //9-3-1=5
          reg[len-len_data-1] = '\0';
          if ((len_data>1) && (len_data < sizeof(data)))
          {
            memcpy(data, ptr+1, len_data-1);
            data[len_data-1] = '\0';
            Serial.printf("lg_tot:%i lg_data:%i\n\r", len, len_data-1);
            err=0;
          }
        }
      }
      else // Action sans paramètre
      {
        if ((len < sizeof(reg)) && (len))
        {
          memcpy(reg, messa+1, len-1);
          reg[len-1] = '\0';
          err=0;
        }
      }
      if (!err)  // pas d'erreur
      {
        if (log_detail>=4) Serial.printf("Action:%s %s\n\r", reg, data);
        uint16_t numericData = 0;
        if (Extract_numerique(reinterpret_cast<const uint8_t *>(data),
                               numericData))
        {
          res = requete_Set_Action(reg, numericData);
          if (log_detail>=4) Serial.printf(" %s\n\r", buffer_dmp);
        }
        else
        {
          res = 1;
          //Serial.printf("[ACTION] Valeur numerique invalide: %s\n\r", data);
        }
      }
  }
  else  // message type 1 à 4
  {
    err=0;
    if (messa[1] != '-') err=1;
    type = messa[0]-'0';
    if (!type || type>4) err=1;
    if (!err)
    {
      char *ptr = strchr(messa, ':');
      /*uint8_t i;
      for (i=0; i<10; i++)
        Serial.printf("%02X ", messa[i]);
      Serial.println();*/
      if (ptr != NULL) {  // ------------ Set  2-4:60
          Serial.println("SET");
          ptr++;  // Avance après le ":"
          size_t len_data = strlen(ptr);  // Taille réelle du texte à copier =>2
          if (len_data >= sizeof(data)) len_data = sizeof(data) - 1;  // Évite un dépassement
          if (len-len_data-2 > sizeof(reg))
            err=1;
          else
          {
            memcpy(reg, messa+2, len-len_data-3);
            reg[len-len_data-3] = '\0';
            //uint8_t lg = len-len_data-2;
            //Serial.println(lg);
            memcpy(data, ptr, len_data);
            data[len_data] = '\0';
            res = requete_Set(type, reg, data);
            Serial.printf("Set: res:%i type:%i %s=%s \n\r", res, type, reg, data);
          }
      }
      else  // ------------ get
      {
        if (len<12)   // lg 9 max pour le registre
        {
          memcpy(reg, messa+2, len-2);
          reg[len-2] = '\0';
          if (type<4) {
            float valeur;
            res = requete_Get(type, reg, &valeur);
            Serial.printf("lecture %i-%s : %f\n\r", type, reg, valeur);
          }
          else  {  // type=4
            char valeur_S[50];
            res = requete_Get_String(type, reg, valeur_S);
            Serial.printf("lecture %i-%s : %s\n\r", type, reg, valeur_S);
          }
        }
      }
    }
  }
}

static bool decodeBinaryProtocolFrame(St_Message_t *message)
{
  if ((message == NULL) || (message->longueur < 2) ||
      (message->longueur > MSG_SIZE))
  {
    Serial.printf("[] Longueur de message invalide\n\r");
    return false;
  }

  uint8_t *data = (uint8_t *)message->msg;
  const uint16_t wireLength = message->longueur;
  if ((data[0] & 0x80) == 0)
    return true;

  if (wireLength < 5)
  {
    Serial.printf("[] Entete binaire invalide\n\r");
    return false;
  }

  const uint8_t payloadLength = data[2];
  const bool hasCrc = (data[3] & 0x80) != 0;
  const uint16_t expectedWireLength =
      (uint16_t)payloadLength + 3 + (hasCrc ? 1 : 0);
  if ((payloadLength < 2) || (wireLength != expectedWireLength))
  {
    Serial.printf("[] Longueur binaire incoherente %i %i\n\r", wireLength, expectedWireLength);
    return false;
  }

  if (hasCrc)
  {
    uint8_t crc = 0;
    for (uint16_t i = 3; i < wireLength - 1; i++)
      crc += data[i];
    if (crc != data[wireLength - 1])
    {
      Serial.printf("[] CRC binaire incorrect\n\r");
      return false;
    }
    data[3] &= 0x7F;
  }

  memmove(&data[2], &data[3], payloadLength);
  const uint16_t decodedLength = (uint16_t)payloadLength + 2;
  data[decodedLength] = '\0';
  //message->longueur = decodedLength ;
  return true;
}

void recep_message1(St_Message_t * messa) // recept_uart1
{
  if ((messa == NULL) || (messa->longueur < 2) || (messa->longueur > MSG_SIZE))
  {
    Serial.println("[UART1] Longueur de message invalide");
    return;
  }

  uint8_t *message = (uint8_t *)messa->msg;
  const bool binaryFrame = (message[0] & 0x80) != 0;
  if (!binaryFrame && ((messa->longueur - 1) < 4))
  {
    if (log_detail>=3) Serial.println("[UART1] Trame ASCII invalide");
    return;
  }

  #if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
      if (((message[0] & 0x7F) == UART_ADDRESS_STM32) ||
          ((message[0] & 0x7F) == My_Address))
        message[0] = (message[0] & 0x80) | UART_ADDRESS_ESP;
  #endif

  traitement_rx(*messa);
}

static bool traitementHeureDate(uint8_t *message_in, uint8_t messageLength) // messageLength : HHLH -> 5
{

  auto sendAsciiTimeReply = [message_in](uint8_t destination, const char *code, const char *value) {
    if (reponse_mess_ASC(message_in, "%c%s:%s", destination, code, value) != 0)
      Serial.println("[TIME] Echec envoi reponse ASCII");
  };

  //if (log_detail>=3) Serial.printf("[TIME] traitementHeureDate: messageLength=%d\n\r", messageLength);

  const bool binaryFrame = (message_in[0] & 0x80) != 0;
  if ((messageLength < 6) || (message_in[2] != 'H'))
    return false;

  if (message_in[3] == 'E')
  {
    if (message_in[4] == 'H')
    {
      if (!binaryFrame && (messageLength == 12) && setProtocolTime(&message_in[5]))
        Serial.println("[TIME] Heure mise a jour par HEH");
      else
        Serial.println("[TIME] HEH invalide (attendu HEHhhmmss)");
      return true;
    }
    if (message_in[4] == 'D')
    {
      if (!binaryFrame && (messageLength == 12) && setProtocolDate(&message_in[5]))
        Serial.println("[TIME] Date mise a jour par HED");
      else
        Serial.println("[TIME] HED invalide (attendu HEDjjmmaa)");
      return true;
    }
    if (message_in[4] == 'S')
    {
      if (binaryFrame && (messageLength == 10))
      {
        uint32_t timestamp = (uint32_t)message_in[5] |
                             ((uint32_t)message_in[6] << 8) |
                             ((uint32_t)message_in[7] << 16) |
                             ((uint32_t)message_in[8] << 24);
        if (setProtocolTimestamp(timestamp))
          Serial.printf("[TIME] Timestamp HES applique: %lu\n\r", (unsigned long)timestamp);
        else
          Serial.println("[TIME] Echec application du timestamp HES");
      }
      else
        Serial.println("[TIME] HES invalide (timestamp binaire de 32 bits requis)");
      return true;
    }
  }
  else if ((message_in[3] == 'L') && (messageLength == 6))
  {
    if (message_in[4] == 'H')  // HLH
    {
      time_t now = time(nullptr);
      struct tm localTime = {};
      if ((init_time != 0) && (now != (time_t)-1) && (localtime_r(&now, &localTime) != NULL))
      {
        char value[20];
        snprintf(value, sizeof(value), "%04d-%02d-%02d %02d:%02d:%02d",
                 localTime.tm_year + 1900, localTime.tm_mon + 1, localTime.tm_mday,
                 localTime.tm_hour, localTime.tm_min, localTime.tm_sec);
        sendAsciiTimeReply((uint8_t)message_in[1], "HLH", value);
      }
      else
        sendAsciiTimeReply((uint8_t)message_in[1], "HLH", "TIME_UNSET");
      return true;
    }
    if (message_in[4] == 'D')  // HLD
    {
      time_t now = time(nullptr);
      struct tm localTime = {};
      if ((init_time != 0) && (now != (time_t)-1) && (localtime_r(&now, &localTime) != NULL))
      {
        char value[11];
        snprintf(value, sizeof(value), "%04d-%02d-%02d",
                 localTime.tm_year + 1900, localTime.tm_mon + 1, localTime.tm_mday);
        sendAsciiTimeReply((uint8_t)message_in[1], "HLD", value);
      }
      else
        sendAsciiTimeReply((uint8_t)message_in[1], "HLD", "TIME_UNSET");
      return true;
    }
    if (message_in[4] == 'S')  // HLS
    {
      time_t now = time(nullptr);
      uint32_t timestamp = (now > 0) ? (uint32_t)now : 0;
      if (sendProtocolTimestamp(message_in, message_in[1] & 0x7F, timestamp))
      {
        if (log_detail>=3) Serial.printf(" [TIME] HLS: timestamp %lu transmis\n\r", (unsigned long)timestamp);
      }
      else
        Serial.println(" [TIME] HLS: echec de transmission vers l'emetteur");
      return true;
    }
  }

  return false;
}

//long mess ascii :  DEHLHcr => 6
// long mess binaire : 6 -> DE3HLH 
void traitement_rx(St_Message_t& mess)
{
  uint8_t *message_in = (uint8_t *)mess.msg;
  // La longueur declaree doit tenir dans le tampon de traitement.
  if ((message_in==NULL) || (mess.longueur < 5) || (mess.longueur > MSG_SIZE))
    return;

  const bool binaryFrame = (message_in[0] & 0x80) != 0;
  // Le bit fort distingue le binaire; les sept autres bits portent la destination.
  // Toutes les entrees incluent le NUL final dans longueur.


  const uint8_t destination = message_in[0] & 0x7F;
  const uint8_t local = isLocalProtocolDestination(destination);  // 0:indéfini 1:local
  const uint8_t route = findUartRoute(destination); // 0:indéfini 1,2:uart 3:http 4:esp_now

#ifndef END_NODE
  const uint8_t emetteur = message_in[1] & 0x7F;
  const bool recuEspNow = mess.interface == ESPNOW_ROUTE;
  const bool ackLocal =
      recuEspNow && (destination == My_Address) && (message_in[3] == 'K');
  const bool emetteurExclu =
      (emetteur == protocolLocalAddress()) ||
      (emetteur == (My_Address & 0x7F)) ||
      (emetteur == UART_ADDRESS_ESP) ||
      ((emetteur >= '+') && (emetteur <= '5'));
  const bool receptionExterne =
      recuEspNow ||
      ((mess.interface != HTTP_ROUTE) && (localDispatchDepth == 0));

  if (receptionExterne && !ackLocal && !emetteurExclu)
  {
    uint8_t node = 0;
    if (conversion_node(emetteur, &node) != 1)
    {
      Node[node].nb_mess_recu++;
    }
    else
      Serial.printf("[PROTO RX] Impossible d'enregistrer le node %c\n\r",
                    emetteur);
  }
#endif


  if (log_detail >= 3)
  {
    if (binaryFrame)
    {
      Serial.printf("Recu :lg=%u ", static_cast<unsigned>(mess.longueur));
      if (!local) Serial.printf("route=%i ", route);

      uint16_t longueur_affichage = mess.longueur;
      if (longueur_affichage > 0 &&
          message_in[longueur_affichage - 1] == '\r')
        --longueur_affichage;

      for (uint8_t i = 0; i < 4 && i < longueur_affichage; ++i)  // affichage 3 premiers Ascii
        { if (i!=2) Serial.printf("%c", message_in[i]&0x7F); }

      for (uint16_t i = 4; i < longueur_affichage; ++i)
      {
        Serial.printf(" ");
        if ((message_in[i] >= 0x20) && (message_in[i] <= 0x7E))
          Serial.printf("%c", message_in[i]&0x7F);
        Serial.printf("%02X", message_in[i]);
      }
      Serial.println();
    }
    else
    {
      Serial.printf("Recu :lg=%u ", static_cast<unsigned>(mess.longueur));
      if (!local) Serial.printf("route=%i ", route);
      uint16_t longueur_affichage = mess.longueur;
      if (longueur_affichage > 0 &&
          message_in[longueur_affichage - 1] == '\r')
        --longueur_affichage;
      Serial.write(message_in, longueur_affichage);
      Serial.println();
    }
  }



  // Router la trame brute avant tout decodage pour ne pas modifier le message.
  if ((!local) && (route))
  {
    const bool appendAsciiTerminator =
        !binaryFrame && ( message_in[mess.longueur] != '\r');
    const uint8_t routeResult = writeRoutedProtocolFrame(destination, message_in, mess.longueur, appendAsciiTerminator);
    if (routeResult != 0)
      Serial.printf("[UART ROUTE] Echec reroutage destination '%c': %u\n\r",
                    destination, static_cast<unsigned>(routeResult));
    return;
  }


  // Le decodage binaire pour traitement local : verif 
  if (binaryFrame && !decodeBinaryProtocolFrame(&mess))
    return;

  message_in = (uint8_t *)mess.msg;
  const uint8_t longueur_m = mess.longueur;
  if (local)
  {
    // Evite les boucles si une commande locale genere une autre commande locale.
    if (localDispatchDepth >= LOCAL_DISPATCH_MAX_DEPTH)
    {
      Serial.println("[UART ROUTE] Boucle locale 3 evitee");
      return;
    }

    localDispatchDepth++;
    uint8_t res=0;
    // Le transfert de fichier LoRa peut consommer le message avant le traitement protocolaire.
    #ifdef ENVOI_LORA
       // A pour Ack et Y pour message long
       res = traitement_fichier_lora(&mess) ;  // transfert de fichier - messages long
    #endif

    // Le parseur applicatif ne prend la main que si aucun transfert de fichier ne l'a traite.
    if (!res)
    {

      // -----------------  AAAAAAAAA   --------------------  Actions

      // Format d'action : A + trigramme ASCII + valeur decimale.
      if (message_in[2] == 'A')
      {
        // transfert du trigramme d'action vers reg
        char reg[4] = {};
        uint8_t validAction=true;

        for (uint8_t i = 0; i < 3; ++i)
        {
          const uint8_t character = message_in[3 + i];
          if ((character < 0x20) || (character > 0x7E))  validAction = false;
          reg[i] = static_cast<char>(character);
        }

        // extraction du numerique à partir de la position 6
        uint16_t data = 0;
        Extract_numerique(message_in+6, data);

        if (validAction)
        {
          if (log_detail >= 4)  Serial.printf("Action:%s data:%u\n\r", reg, static_cast<unsigned>(data));
          buffer_dmp[0]=0;
          res = requete_Set_Action(reg, data);
          if (buffer_dmp[0])
              reponse_mess_ASC(message_in, "%c%s", message_in[1] & 0x7F, buffer_dmp);
          if (log_detail >= 4)  Serial.printf(" %s\n\r", buffer_dmp);
        }
        else
        {
          Serial.printf("[ACTION] mauvais format %i\n\r", validAction);
        }
      }

      // ----------------   CCCCCCCCC   -------------------- Capteur

      if (message_in[2] == 'C')
      {
        Capteur_message_recu(mess);
      }

      // --------------   HHHHHHHHHHH  -------------------  Heure/date

      if (message_in[2] == 'H')
      {
				//if (log_detail>=3) Serial.printf("longueur traitee:%i\n\r", longueur_m);

        traitementHeureDate(message_in, longueur_m); // Date et Heure HLH, HLD, HLS, HEH, HED, HES
      }

     // -------------  NNNNNNNNNNNNNNNNNNNNNNNNN ----------------------------------


      if ((longueur_m >= 5) && (message_in[2] == 'N') &&
          (message_in[3] == 'L') && (message_in[4] == 'i'))
      {
        const time_t timestamp_now = time(nullptr);
        const bool timestamp_valide =
            init_time != 0 && timestamp_now > 0 &&
            static_cast<uint64_t>(timestamp_now) <= UINT32_MAX;
        const uint32_t timestamp32_now =
            timestamp_valide ? static_cast<uint32_t>(timestamp_now) : 0;
        uint8_t nodes_found = 0;
        for (uint8_t i = 0; i < NB_NODES; ++i)
        {
          if (Node[i].Add_node == 0)
            continue;

          ++nodes_found;
          char elapsedTime[32];
          if (!timestamp_valide ||
              Node[i].dernier_timestamp_reçu == 0 ||
              Node[i].dernier_timestamp_reçu > timestamp32_now)
          {
            snprintf(elapsedTime, sizeof(elapsedTime), "inconnue");
          }
          else
          {
            const uint64_t elapsedSeconds =
                timestamp32_now - Node[i].dernier_timestamp_reçu;
            if (elapsedSeconds < 150ULL)
            {
              snprintf(elapsedTime, sizeof(elapsedTime), "%llu seconde%s",
                       static_cast<unsigned long long>(elapsedSeconds),
                       elapsedSeconds == 1ULL ? "" : "s");
            }
            else if (elapsedSeconds < 150ULL * 60ULL)
            {
              const uint64_t elapsedMinutes = elapsedSeconds / 60ULL;
              snprintf(elapsedTime, sizeof(elapsedTime), "%llu minute%s",
                       static_cast<unsigned long long>(elapsedMinutes),
                       elapsedMinutes == 1ULL ? "" : "s");
            }
            else if (elapsedSeconds < 70ULL * 60ULL * 60ULL)
            {
              const uint64_t elapsedHours = elapsedSeconds / (60ULL * 60ULL);
              snprintf(elapsedTime, sizeof(elapsedTime), "%llu heure%s",
                       static_cast<unsigned long long>(elapsedHours),
                       elapsedHours == 1ULL ? "" : "s");
            }
            else
            {
              const uint64_t elapsedDays =
                  elapsedSeconds / (24ULL * 60ULL * 60ULL);
              snprintf(elapsedTime, sizeof(elapsedTime), "%llu jour%s",
                       static_cast<unsigned long long>(elapsedDays),
                       elapsedDays == 1ULL ? "" : "s");
            }
          }

          const uint8_t sendResult = reponse_mess_ASC(
              message_in, "%cNLi:%u,Add:%c,type::%u,msg:%u,St:%u,Time:%s,Head:%u,Tail:%u",
              message_in[1] & 0x7F, static_cast<unsigned>(i),
              static_cast<char>(Node[i].Add_node),
              static_cast<unsigned>(Node[i].type_node),
              static_cast<unsigned>(Node[i].nb_mess_recu),
              static_cast<unsigned>(Node[i].Nstatut),
              elapsedTime,
              static_cast<unsigned>(Node[i].head),
              static_cast<unsigned>(Node[i].tail));
          if (sendResult != 0)
            Serial.printf("[NLi] Echec envoi infos node index %u, erreur %u\n\r",
                          static_cast<unsigned>(i),
                          static_cast<unsigned>(sendResult));
        }

        if ((nodes_found == 0) &&
            (reponse_mess_ASC(message_in, "%cNLi:EMPTY",
                              message_in[1] & 0x7F) != 0))
          Serial.println("[NLi] Echec envoi reponse liste vide");

        localDispatchDepth--;
        return;
      }

      //  -------------   TTTTTTTTTTTT ---------------

      if ((longueur_m >= 5) && (message_in[2] == 'T'))  //  Test
      {
        if (message_in[3] == '1')  // T12T2  -> envoie message 2T2
        {
          uint8_t testMessageLength = longueur_m - 4;
          if ((testMessageLength < 4) ||  ((message_in[longueur_m - 1] != car_fin_trame) && (message_in[longueur_m - 1] )))
            Serial.printf("[UART RX] Trame T1 invalide lg:%d car:%d\n\r", longueur_m, message_in[longueur_m - 1]);
          else 
            reponse_mess_ASC(message_in, "%.*s", (int)testMessageLength, (const char *)(message_in + 4));
        }
        if ((message_in[3] == '2') )  // T2 (lg=5) -> renvoie T3 ascii
        {
          reponse_mess_ASC(message_in, "%cT3", message_in[1] & 0x7F) ;
        }
        if ((message_in[3] == '3') )  // T3  -> envoie T3OK
        {
          reponse_mess_ASC(message_in, "2T3OK") ;
        }
        if ((message_in[3] == '4') )  // T4 -> renvoie T3 binaire
        {
              uint8_t messag[10];
							messag[0] = message_in[1];
							messag[2] = 'T';
              messag[3] = '3';
              messag[1] = 2;
							reponse_mess_bin(message_in, messag);  // binaire
        }
        if ((message_in[3] == '5') && (message_in[4] == 'R'))
        {
          uint8_t commandLength = longueur_m;
          if (commandLength &&
              ((message_in[commandLength - 1] == '\r') ||
               (message_in[commandLength - 1] == '\n') ||
               (message_in[commandLength - 1] == '\0')))
            --commandLength;

          if (commandLength != 9 ||
              message_in[5] < '0' || message_in[5] > '9' ||
              message_in[6] < '0' || message_in[6] > '9' ||
              message_in[7] < '0' || message_in[7] > '9' ||
              message_in[8] < '0' || message_in[8] > '9')
          {
            reponse_mess_ASC(message_in, "%cT5R:ERR format",
                             message_in[1] & 0x7F);
          }
          else
          {
            const uint8_t frameCount = message_in[5] - '0';
            const uint16_t payloadLength =
                (uint16_t)(message_in[6] - '0') * 100U +
                (uint16_t)(message_in[7] - '0') * 10U +
                (uint16_t)(message_in[8] - '0');

            if ((payloadLength < 2) || (payloadLength > 106))
            {
              reponse_mess_ASC(message_in, "%cT5R:ERR taille 002-106",
                               message_in[1] & 0x7F);
            }
            else
            {
              uint8_t packet[MSG_SIZE] = {};
              packet[0] = UART_ADDRESS_STM32;
              packet[1] = (uint8_t)payloadLength;
              uint8_t sentCount = 0;
              uint8_t sendStatus = 0;

              for (uint8_t frame = 0; frame < frameCount; ++frame)
              {
                packet[2] = 'T';
                packet[3] = 'U';
                for (uint16_t i = 2; i < payloadLength; ++i)
                  packet[2 + i] = (uint8_t)random(0, 256);

                sendStatus = envoie_mess_bin_source(
                    packet, protocolLocalAddress());
                if (sendStatus != 0)
                  break;
                ++sentCount;

                if (frame + 1 < frameCount)
                  vTaskDelay(pdMS_TO_TICKS(20));
              }

              if (sendStatus == 0)
                reponse_mess_ASC(message_in, "%cT5R:%u/%u %uB OK",
                                 message_in[1] & 0x7F, sentCount, frameCount,
                                 (unsigned)payloadLength);
              else
                reponse_mess_ASC(message_in, "%cT5R:%u/%u ERR%u",
                                 message_in[1] & 0x7F, sentCount, frameCount,
                                 sendStatus);
            }
          }
        }
      }

      // ********************************   VVVVVVVVVVVVVVVVV  ********************

      if ((message_in[2] == 'V') && (message_in[3] == 'L') &&
          (message_in[4] == 'F') && (longueur_m >= 7) && (longueur_m <= 8))    // VLF
      {
          uint8_t id = 0;
          uint8_t digits = longueur_m - 6;
          uint8_t valid = 1;
          for (uint8_t i = 0; i < digits; ++i)
          {
              uint8_t c = message_in[5 + i];
              if (c < '0' || c > '9') valid = 0;
              else id = (uint8_t)(id * 10 + c - '0');
          }
          char value[PARAM_VALUE_MAX + 1];
          Param *parameter = valid ? findParameterByOrder(id) : nullptr;
          if (parameter != nullptr &&
              parametre_lire(id, value, sizeof(value)) == 0)
              reponse_mess_ASC(message_in, "%cVLF%u(%s):%s",
                               message_in[1], id, parameter->key, value);
          else if (parameter != nullptr)
              reponse_mess_ASC(message_in, "%cVLF%u(%s):ERR",
                               message_in[1], id, parameter->key);
          else
              reponse_mess_ASC(message_in, "%cVLF%u:ERR", message_in[1], id);
      }
      else if ((message_in[2] == 'V') && (message_in[3] == 'E') &&
                (message_in[4] == 'F') && (longueur_m >= 9))           // VEF
      {
          uint8_t id = 0, digits = 0, i = 5;
          while (i < longueur_m - 1 && digits < 2 &&
                  message_in[i] >= '0' && message_in[i] <= '9')
          {
              id = (uint8_t)(id * 10 + message_in[i++] - '0');
              ++digits;
          }
          uint8_t ok = 0;
          if (digits && i < longueur_m - 1 && message_in[i++] == ':')
          {
              char value[PARAM_VALUE_MAX + 1];
              size_t value_length = longueur_m - i - 1;
              if (value_length <= PARAM_VALUE_MAX)
              {
                  memcpy(value, &message_in[i], value_length);
                  value[value_length] = '\0';
                  ok = (parametre_ecrire(id, value) == 0);
                  // mise à jour des variables particulières
                  //if (ok && parametre_correspond_variable(id, &log_detail))
                  //    set_log_level(log_detail);
              }
          }
          reponse_mess_ASC(message_in, "%cVEF%u:%s", message_in[1], id,
                          ok ? "OK" : "ERR");
      }

      //-------------- WWWWWWWWWWWWw -------------------------

      if ((longueur_m >= 5) && (message_in[2] == 'W') &&
          (message_in[3] == 'L') && (message_in[4] == 'T'))  // WLT : liste transferts de fichiers en cours
      {
        uint8_t commandLength = longueur_m;
        while (commandLength > 0 &&
               (message_in[commandLength - 1] == '\r' ||
                message_in[commandLength - 1] == '\n' ||
                message_in[commandLength - 1] == '\0'))
          --commandLength;

        if (commandLength != 6 || message_in[5] != 'r')
        {
          reponse_mess_ASC(message_in, "%cWLT :ERR format",
                           message_in[1] & 0x7F);
        }
        else
        {
          #ifdef ENVOI_LORA
                    uint8_t transferNode = 0;
                    uint32_t totalSize = 0;
                    uint32_t receivedSize = 0;
                    const uint8_t transferStatus =
                        obtenir_infos_transfert_fichier_lora(
                            &transferNode, &totalSize, &receivedSize);
          #else
                    const uint8_t transferStatus = 1;
          #endif
          if (transferStatus == 1)
            reponse_mess_ASC(message_in, "%cWLT :aucun transfert",
                             message_in[1] & 0x7F);
          else if (transferStatus != 0)
            reponse_mess_ASC(message_in, "%cWLT :ERR lecture",
                             message_in[1] & 0x7F);
          else
          {
            const uint32_t received =
                (receivedSize > totalSize) ? totalSize : receivedSize;
            const uint32_t sizeInTenthsOfKo =
                static_cast<uint32_t>(
                    (static_cast<uint64_t>(totalSize) + 50U) / 100U);
            const uint32_t progress =
                totalSize == 0
                    ? 0
                    : static_cast<uint32_t>(
                          (static_cast<uint64_t>(received) * 100U) /
                          totalSize);
            reponse_mess_ASC(
                message_in, "%cWLT :Node:%c %lu,%luko %lu%%",
                message_in[1] & 0x7F, static_cast<char>(transferNode),
                static_cast<unsigned long>(sizeInTenthsOfKo / 10U),
                static_cast<unsigned long>(sizeInTenthsOfKo % 10U),
                static_cast<unsigned long>(progress));
          }
        }
        localDispatchDepth--;
        return;
      }

      if ((longueur_m >= 5) && (message_in[2] == 'W') &&
          (message_in[3] == 'E') && (message_in[4] == 'Z'))   // WEZ  Annulation transfert fichier
      {
        uint8_t commandLength = longueur_m;
        while (commandLength > 0 &&
               (message_in[commandLength - 1] == '\r' ||
                message_in[commandLength - 1] == '\n' ||
                message_in[commandLength - 1] == '\0'))
          --commandLength;

        if (commandLength != 6 ||
            message_in[5] < '!' || message_in[5] > '~')
        {
          reponse_mess_ASC(message_in, "%cWEZ:ERR format",
                           message_in[1] & 0x7F);
        }
        else
        {
          #ifdef ENVOI_LORA
                    const uint8_t cancelResult =
                        annuler_reception_fichier_lora(message_in[5] & 0x7F);
          #else
                    const uint8_t cancelResult = 1;
          #endif
          if (cancelResult == 0)
            reponse_mess_ASC(message_in, "%cWEZ%c:OK",
                             message_in[1] & 0x7F, message_in[5]);
          else if (cancelResult == 1)
            reponse_mess_ASC(message_in, "%cWEZ%c:INACTIF",
                             message_in[1] & 0x7F, message_in[5]);
          else
            reponse_mess_ASC(message_in, "%cWEZ%c:ERR annulation",
                             message_in[1] & 0x7F, message_in[5]);
        }
        localDispatchDepth--;
        return;
      }

      traitement_rx_appli(message_in, longueur_m);


    }

    localDispatchDepth--;
    return;
  }

}

void debounceCallback(TimerHandle_t xTimer)
{
    bool needRestart = false;
    //debounceFlag = true;
    for (int i = 0; i < BTN_COUNT; i++) {
        int buttonState = digitalRead(BTN_PIN[i]);  // Lire la pin actuelle
        Serial.printf("bout:%i etat:%i masq:%i\n\r", i, buttonState, init_masquage);
        // Incrémenter/décrémenter le compteur en fonction de l'état lu
        if (buttonState == LOW) {
            if (pressCounter[i] < VALIDATION_COUNT) pressCounter[i]++;
        } else {
            if (pressCounter[i] > 0) pressCounter[i]--;
        }

        // Vérification si l'état a changé et atteint un seuil
        if (pressCounter[i] == VALIDATION_COUNT && stableButtonState[i] != LOW) {
            stableButtonState[i] = LOW;
            //Serial.printf("Btn %d On !\n\r", i); // peut planter
            if (!init_masquage) { // masquage les 30 premières secondes
              systeme_eve_t evt = { EVENT_GPIO_ON, (uint32_t)i};
              if (xQueueSend(eventQueue, &evt, 0) != pdTRUE)
              {
                if (erreur_queue<5) num_err_queue[erreur_queue]=10;
                erreur_queue++;
              }
            }
        }
        else if (pressCounter[i] == 0 && stableButtonState[i] != HIGH)
        {
            stableButtonState[i] = HIGH;
            //Serial.printf("Btn %d off00 !\n\r", i);
            if (!init_masquage) { // masquage les 30 premières secondes
              systeme_eve_t evt = { EVENT_GPIO_OFF, (uint32_t)i };
              if (xQueueSend(eventQueue, &evt, 0) != pdTRUE)
              {
                if (erreur_queue<5) num_err_queue[erreur_queue]=11;
                erreur_queue++;
              }
            }
        }

        // Si l'état n'est pas encore stabilisé, on doit relancer le timer
        if (pressCounter[i] > 0 && pressCounter[i] < VALIDATION_COUNT) {
            needRestart = true;
        }
    }

    // Relancer le timer si au moins un bouton est en phase de stabilisation
    if (needRestart) {
        xTimerStart(debounceTimer, 0);
    }
}

void checkPartitions()
{
  #ifdef DEBUG
    Serial.println("Table des partitions:");

    esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_ANY, ESP_PARTITION_SUBTYPE_ANY, NULL);
    while (it != NULL) {
        const esp_partition_t *p = esp_partition_get(it);
        Serial.printf("Type: %02X, Sous-type: %02X, Nom: %s, Taille: %lu octets, Adresse: 0x%lX\n\r", p->type, p->subtype, p->label, p->size, p->address);
        it = esp_partition_next(it);
    }
  #endif
}

// trouve page flash en cours et index dans la page
void getActiveIndex(uint8_t * page, uint16_t *index)
{
  uint8_t flag1, flag2;  // FF:vierge  0:plein 1:en cours
  uint8_t data;
  esp_partition_read(logPartition, 0, &flag1, 1);
  esp_partition_read(logPartition, PAGE_SIZE, &flag2, 1);

  if (flag1 == 0xFF && flag2 == 0xFF)  // Page flash vierge
  {
    // on active la premiere page
    data=1;
    esp_partition_write(logPartition, 0, &data, 1);
    *page=1;
    *index=1;
  }
  else
  {
    if (flag1 == 0x01) // en cours
    {
      *page = 1;
      *index = trouve_index(0);
    }
    else
    {
      if (flag2 == 0x01) // en cours
      {
        *page = 2;
        *index = trouve_index(1);
      }
      else
      {
        *page=1;  // efface page 1
        *index=1;
        esp_partition_erase_range(logPartition, 0, PAGE_SIZE);
        Serial.println("page 1 effacee");
        data = 1;
        esp_partition_write(logPartition, 0, &data, 1);
      }
    }
  }
  if (log_detail>=4) Serial.printf("get index : page:%i index:%i\n\r", *page, *index);
}

// trouve index dans page 0 ou 1
uint16_t trouve_index (uint8_t page)
{
  //esp_err_t err;
  uint16_t index=0;

    char buffer[4];
    uint16_t i;
    for (i=1; i<=NB_ENTRY; i++)
    {
      int addr = (page * PAGE_SIZE) + (i * LOG_ENTRY_SIZE);
      esp_partition_read(logPartition, addr, buffer, 4);
      if ((buffer[0] == 0xFF) && (buffer[1] == 0xFF) && (buffer[2] == 0xFF) && (buffer[3] == 0xFF)) {  break; }
    }
    index = i;
    return index;
}

void chgtPage(void)
{
  // La page est pleine, on bascule sur l'autre 1er octet : :0:pleine FF:vierge 01:en cours

  uint8_t data=0;  // page pleine
  esp_partition_write(logPartition, (activePage-1)*PAGE_SIZE, &data, 1);  // Désactiver l'ancienne page => Ecriture flag 0 = pleine
  activePage = 3 - activePage;  // 1->2   2->1
  esp_partition_erase_range(logPartition, (activePage-1)*PAGE_SIZE, PAGE_SIZE);
  Serial.printf("page effacee:%i\n\r", activePage);
  data = 1;
  esp_partition_write(logPartition, (activePage-1)*PAGE_SIZE, &data, 1);  // Indiquer qu'elle est en cours flag=1
  activeIndex = 1;
}

// ecriture d'un log de 16 caractères : Timestamp(4), code, C1, C2, C3, 8 caractères
void writeLog(uint8_t code, uint8_t c1, uint8_t c2, uint8_t c3, const char* message)
{
  if ((!log_err) && (logPartition))
  {
    if ((!activePage) || (!activeIndex))
        getActiveIndex(&activePage, &activeIndex);

    int addr = (activePage-1)*PAGE_SIZE + (activeIndex * LOG_ENTRY_SIZE);
    if (addr + LOG_ENTRY_SIZE >= activePage*PAGE_SIZE) {
      // page pleine
      chgtPage();
      addr = (activePage-1)*PAGE_SIZE + (activeIndex * LOG_ENTRY_SIZE);
    }

    LogEntry log = {0};  // initialise toute la structure à 0, y compris message
    getLocalTime(&timeinfo,100);
    time_t timestamp = mktime(&timeinfo);   // Convertit struct tm en timestamp
    log.timestamp = static_cast<uint32_t>(timestamp);  // cast explicite sur 4 octets
    //log.timestamp = millis();  // ou un timestamp réel si tu as l'heure
    log.code = code;
    log.c1 = c1;
    log.c2 = c2;
    log.c3 = c3;
    uint8_t size = sizeof(log.message);
    //uint8_t s1 = size;
    if (strlen(message) < sizeof(log.message)) size = strlen(message)+1;
    if (code=='B')  // Si binaire => longueur en c1
    {
        if (c1 < sizeof(log.message))  size = c1;  // tableau binaire
    }

    //Serial.printf("taille:%d %d\n\r", s1, size);
    memcpy(log.message, message, size);

    // nota : la fonction écrit par bloc de 4 octets => il faut que ce soit un multiple de 4

    esp_err_t err = esp_partition_write(logPartition, addr, &log, LOG_ENTRY_SIZE);
    //esp_err_t err = ESP_OK;

    if (err == ESP_OK) {
      if (log_detail>=4) Serial.printf("Log ecrit !, size:%d\n\r", size);
      activeIndex++;  // Avance pour le prochain log
    } else {
      Serial.printf("Erreur ecriture log: %s\n\r", esp_err_to_name(err));
    }
  }
}

// return : nb de log lus
// buffer:0 dernier log, ....
int readLastLogsBinary(uint8_t *buffer, int nombre)
{
  int i=0;
  if (!log_err)
  {
    if ((!activePage) || (!activeIndex))
        getActiveIndex(&activePage, &activeIndex);
    Serial.printf("Lecture de %i logs depuis la page %i  index:%i\n\r", nombre, activePage, activeIndex);
    delay(50);
    esp_err_t err;
    uint8_t page = activePage;
    uint16_t index = activeIndex;

    int addr =  index * LOG_ENTRY_SIZE;
    int addrlect;


    for (i = 0; i < nombre; i++)
    {
      addr -= LOG_ENTRY_SIZE;
      if (addr < LOG_ENTRY_SIZE) // chgt page
      {
        page = 3 - activePage;
        uint8_t flag1;
        esp_partition_read(logPartition, (page-1)*PAGE_SIZE, &flag1, 1);
        //Serial.printf("chgt page: page:%d flag:%d\n\r", (page-1), flag1);
        if (!flag1) // page pleine
        {
          addr = (NB_ENTRY-1)*LOG_ENTRY_SIZE; // dernier index
          //Serial.printf("chgt page: page:%d addr:%d\n\r", (page-1), addr);
        }
        else // page vierge ou non formattée
        {
          Serial.println("chgt page: break");
          break; // fin des logs dispo
        }
      }
      addrlect = (page-1)*PAGE_SIZE + addr;
      LogEntry log;
      err = esp_partition_read(logPartition, addrlect, &log, LOG_ENTRY_SIZE);
      if (err != ESP_OK)
        { Serial.println("Erreur de lecture.");  }
      if (log.timestamp == 0xFFFFFFFF)
        break;  // Fin des logs
      memcpy(buffer + i * LOG_ENTRY_SIZE, &log, LOG_ENTRY_SIZE);
      // Conversion timestamp vers date lisible
      time_t ts = log.timestamp;
      struct tm *tm_info = localtime(&ts);

      char dateBuf[21];
      strftime(dateBuf, sizeof(dateBuf), "%d/%m/%Y %H:%M:%S", tm_info);

      Serial.printf("Log %d-%d  %d: %s :   %c%d, val = %d %d",
                    page, addr/LOG_ENTRY_SIZE, i, dateBuf, log.code, log.c1, log.c2, log.c3);

      if (log.code=='B')  // données binaires
      {
        uint8_t count = log.c1;
        for (int j = 0; j < count; j++)
        {
          int base = j ;
          if (base >= sizeof(log.message)) break;
          uint8_t pc = ((uint8_t)log.message[base]);
          Serial.printf("0x%02x ", pc);
          delay(50);
        }
        Serial.printf("\n\r");
      }
      else
      {
        Serial.printf("%.*s\n\r", LOG_ENTRY_SIZE-8, log.message);
        //Serial.printf("Log %d-%d  %d: %s :   %c%d, val = %d %d  %.*s\n\r",
                  //  page, addr/LOG_ENTRY_SIZE, i, dateBuf, log.code, log.c1, log.c2, log.c3, 8, log.message);
        vTaskDelay(pdMS_TO_TICKS(10));  // Délai de 30 ms
        Serial.flush();
        //delay(100);
      }
    }
    Serial.printf("nb:%i\n\r",i);
  }
  return i;
}

#ifdef PARTITION_G
// trouve page flash en cours et index dans la page
void getActiveIndexG(uint8_t * page, uint16_t *index)
{
  uint8_t flag1, flag2;  // FF:vierge  0:plein 1:en cours
  uint8_t data;
  esp_partition_read(logPartitionG, 0, &flag1, 1);
  esp_partition_read(logPartitionG, PAGE_SIZEG, &flag2, 1);

  if (flag1 == 0xFF && flag2 == 0xFF)  // Page flash vierge
  {
    // on active la premiere page
    data=1;
    esp_partition_write(logPartitionG, 0, &data, 1);
    *page=1;
    *index=1;
  }
  else
  {
    if (flag1 == 0x01) // en cours
    {
      *page = 1;
      *index = trouve_indexG(0);
    }
    else
    {
      if (flag2 == 0x01) // en cours
      {
        *page = 2;
        *index = trouve_indexG(1);
      }
      else
      {
        *page=1;  // efface page 1
        *index=1;
        esp_partition_erase_range(logPartitionG, 0, PAGE_SIZEG);
        Serial.println("page 1 G effacee");
        data = 1;
        esp_partition_write(logPartitionG, 0, &data, 1);
      }
    }
  }
  if (log_detail>=4) Serial.printf("get index G : page:%i index:%i\n\r", *page, *index);
}

// trouve index dans page 0 ou 1
uint16_t trouve_indexG (uint8_t page)
{
  //esp_err_t err;
  uint16_t index=0;

    char buffer[4];
    uint16_t i;
    for (i=1; i<=NB_ENTRY; i++)
    {
      int addr = (page * PAGE_SIZEG) + (i * LOG_ENTRY_SIZEG);
      esp_partition_read(logPartitionG, addr, buffer, 4);
      if ((buffer[0] == 0xFF) && (buffer[1] == 0xFF) && (buffer[2] == 0xFF) && (buffer[3] == 0xFF)) {  break; }
    }
    index = i;
    return index;
}


void chgtPageG(void)
{
  // La page est pleine, on bascule sur l'autre 1er octet : :0:pleine FF:vierge 01:en cours

  uint8_t data=0;  // page pleine
  esp_partition_write(logPartitionG, (activePageG-1)*PAGE_SIZEG, &data, 1);  // Désactiver l'ancienne page => Ecriture flag 0 = pleine
  activePageG = 3 - activePageG;  // 1->2   2->1
  esp_partition_erase_range(logPartitionG, (activePageG-1)*PAGE_SIZEG, PAGE_SIZEG);
  Serial.printf("page effacee:%i\n\r", activePageG);
  data = 1;
  esp_partition_write(logPartitionG, (activePageG-1)*PAGE_SIZEG, &data, 1);  // Indiquer qu'elle est en cours flag=1
  activeIndexG = 1;
}

// ecriture d'un event  de 16 caractères : Timestamp(4), code, 3 fois uint16_t
void writeLogG(uint8_t code, uint16_t c1, uint16_t c2, uint16_t c3)
{
  if (!log_errG)
  {
    if ((!activePageG) || (!activeIndexG))
        getActiveIndexG(&activePageG, &activeIndexG);

    int addr = (activePageG-1)*PAGE_SIZEG + (activeIndexG * LOG_ENTRY_SIZEG);
    if (addr + LOG_ENTRY_SIZEG >= activePageG*PAGE_SIZEG) {
      // page pleine
      chgtPageG();
      addr = (activePageG-1)*PAGE_SIZEG + (activeIndexG * LOG_ENTRY_SIZEG);
    }

    LogEntryG log = {0};  // initialise toute la structure à 0, y compris message
    getLocalTime(&timeinfo);
    time_t timestamp = mktime(&timeinfo);   // Convertit struct tm en timestamp
    log.timestamp = static_cast<uint32_t>(timestamp);  // cast explicite sur 4 octets
    //log.timestamp = millis();  // ou un timestamp réel si tu as l'heure
    log.code = code;
    log.c1 = c1;
    log.c2 = c2;
    log.c3 = c3;

    // nota : la fonction écrit par bloc de 4 octets => il faut que ce soit un multiple de 4

    esp_err_t err = esp_partition_write(logPartitionG, addr, &log, LOG_ENTRY_SIZEG);
    //esp_err_t err = ESP_OK;

    if (err == ESP_OK) {
      Serial.println("Log ecrit_G !");
      activeIndexG++;  // Avance pour le prochain log
    } else {
      Serial.printf("Erreur ecriture log_G: %s\n\r", esp_err_to_name(err));
    }
  }
}

// Fonction pour lire les dernières données graphiques depuis la flash
int readLastLogsG(int nombre)
{
  int i = 0;
  if (!log_errG)
  {
    if ((!activePageG) || (!activeIndexG))
        getActiveIndexG(&activePageG, &activeIndexG);

    //Serial.printf("LogG:Page:%i index:%i\n\r", activePageG, activeIndexG);

    uint8_t page = activePageG;
    uint16_t index = activeIndexG;
    int addr = index * LOG_ENTRY_SIZEG;

    for (i = 0; i < nombre && i < NB_Val_Graph; i++)
    {
      //Serial.printf("debut:%i   ", i);
      addr -= LOG_ENTRY_SIZEG;
      if (addr < LOG_ENTRY_SIZEG) // chgt page
      {
        //Serial.printf("chgt de page %i\n\r", addr);
        //delay(100);

        page = 3 - activePageG;
        uint8_t flag1;
        esp_partition_read(logPartitionG, (page-1)*PAGE_SIZEG, &flag1, 1);
        if (!flag1) // page pleine
        {
          addr = (NB_ENTRYG-1) * LOG_ENTRY_SIZEG; // dernier index
        }
        else // page vierge
        {
          break; // fin des logs
        }
      }
      int addrlect = (page-1)*PAGE_SIZEG + addr;
      //Serial.printf("lecture %i\n\r", addrlect);
      //delay(100);
      LogEntryG log;
      esp_partition_read(logPartitionG, addrlect, &log, LOG_ENTRY_SIZEG);
      //Serial.printf("%u c1:%i c2:%i c3:%i\r\n\r", log.timestamp, log.c1, log.c2, log.c3);
      if (log.timestamp == 0xFFFFFFFF)
        break;  // Fin des logs

      // Assigner aux tableaux graphique
      graphique[i][3] = log.c1;
      graphique[i][4] = log.c2;
      graphique[i][5] = log.c3;
    }
    //Serial.printf("fin %i\r\n\r", i);
    //delay(100);
  }
  return i;
}
#endif  // fin PARTITION_G

static void savePreviousFunctionDuration()
{
  if ((init_time != 3) && (init_time != 4))
    return;

  portENTER_CRITICAL(&previousFunctionDurationMux);
  if (previousFunctionDurationSaved || previousFunctionDurationInProgress)
  {
    portEXIT_CRITICAL(&previousFunctionDurationMux);
    return;
  }
  previousFunctionDurationInProgress = true;
  portEXIT_CRITICAL(&previousFunctionDurationMux);

  auto releaseAttempt = []() {
    portENTER_CRITICAL(&previousFunctionDurationMux);
    previousFunctionDurationInProgress = false;
    portEXIT_CRITICAL(&previousFunctionDurationMux);
  };

  struct tm currentTime = {};
  if (!getLocalTime(&currentTime, 1000))
  {
    releaseAttempt();
    return;
  }

  const time_t currentSeconds = mktime(&currentTime);
  if (currentSeconds <= 0)
  {
    releaseAttempt();
    return;
  }

  const uint64_t currentMinutes64 =
      static_cast<uint64_t>(currentSeconds) / 60ULL;
  if (currentMinutes64 > UINT32_MAX)
  {
    Serial.println("[RESET] Heure courante hors plage NVS; calcul reporte");
    releaseAttempt();
    return;
  }

  const uint32_t currentMinutes = static_cast<uint32_t>(currentMinutes64);
  const uint32_t previousReset = preferences_nvs.getUInt("time_reset0", 0);
  const bool clockMovedBack =
      (previousReset != 0) && (currentMinutes < previousReset);
  if (clockMovedBack)
    Serial.println("[RESET] Heure courante anterieure au timestamp NVS; duree mise a zero");

  const uint32_t elapsedMinutes =
      (previousReset == 0 || clockMovedBack)
          ? 0
          : currentMinutes - previousReset;
  duree_prec_fct =
      (elapsedMinutes > 0x7FFFFFFFUL)
          ? 0x7FFFFFFF
          : static_cast<int32_t>(elapsedMinutes);

  if (duree_prec_fct < 60)
    snprintf(duree_RESET, sizeof(duree_RESET), "%ld min",
             static_cast<long>(duree_prec_fct));
  else if (duree_prec_fct < 60 * 24)
  {
    const int32_t heures = duree_prec_fct / 60;
    snprintf(duree_RESET, sizeof(duree_RESET), "%ld heure%s",
             static_cast<long>(heures), heures == 1 ? "" : "s");
  }
  else
  {
    const int32_t jours = duree_prec_fct / (60 * 24);
    snprintf(duree_RESET, sizeof(duree_RESET), "%ld jour%s",
             static_cast<long>(jours), jours == 1 ? "" : "s");
  }

  if (preferences_nvs.putUInt("time_reset0", currentMinutes) == 0)
  {
    Serial.println("[RESET] Echec sauvegarde NVS de time_reset0");
    releaseAttempt();
    return;
  }

  time_reset0 = currentMinutes;
  Serial.printf("Duree_precedent_fct:%ld min\n\r",
                static_cast<long>(duree_prec_fct));
  portENTER_CRITICAL(&previousFunctionDurationMux);
  previousFunctionDurationSaved = true;
  previousFunctionDurationInProgress = false;
  portEXIT_CRITICAL(&previousFunctionDurationMux);
}

// lancé tout de suite après l'activation du reseau, 
// puis en cas d'échec au bout de 10s et toutes les 5 minutes (5 fois)
void init_time_ps()
{
  savePreviousFunctionDuration();
  if (init_time == 3 || init_time == 4)
    return;

  if (!wifi_time_synced || !getLocalTime(&timeinfo, 100))
  {  // toujours pas initialisé
    if (log_detail>=3) Serial.printf("Failed to obtain time : init=%i cpt=%i\n\r", init_time, cpt_init);
    // au bout de 4 minutes : initialisation quand meme avec heure par défaut
    unsigned long currentMillis = millis();
    if ((currentMillis - previousMillis_inittime >= (4*60 * 1000)) && (!init_time))
    {
      Serial.println("Failed to obtain time : initialisation quand meme à 20h");
      init_time = 1;
      timeinfo.tm_hour = 20;
      timeinfo.tm_min = 0;
      timeinfo.tm_sec = 0;
      timeinfo.tm_year = 126;
      timeinfo.tm_mon = 1;      // Février (0=Jan, 1=Fév)
      timeinfo.tm_mday = 1;     // 1er jour du mois

      const time_t sec = mktime(&timeinfo);  // make time_t
      timeval tv;
      tv.tv_sec = sec;
      tv.tv_usec = 0;
      settimeofday(&tv, NULL);
      init_time=1;  // initialisé a 20h 1/2/2026
      // verification de l'heure toutes les 30 minutes
      xTimerChangePeriod(xTimer_Init,30*60*(1000/portTICK_PERIOD_MS),100);
      xTimerStart(xTimer_Init,100);
    }
  }
  else  // lecture correcte de l'heure : Nota : si l'heure/date est mise à jour manuellement, alors "ok init time"
  {
    if (log_detail>=3) Serial.println("ok init time");
    if (log_detail>=2) Serial.println(&timeinfo, "%A, %B %d %Y %H:%M:%S");
    if (init_time != 4) init_time = 3;
    //delay(2000 + random(1, 1001) );
    #ifdef SDCARD
      write_log_SD("Init heure : %i", init_time);
    #else
      writeLog('S', 1, init_time, 0, "Ini-heur");
    #endif
    delay(1000);

    periode_lecture_heure = 30;  // 30 secondes

    savePreviousFunctionDuration();
  }
}

void loop()
{
  #ifdef WatchDog
    esp_task_wdt_reset();
  #endif

  if (debounceFlag) {
      debounceFlag = false;
      //Serial.println("Debounce timer callback");
  }

  //Serial.printf("PIN_4 state = %d\n\r", digitalRead(PIN_REVEIL));

  //heap_caps_check_integrity_all(true);  // place ce test dans ton loop()

  if (otaEnabled)
  {
    ArduinoOTA.handle();

    if (millis() - otaStartTime > 120000) {
      otaEnabled = false;
    }
  }

  #ifdef ESP_VEILLE
    // Si on est en mode "Stay Awake" (réveil par bouton), on attend 30s
    if (force_stay_awake) {
      if (millis() > wake_up_time) {
         Serial.printf("Délai de configuration de %is expiré. Passage en Deep Sleep...\n\r", prolong_veille);
         delay(100);

         uint64_t sleep_time = (uint64_t)periode_cycle * 60 * 1000000;
         if (mode_rapide==12)
          sleep_time = (uint64_t)periode_cycle * 1000000;
          if (force_stay_awake == 2) force_stay_awake=0;  // 2:forcage 1 seule fois
          passage_deep_sleep(sleep_time, 2);  // expiration délai timer wake_up_time
      }
    }
  #endif

  //Serial.printf(".");
  //vTaskDelay(temps_boucle_loop*1000 / portTICK_PERIOD_MS); // Petite pause
  vTaskDelay(100); // Petite pause

}

void passage_deep_sleep(uint64_t temps, uint8_t index)
{
  uint64_t sleep_us = min(temps, 60ULL * 60ULL * 1000000ULL);

  // If the global flag pas_de_veille is set, skip entering deep sleep
  if (pas_de_veille) {
    Serial.printf("passage_deep sleep(): index:%i pas_de_veille==1 -> skipping deep sleep (requested %llu us)\n\r", index, (unsigned long long)sleep_us);
    Serial.flush();
    return;
  }

  if (log_detail>=3) Serial.printf("PIN_REVEIL state = %d %d\n\r", digitalRead(PIN_REVEIL), gpio_get_level((gpio_num_t)PIN_REVEIL));

  if (log_detail>=1) Serial.printf("Passage deep sleep pour %llusec (%i min) milis:%lu index:%i\n\r", (unsigned long long)sleep_us/1000000, sleep_us/60000000, millis(), index);

  esp_sleep_enable_timer_wakeup(sleep_us);

  #ifdef ESP32_v1
    esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_REVEIL, 0); // Réveil par bouton (0 = bas)
  #endif
  #ifdef ESP32_uPesy
    //rtc_gpio_pullup_en((gpio_num_t)(PIN_REVEIL));  // pull-up actif en deep sleep : GPIO4=RTC10
    //esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_REVEIL, 0); // Réveil par bouton (0 = bas)
    //rtc_gpio_pulldown_en((gpio_num_t)(PIN_REVEIL));  // pull-up actif en deep sleep : GPIO12=RTC14
    //rtc_gpio_pullup_dis((gpio_num_t)(PIN_REVEIL));  // pull-up actif en deep sleep : GPIO12=RTC14
     //delay(10);
    /*gpio_pulldown_en((gpio_num_t)(PIN_REVEIL));  // pull-up actif en deep sleep : GPIO4=RTC10
    gpio_pulldown_en((gpio_num_t)(PIN_REVEIL2));  // pull-up actif en deep sleep : GPIO12=RTC14
    delay(10);*/
    //uint64_t mask = (1ULL << PIN_REVEIL); // | (1ULL << PIN_REVEIL2);
    //esp_sleep_enable_ext1_wakeup(mask, ESP_EXT1_WAKEUP_ANY_HIGH);
    //esp_sleep_enable_ext1_wakeup_io(mask, ESP_EXT1_WAKEUP_ANY_HIGH); // Réveil par bouton (niveau bas)
    gpio_config_t config;
      config.pin_bit_mask = ((1ULL << PIN_REVEIL));// | (1ULL << PIN_REVEIL2));
      #ifdef PIR_ACTIF
        config.pin_bit_mask = ((1ULL << PIN_REVEIL) | (1ULL << PIN_REVEIL2));
      #endif
      config.mode = GPIO_MODE_INPUT;
      config.pull_up_en = GPIO_PULLUP_DISABLE;
      config.pull_down_en = GPIO_PULLDOWN_DISABLE;
      config.intr_type = GPIO_INTR_HIGH_LEVEL; // niveau haut pour réveil
      gpio_config(&config);

      // Activer le réveil GPIO
      //esp_sleep_enable_gpio_wakeup();
      esp_sleep_enable_ext1_wakeup(config.pin_bit_mask, ESP_EXT1_WAKEUP_ANY_HIGH);

      if (log_detail>=3)Serial.println("Going to sleep...");
  #endif

  #ifdef ESP32_S3   // S3
    const gpio_num_t wakePin = (gpio_num_t)PIN_REVEIL;
    esp_err_t wakeConfigResult = rtc_gpio_init(wakePin);
    if (wakeConfigResult == ESP_OK)
      wakeConfigResult = rtc_gpio_set_direction(wakePin, RTC_GPIO_MODE_INPUT_ONLY);
    if (wakeConfigResult == ESP_OK)
      wakeConfigResult = rtc_gpio_pullup_dis(wakePin);
    if (wakeConfigResult == ESP_OK)
      wakeConfigResult = rtc_gpio_pulldown_dis(wakePin);
    if (wakeConfigResult == ESP_OK)
      wakeConfigResult = rtc_gpio_pullup_en(wakePin);
    if (wakeConfigResult == ESP_OK)
      wakeConfigResult = esp_sleep_enable_ext1_wakeup(
          1ULL << PIN_REVEIL, ESP_EXT1_WAKEUP_ANY_LOW);

    if (wakeConfigResult != ESP_OK)
      Serial.printf("[SLEEP] ERREUR configuration reveil GPIO%d: %s\n\r",
                    PIN_REVEIL, esp_err_to_name(wakeConfigResult));

    delay(50);
  #endif


  #ifdef ESP32_Fire2_C6  // Firebeetle
    // 2. Configurer le réveil par GPIO pour ESP32-C6
    // Sur C6, on active le wake-up sur le niveau BAS (LOW)
    gpio_config_t config = {
      .pin_bit_mask = (1ULL << PIN_REVEIL),
      .mode = GPIO_MODE_INPUT,
      .pull_up_en = GPIO_PULLUP_ENABLE,   // ACTIVATION PULLUP CRITIQUE
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_LOW_LEVEL
    };
    gpio_config(&config);

    esp_deep_sleep_enable_gpio_wakeup( 1ULL << PIN_REVEIL, ESP_GPIO_WAKEUP_GPIO_LOW);
  #endif

  // Do not call the WiFi shutdown API when the radio was never enabled.
  if (WiFi.getMode() != WIFI_OFF) {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
  }

  if (log_detail>=1) Serial.printf("GPIO state: %d milis:%lu\n\r", gpio_get_level((gpio_num_t)PIN_REVEIL), millis());
  Serial.flush();
  ///delay(10);
  yield();

  esp_deep_sleep_start();
}


// permt de test que mon serveur répond bien , en boucle locale
// err:0:ok  1:non connecté, 2:erreur serveur
uint8_t testHttpServerLocal() {
  uint8_t err=1;
  if (WiFi.status() == WL_CONNECTED)
  {
    HTTPClient http;
    String url = "http://" + WiFi.localIP().toString() + "/verif";

    http.begin(url);
    int httpCode = http.GET();

    if (httpCode == 200)
    {
      String payload = http.getString();
      Serial.println("[Test HTTP] Serveur OK: " + payload);
      err=0;
    }
    else
    {
      Serial.printf("[Test HTTP] Erreur serveur: Code %d\n\r", httpCode);
      err=2;
    }
    http.end();
  }
  else
  {
    Serial.println("[Test HTTP] WiFi non connecté !");
  }
  return err;
}

uint8_t testConnexionGoogle() {
  uint8_t err=1;
  if (WiFi.status() == WL_CONNECTED)
  {
    err=0;
    HTTPClient http;

    // ⚠️ Utilise http:// si tu veux éviter le SSL (HTTPS)
    http.begin("http://www.google.com");

    int httpCode = http.GET();

    if (httpCode > 0) {
      if (log_detail>=4)
      {
        Serial.printf("[HTTP] Réponse code : %d\n\r", httpCode);
        String payload = http.getString();
        Serial.println(payload.substring(0, 200)); // Affiche les 200 premiers caractères
      }
    } else {
      Serial.printf("[HTTP] Échec, erreur : %s\n\r", http.errorToString(httpCode).c_str());
      err=2;
    }

    http.end();
  }
  else
  {
    Serial.println("Wi-Fi non connecté !");
  }
  return err;
}


// 0:ok, 1:err
uint8_t reConnectWifi()
{
  uint8_t err=0;
  Serial.println("deconnexion wifi. Tentative de reconnexion...");

  WiFi.setAutoReconnect(false);
  WiFi.disconnect();  // optionnel, pour forcer la reconnexion propre
  delay(1000);
  WiFi.begin(nom_routeur, mdp_routeur);

  unsigned long start = millis();
  const unsigned long timeout = 5000;

  while (WiFi.status() != WL_CONNECTED && millis() - start < timeout)
  {
    delay(200);
    Serial.print(".");

    // Reset du watchdog pendant la reconnexion WiFi
    #ifdef WatchDog
      esp_task_wdt_reset();
    #endif
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n[WiFi] Reconnecté !");
    Serial.print("[WiFi] Adresse IP : ");
    Serial.println(WiFi.localIP());
    // Optimisation consommation : activation du Modem Sleep après reconnexion
    WiFi.setSleep(false);
  } else
  {
    Serial.println("\n[WiFi] Échec de reconnexion.");
    err=1;
    WiFi.setAutoReconnect(false);
    WiFi.disconnect(false, false);
  }
  return err;
}

void startWebServer() {
  Serial.printf("[HTTP] startWebServer t=%lu heap=%u WiFi=%d\n\r",
                (unsigned long)millis(),
                (unsigned)ESP.getFreeHeap(),
                (int)WiFi.status());
  setupRoutes();
  server.begin();
  Serial.printf("[HTTP] Serveur démarré t=%lu ip=%s heap=%u\n\r",
                (unsigned long)millis(),
                WiFi.localIP().toString().c_str(),
                (unsigned)ESP.getFreeHeap());
}


void setupRoutes()
{
    /* url
    /  : index
    /Get : lecture de la valeur d'un registre
    /Set : Ecriture de la valeur d'un registre
    /status : requet Get-status pour récuperer toutes les valeurs
  */
  if (httpProtocolSemaphore == nullptr)
  {
    httpProtocolSemaphore = xSemaphoreCreateBinary();
    if (httpProtocolSemaphore != nullptr)
      xSemaphoreGive(httpProtocolSemaphore);
  }
  if (httpProtocolReplyQueue == nullptr)
    httpProtocolReplyQueue = xQueueCreate(1, sizeof(HttpProtocolReply));

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (log_detail>=4) logRootHttpRequest(request);
    request->send(200, "text/html", index_html);  // processor);
  });

  server.on("/favicon.ico", HTTP_GET, [](AsyncWebServerRequest *request){
    Serial.println("Favicon envoye");
    request->send(200, "image/x-icon", favicon, sizeof(favicon));
  });

server.on("/verif", HTTP_GET, [](AsyncWebServerRequest *request){
  Serial.printf("/verif callback sur le cœur %d\n\r", xPortGetCoreID());
  request->send(200, "text/plain", "OK");
});

  // Attention : comme il n'y a pas de fractionnement de l'envoi, le max est de 2000 caractères
  server.on("/GetLogs", HTTP_GET, [](AsyncWebServerRequest *request){
    int count = 10;  // Valeur par défaut

    if (request->hasParam("count")) {
        count = request->getParam("count")->value().toInt();
        // Limitation pour éviter le buffer overflow : MAX_DUMP / LOG_ENTRY_SIZE = 82 logs max
        int maxLogs = MAX_DUMP / LOG_ENTRY_SIZE -3;
        if (count <= 0 || count > maxLogs) count = maxLogs; // borne de sécurité
      }

    int nbLogs = readLastLogsBinary((uint8_t*)buffer_dmp, count);

    request->send(200, "application/octet-stream", (const uint8_t*)buffer_dmp, nbLogs * LOG_ENTRY_SIZE);
  });


  // requete get pour mettre à jour la page web
  // get?type=1&reg=consigne  type:1:champs, 2:reg 3:registre modbus
  // renvoie : "reg"="xxx","val"="111.1"
  server.on("/Get", HTTP_GET, [](AsyncWebServerRequest *request) {
    static char json_response[80];
    uint8_t res = 1;
    float valeur = 17;
    char valeur_S[50]="";
    String reg;
    uint8_t type=0;

    #ifdef ESP_VEILLE
      // Si une commande /get arrive, on force le réveil si ce n'est pas déjà fait
      force_stay_awake = true;
      wake_up_time = millis() + prolong_veille*1000;  // prolongation si requete get
      if (log_detail >=3) Serial.printf("Activité /get détectée : prolongation du delai de %is.\n\r", prolong_veille);
    #endif

    // Vérification origine
    IPAddress clientIP = request->client()->remoteIP();
    if (clientIP[0] == 192 && clientIP[1] == 168 && clientIP[3] != 1)
    {
        #ifndef Sans_securite
          xTimerStop(xTimer_Securite,100);
          xTimerChangePeriod(xTimer_Securite,(uint32_t)2*60*(1000/portTICK_PERIOD_MS),100);
          xTimerStart(xTimer_Securite,100);
        #endif
        cpt_securite = 1;
    }

    if ((request->hasParam("type")) && (request->hasParam("reg")))
    {
      type = request->getParam("type")->value().toInt();
      reg = request->getParam("reg")->value();
      const char* reg_cstr = reg.c_str();

      if (type == 6)   // type 6
      {
        if ((httpProtocolSemaphore == nullptr) ||
            (httpProtocolReplyQueue == nullptr))
        {
          request->send(503, "text/plain", "HTTP protocol route unavailable");
          return;
        }

        if (reg.length() < 2 || reg.length() > MSG_SIZE - 3 ||
            static_cast<uint8_t>(reg[0]) < 32 ||
            static_cast<uint8_t>(reg[0]) > 126)
        {
          request->send(400, "text/plain", "Invalid protocol message");
          return;
        }

        for (size_t i = 1; i < reg.length(); ++i)
        {
          const uint8_t c = static_cast<uint8_t>(reg[i]);
          if (c < 32 || c > 126)
          {
            request->send(400, "text/plain", "Protocol message must be ASCII");
            return;
          }
        }

        if (xSemaphoreTake(httpProtocolSemaphore, 0) != pdTRUE)
        {
          request->send(503, "text/plain", "Another protocol request is pending");
          return;
        }

        xQueueReset(httpProtocolReplyQueue);
        HttpProtocolRequest *context =
            new (std::nothrow) HttpProtocolRequest{};
        if (context == nullptr)
        {
          xSemaphoreGive(httpProtocolSemaphore);
          request->send(503, "text/plain", "Not enough memory");
          return;
        }

        context->request = request->pause();
        context->message = {};
        context->message.interface = HTTP_ROUTE;
        const uint16_t bodyLength = reg.length() - 1;
        const uint16_t wireLength = bodyLength + 3;
        context->message.msg[0] = reg[0];
        context->message.msg[1] = '3';
        memcpy(&context->message.msg[2], reg_cstr + 1, bodyLength);
        context->message.msg[wireLength - 1] = '\r';
        context->message.longueur = wireLength;

        if (xTaskCreate(httpProtocolRequestTask, "HttpProtocol", 4096,
                        context, 1, nullptr) != pdPASS)
        {
          delete context;
          xSemaphoreGive(httpProtocolSemaphore);
          request->send(503, "text/plain", "Could not start protocol request");
        }
        return;
      }

      if (type<4) {
        res=requete_Get(type, reg_cstr, &valeur);
        Serial.printf("res:%i type:%i reg=%s val=%f\n\r", res, type, reg.c_str(), valeur);
      }
      if (type==4) {
        res=requete_Get_String(type, reg_cstr, valeur_S);
        Serial.printf("res:%i type:%i reg=%s val=%s\n\r", res, type, reg.c_str(), valeur_S);
      }

    }

    if (!res)  {
      char *p = json_response;
      *p++ = '{';
      if (type==1)  p += snprintf(p, json_response + sizeof(json_response) - p -2, "\"reg\":\"%s\",", reg.c_str());
      if (type==2)  p += sprintf(p, "\"reg\":\"get-reg-value\",");
      if (type==3)  p += sprintf(p, "\"reg\":\"get-regM-value\",");
      if (type==4)  p += sprintf(p, "\"reg\":\"get-regT-value\",");

      if (type<4)   p += sprintf(p, "\"val\":%f,", valeur);
      if (type==4)
          p += snprintf(p, sizeof(json_response) - (p - json_response) -2, "\"val\":\"%s\",", valeur_S);
      p--;
      *p++ = '}';
      *p++ = 0;
      //#ifdef DEBUG
      if (log_detail>=4) {
        Serial.println(json_response);
        delay(200);
      }
      request->send(200, "application/json", json_response);
    } else {
      request->send(400, "text/plain", "erreur");
    }
  });



  // SET - suite à mise à jour de la valeur sur page web => mise à jour dans le code principal
  // set?type=1&reg=consigne&val=13  type:1:champs, 2:reg 3:registre modbus 4:texte 5:action
  server.on("/Set", HTTP_GET, [](AsyncWebServerRequest *request) {
    //int paramsNr = request->params();  // Nombre de paramètres = 2
    //AsyncWebParameter* p = request->getParam(0); premier parametre

    int res = 1;  // 0:ok  1:erreur
    uint8_t res2=1;
    uint8_t type=0;
    String reg;
    #define JSON_BUF_SIZE (MAX_DUMP + 50)  // marge de sécurité
    static char json_response[JSON_BUF_SIZE];

    #ifdef ESP_VEILLE
      // Si une commande /set arrive, on force le réveil si ce n'est pas déjà fait
      force_stay_awake = true;
      wake_up_time = millis() + prolong_veille*1000;  // prolongation si requete set
      Serial.printf("Activité /set détectée : prolongation du delai de %is.\n\r", prolong_veille);
    #endif

    buffer_dmp[0]=0;
      char *p = json_response;

    // Vérification origine
    IPAddress clientIP = request->client()->remoteIP();
    if (clientIP[0] == 192 && clientIP[1] == 168  && clientIP[3] != 1)
    {
        #ifndef Sans_securite
          xTimerStop(xTimer_Securite,100);
          xTimerChangePeriod(xTimer_Securite,(uint32_t)2*60*(1000/portTICK_PERIOD_MS),100);
          xTimerStart(xTimer_Securite,100);  // permet de couper la securite au bout de 2 minutes
        #endif
        cpt_securite = 1;
        //Serial.println("Requête depuis LAN");
    }

    if ((request->hasParam("type")) && (request->hasParam("reg")) && (request->hasParam("val")))
    {
      type = request->getParam("type")->value().toInt();
      reg = request->getParam("reg")->value();
      String valStr = request->getParam("val")->value();
      res = requete_Set(type, reg.c_str(), valStr.c_str());
      Serial.printf("Set: res:%i type:%i %s=%s \n\r", res, type, reg.c_str(), valStr.c_str());

      float valeur=0;
      char valeur_S[50]="";

      if (type<4) res2 = requete_Get(type, reg.c_str(), &valeur);
      else
        if (type==4) res2 = requete_Get_String(type, reg.c_str(), valeur_S);

      *p++ = '{';
      p += snprintf(p, JSON_BUF_SIZE - (p - json_response) - 1,
                    "\"res\":%d,", (res == 0 && res2 == 0) ? 0 : 1);
      size_t espace = JSON_BUF_SIZE - (p - json_response) -2;
      if (type==1)  p += snprintf(p, espace, "\"reg\":\"%s\",", reg.c_str());
      if (type==2)  p += sprintf(p, "\"reg\":\"get-reg-value\",");
      if (type==3)  p += sprintf(p, "\"reg\":\"get-regM-value\",");
      if (type==4)  p += sprintf(p, "\"reg\":\"get-regT-value\",");

      espace = JSON_BUF_SIZE - (p - json_response);  // recalcul
      if (type<4)   p += snprintf(p, espace, "\"val\":%f,", valeur);
      else  if (type==4)  p += snprintf(p, espace, "\"val\":\"%s\",", valeur_S);
      p--;
      *p++ = '}';
      *p++ = 0;
      if (type==5)
      {
        snprintf(json_response, sizeof(json_response), "{\"val\":\"%s\"}", buffer_dmp);
        res2=0;
      }
      if (log_detail>=4) Serial.printf("Retour Get: res2:%i %s=%f type:%i %s\n\r", res2, reg.c_str(), valeur, type, json_response);
    }

    if (!res2)  // 0:ok  1:erreur
    {
      if (type<5)
          request->send(200, "application/json", json_response);
      else
        request->send(200, "text/plain", buffer_dmp);
    }
    else
      request->send(400, "text/plain", "erreur");
  });

  // requette Status pour récuperer toutes les valeurs
  server.on("/status", HTTP_GET, [](AsyncWebServerRequest *request) {
    //static char json_response[MAX_DUMP];
    uint8_t type=1;

    if ( request->hasParam("type") )
      type = request->getParam("type")->value().toInt();


    /*IPAddress clientIP = request->client()->remoteIP();

    #ifdef DEBUG
        Serial.print("Client IP : ");
        Serial.println(clientIP);
    #endif

    // Vérification origine
    uint8_t orig=1;  // 0:local
    if (clientIP[0] == 192 && clientIP[1] == 168  && clientIP[3] != 1) {
        Serial.println("Requête depuis LAN");
        orig=0;
    }

    if (clientIP == IPAddress(192,168,251,1)) {
        Serial.println("Requête via routeur (probablement externe)");
    }

    if (!orig) // suppression securite
    {
        #ifndef Sans_securite
          xTimerStop(xTimer_Securite,100);
          xTimerChangePeriod(xTimer_Securite,(uint32_t)2*60*(1000/portTICK_PERIOD_MS),100);
          xTimerStart(xTimer_Securite,100);  // permet de couper la securite au bout de 2 minutes
          cpt_securite = 1;
        #endif
    }*/

    requete_status(buffer_dmp, 0, type);

    #ifdef DEBUG
        Serial.println(buffer_dmp);
    #endif
    request->send(200, "application/json", buffer_dmp);
  });

  setupRoutes_appli();

  server.onNotFound([](AsyncWebServerRequest *request) {
    request->send(404, "text/plain", "Not found");
  });

  #ifdef SDCARD
    server_routes_SDCARD();
  #endif

  #ifdef CAMERA
    server_routes_camera();
  #endif
}

const char* dumpTasksInfo() {

/*  TaskStatus_t taskStatusArray[24];  // 24 tâches max
  UBaseType_t taskCount;
  uint32_t totalRunTime;

  size_t pos = 0;

  taskCount = uxTaskGetSystemState(taskStatusArray, 24, &totalRunTime);

  if (taskCount == 0) {
    snprintf(buffer_dmp, MAX_DUMP, "Erreur : aucune tâche trouvée\n\r");
    return buffer_dmp;
  }

  // En-tête
  const char* header = "Name             State Prio Stack Core\n\r"
                       "----------------------------------------\n\r";
  size_t headerLen = strlen(header);
  memcpy(buffer_dmp, header, headerLen);
  pos = headerLen;

  for (UBaseType_t i = 0; i < taskCount; i++) {
    const TaskStatus_t& ts = taskStatusArray[i];

    const char* stateChar = "?";
    switch (ts.eCurrentState) {
      case eRunning:    stateChar = "R"; break;
      case eReady:      stateChar = "r"; break;
      case eBlocked:    stateChar = "B"; break;
      case eSuspended:  stateChar = "S"; break;
      case eDeleted:    stateChar = "D"; break;
      case eInvalid:    stateChar = "I"; break;
    }

    int written = snprintf(buffer_dmp + pos, MAX_DUMP - pos,
                           "%-17s %s     %2u   %5u   %d\n\r",
                           ts.pcTaskName,
                           stateChar,
                           (unsigned int)ts.uxCurrentPriority,
                           (unsigned int)ts.usStackHighWaterMark,
                           ts.xCoreID);

    if (written <= 0 || (pos + written >= MAX_DUMP - 2)) {
      snprintf(buffer_dmp+ pos, MAX_DUMP - pos, "\n[Tronqué...]\n\r");
      break;
    }

    pos += written;
  }

  if (taskCount == 24) {
    snprintf(buffer_dmp + pos, MAX_DUMP - pos, "[Attention: 24 taches atteint]\n\r");
  }*/

  return buffer_dmp;
}

// enregistre les log dans la flash
int myLogPrinter(const char *fmt, va_list args) {
  static char buffer[256];  // Attention à ne pas allouer dynamiquement dans les logs
  vsnprintf(buffer, sizeof(buffer), fmt, args);

  Serial.print("LOG ");
  Serial.print(buffer);  // Affiche toujours sur port série

  char logBuffer[40]; // 39 caractères + '\0'
  strncpy(logBuffer, buffer, 39);
  logBuffer[39] = '\0';  // Toujours terminer par un nul

  #ifdef SDCARD
    write_log_SD("Log esp_log_set_vprintf : %s", logBuffer);
  #else  
  // Enregistre aussi dans le système de logs custom
  // limité à 8
  logBuffer[8] = '\0';  // Toujours terminer par un nul
    writeLog('E', 0, 0, 0, logBuffer);
  #endif

  return strlen(buffer);  // Retour attendu
}

void modif_timer_cycle(void)
{
    xTimerStop(xTimer_Cycle,100);
    uint16_t perio = periode_cycle*60;  // minutes -> secondes
    if (mode_rapide==12) perio = periode_cycle;   // en secondes
    xTimerChangePeriod(xTimer_Cycle,(uint32_t)perio*(1000/portTICK_PERIOD_MS),100);
    xTimerStart(xTimer_Cycle,100);

}

void print_task_states() {
  const UBaseType_t maxTasks = 20; // Nombre maximum de tâches à afficher
  TaskStatus_t taskStatusArray[maxTasks];

  // Récupère l'état des tâches (sans temps CPU)
  UBaseType_t taskCount = uxTaskGetSystemState(taskStatusArray, maxTasks, NULL);

  if (taskCount == 0) {
    Serial.println("Aucune tâche détectée.");
    return;
  }

  // En-tête
  Serial.println("Nom               Etat   Prio Stack");
  Serial.println("************************************");

  for (UBaseType_t i = 0; i < taskCount; i++) {
    char state;

    switch (taskStatusArray[i].eCurrentState) {
      case eRunning:   state = 'R'; break;
      case eReady:     state = 'Y'; break;
      case eBlocked:   state = 'B'; break;
      case eSuspended: state = 'S'; break;
      case eDeleted:   state = 'D'; break;
      default:         state = '?'; break;
    }

    Serial.printf("%-18s %c     %2u   %5u\n\r",
      taskStatusArray[i].pcTaskName,
      state,
      (unsigned int)taskStatusArray[i].uxCurrentPriority,
      (unsigned int)taskStatusArray[i].usStackHighWaterMark
    );
  }
}

// Fonction de diagnostic WiFi améliorée
void diagnoseWiFiError() {
  Serial.println("\n=== DIAGNOSTIC WiFi DÉTAILLÉ ===");

  // 1. Informations de configuration
  Serial.println("1. Configuration WiFi :");
  Serial.printf("   - SSID: %s\n\r", nom_routeur);
  Serial.printf("   - Mot de passe: %s\n\r", (strlen(mdp_routeur) > 0) ? "***configuré***" : "NON CONFIGURÉ");
  Serial.printf("   - Mode réseau: %d\n\r", mode_reseau);

  // 2. Configuration IP
  Serial.println("2. Configuration IP :");
  Serial.printf("   - IP statique: %s\n\r", makeIPAddress(local_ip).toString().c_str());
  Serial.printf("   - Gateway: %s\n\r", makeIPAddress(gateway).toString().c_str());
  Serial.printf("   - Subnet: %s\n\r", makeIPAddress(subnet).toString().c_str());
  Serial.printf("   - DNS1: %s\n\r", makeIPAddress(primaryDNS).toString().c_str());
  Serial.printf("   - DNS2: %s\n\r", makeIPAddress(secondaryDNS).toString().c_str());

  // 3. État actuel du WiFi
  Serial.println("3. État WiFi actuel :");
  wl_status_t status = WiFi.status();
  Serial.printf("   - Status: %d (", status);
  switch (status) {
    case WL_IDLE_STATUS: Serial.print("IDLE"); break;
    case WL_NO_SSID_AVAIL: Serial.print("NO_SSID_AVAIL"); break;
    case WL_SCAN_COMPLETED: Serial.print("SCAN_COMPLETED"); break;
    case WL_CONNECTED: Serial.print("CONNECTED"); break;
    case WL_CONNECT_FAILED: Serial.print("CONNECT_FAILED"); break;
    case WL_CONNECTION_LOST: Serial.print("CONNECTION_LOST"); break;
    case WL_DISCONNECTED: Serial.print("DISCONNECTED"); break;
    case WL_NO_SHIELD: Serial.print("NO_SHIELD"); break;
    default: Serial.print("UNKNOWN"); break;
  }
  Serial.println(")");

  // 4. Informations sur les réseaux disponibles
  Serial.println("4. Reseaux WiFi disponibles :");
  int n = WiFi.scanNetworks();
  if (n == 0) {
    Serial.println("   Aucun réseau trouve");
  } else {
    Serial.printf("   %d réseaux trouves:\n\r", n);
    for (int i = 0; i < min(n, 5); ++i) { // Affiche seulement les 5 premiers
      Serial.printf("   - %s (RSSI: %ld, Ch: %ld, %s)\n\r",
        WiFi.SSID(i).c_str(),
        WiFi.RSSI(i),
        WiFi.channel(i),
        (WiFi.encryptionType(i) == WIFI_AUTH_OPEN) ? "Ouvert" : "Securise");
    }
  }

  // 5. Diagnostic des erreurs courantes
  Serial.println("5. Diagnostic des erreurs :");
  if (strlen(nom_routeur) == 0) {
    Serial.println("   ❌ ERREUR: SSID non configure");
  }
  if (strlen(mdp_routeur) == 0) {
    Serial.println("   ❌ ERREUR: Mot de passe non configure");
  }
  if (status == WL_NO_SSID_AVAIL) {
    Serial.println("   ❌ ERREUR: SSID non trouve dans la zone");
  }
  if (status == WL_CONNECT_FAILED) {
    Serial.println("   ❌ ERREUR: Echec de connexion (mot de passe incorrect ?)");
  }
  if (status == WL_CONNECTION_LOST) {
    Serial.println("   ❌ ERREUR: Connexion perdue");
  }
  if (local_ip[0] == 0) {
    Serial.println("   ⚠️  ATTENTION: Configuration IP non definie");
  }

  // 6. Recommandations
  Serial.println("6. Recommandations :");
  if (status == WL_NO_SSID_AVAIL) {
    Serial.println("   - Verifiez que le SSID est correct");
    Serial.println("   - VVerifiez que le routeur WiFi est allume");
    Serial.println("   - VVerifiez la portee du signal WiFi");
  }
  if (status == WL_CONNECT_FAILED) {
    Serial.println("   - VVerifiez le mot de passe WiFi");
    Serial.println("   - VVerifiez le type de securite (WPA/WPA2/WEP)");
  }
  if (local_ip[0] == 0) {
    Serial.println("   - Configurez une adresse IP statique");
  }

  Serial.println("=== FIN DIAGNOSTIC ===\n\r");
}

// Fonction de connexion WiFi avec diagnostic amélioré
uint8_t connectWiFiWithDiagnostic() {
  if (log_detail>=4) Serial.println("\n=== TENTATIVE DE CONNEXION WiFi ===");

  // Vérifications préliminaires
  if (strlen(nom_routeur) == 0) {
    Serial.println("❌ ERREUR: SSID non configure");
    return 1;
  }

  if (log_detail>=3) Serial.printf("Connexion au reseau: %s\n\r", nom_routeur);
    // Configuration WiFi en mode Station pour ESP-NOW
    WiFi.setAutoReconnect(false);
    WiFi.mode(WIFI_STA);

    // 🔍 DIAGNOSTIC: Forcer le canal WiFique si définie
  if (local_ip[0] != 0) {
      IPAddress ipLocal = makeIPAddress(local_ip);
      IPAddress ipGateway = makeIPAddress(gateway);
      IPAddress ipSubnet = makeIPAddress(subnet);
      IPAddress ipPrimaryDNS = makeIPAddress(primaryDNS);
      IPAddress ipSecondaryDNS = makeIPAddress(secondaryDNS);
      ipServeur = makeIPAddress(ip_serveur);

      if (log_detail>=3) Serial.printf("Configuration IP statique: %s\n\r", ipLocal.toString().c_str());
      if (!WiFi.config(ipLocal, ipGateway, ipSubnet, ipPrimaryDNS, ipSecondaryDNS)) {
      Serial.println("❌ ERREUR: Echec de configuration IP statique");
      return 2;
    }
  } else {
    Serial.println("Configuration IP automatique (DHCP)");
  }

  // Tentative de connexion
  if (log_detail>=4) Serial.println("Tentative de connexion...");
  WiFi.begin(nom_routeur, mdp_routeur);

  // Attente de connexion avec feedback
  unsigned long startTime = millis();
  const unsigned long timeout = 5000;
  int dots = 0;

  while (WiFi.status() != WL_CONNECTED && (millis() - startTime) < timeout) {
    delay(100);
    Serial.print(".");
    dots++;
    if (dots % 20 == 0) Serial.println(); // Retour à la ligne tous les 10 secondes

    // Reset du watchdog pendant la connexion WiFi
    #ifdef WatchDog
      esp_task_wdt_reset();
    #endif
  }

  // Vérification du résultat
  if (WiFi.status() == WL_CONNECTED) {
    if (log_detail>=4) {
      Serial.println("✅ WiFi connecte avec succes !");
      Serial.printf("   - Canal: %ld\n\r", WiFi.channel());
      Serial.printf("   - Masque: %s\n\r", WiFi.subnetMask().toString().c_str());
      Serial.printf("   - Gateway: %s\n\r", WiFi.gatewayIP().toString().c_str());
      Serial.printf("   - DNS: %s\n\r", WiFi.dnsIP().toString().c_str());
    }
    if (log_detail>=1) {
      Serial.printf("   - Adresse IP: %s\n\r", WiFi.localIP().toString().c_str());
      Serial.printf("   - RSSI: %d dBm  Canal: %d\n\r", WiFi.RSSI(), WiFi.channel());
    }
    // Optimisation consommation : activation du Modem Sleep
    WiFi.setSleep(false);
    return 0;

     } else {
    Serial.println("❌ ECHEC de connexion WiFi");
    WiFi.disconnect(false, false);
    Serial.printf("[WiFi] arrêt des tentatives après %lu ms (status=%d).\n\r",
                  (unsigned long)timeout, (int)WiFi.status());
    return 3;
  }
}


// Fonction de connexion WiFi rapide
uint8_t connectWiFiRapide()
{
  // Vérifications préliminaires
  if (strlen(nom_routeur) == 0) {
    Serial.println("❌ ERREUR: SSID non configure");
    return 1;
  }

  if (log_detail>=3) Serial.printf("Connexion rapide au reseau: %s\n\r", nom_routeur);
    // Configuration WiFi en mode Station pour ESP-NOW
    WiFi.setAutoReconnect(false);
    WiFi.mode(WIFI_STA);

    // 🔍 DIAGNOSTIC: Forcer le canal WiFique si définie
  if (local_ip[0] != 0) {
      IPAddress ipLocal = makeIPAddress(local_ip);
      IPAddress ipGateway = makeIPAddress(gateway);
      IPAddress ipSubnet = makeIPAddress(subnet);
      IPAddress ipPrimaryDNS = makeIPAddress(primaryDNS);
      IPAddress ipSecondaryDNS = makeIPAddress(secondaryDNS);

      if (log_detail>=3) Serial.printf("Configuration IP statique: %s\n\r", ipLocal.toString().c_str());
      if (!WiFi.config(ipLocal, ipGateway, ipSubnet, ipPrimaryDNS, ipSecondaryDNS)) {
      Serial.println("❌ ERREUR: Échec de configuration IP statique");
      return 2;
    }
  } else {
    Serial.println("Configuration IP automatique (DHCP)");
  }

  // Tentative de connexion
  if (log_detail>=4) Serial.println("Tentative de connexion...");
  WiFi.begin(nom_routeur, mdp_routeur);

  const unsigned long startTime = millis();
  const unsigned long timeout = 5000;
  while (WiFi.status() != WL_CONNECTED && millis() - startTime < timeout)
  {
    vTaskDelay(pdMS_TO_TICKS(100));
    #ifdef WatchDog
      esp_task_wdt_reset();
    #endif
  }

  if (WiFi.status() == WL_CONNECTED)
  {
    WiFi.setSleep(false);
    return 0;
  }

  WiFi.disconnect(false, false);
  Serial.printf("[WiFi] connexion rapide expirée après %lu ms (status=%d); scan arrêté.\n\r",
                (unsigned long)timeout, (int)WiFi.status());
  return 3;
}

// Fonction de protection UART pendant la connexion WiFi
void protectUARTDuringWiFi() {
  // Vider le buffer UART avant la connexion WiFi
  while (Serial.available()) {
    Serial.read();
  }

  // Pause pour laisser le temps au WiFi de s'initialiser
  delay(100);

  // Reset du watchdog pendant cette opération critique
  #ifdef WatchDog
    esp_task_wdt_reset();
  #endif
}

uint8_t decod_asc8 (const uint8_t * index)
{
	uint8_t val=0;
	for (uint8_t i=0; i<2; i++)
	{
		uint8_t car = *(index+1-i);
		if (( car >='0') && ( car <= '9'))
				val |= ((car-'0')<<(i*4));
		else if (( car >='A') && ( car <= 'F'))
				val |= ((car-'A'+10)<<(i*4));
	}
	return val;
}

uint16_t decod_asc16 (uint8_t * index)
{
	uint16_t val=0;
	for (uint8_t i=0; i<4; i++)
	{
		uint8_t car = *(index+3-i);
		if (( car >='0') && ( car <= '9'))
				val |= ((car-'0')<<(i*4));
		else if (( car >='A') && ( car <= 'F'))
				val |= ((car-'A'+10)<<(i*4));
	}
	return val;
}

static uint8_t envoyer_data_gateway_direct(Message_Struct *mess_esp, uint8_t node)
{
  if (node < NB_NODES &&
      (Node[node].mac_node[0] || Node[node].mac_node[3] ||
       Node[node].mac_node[4]) &&
      esp_now_actif == 1)
  {
    if (WiFi.getMode() != WIFI_STA && WiFi.getMode() != WIFI_AP_STA)
    {
      WiFi.mode(WIFI_STA);
      if (log_detail >= 4) Serial.println("WiFi mode set to STA for ESP-NOW");
    }

    if (!esp_initialise)
    {
      Serial.println("Initializing ESP-NOW");
      if (esp_now_init() != ESP_OK)
      {
        Serial.println("Error initializing ESP-NOW");
        ESP.restart();
      }

      esp_now_register_send_cb(OnDataSent);
      esp_now_register_recv_cb(OnDataRecv);
      esp_initialise = true;
    }

    esp_now_peer_info_t peerInfo;
    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, Node[node].mac_node, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;
    peerInfo.ifidx = WIFI_IF_STA;

    uint8_t deliverySuccess = false;
    uint8_t current_channel;
    if (!last_wifi_channel || last_wifi_channel > 13) last_wifi_channel = 1;

    if (log_detail>=3) Serial.printf("etat_now initial: %i, last_wifi_channel initial: %i\n\r", etat_now, last_wifi_channel);

    if (etat_now == 0)  // etat précédent : initial (non encore tenté)
    {
      // on commence par WIFI_CHANNEL puis on essaye tous les autres
      for (uint8_t k = 0; k < 13; k++)
      {
        current_channel = k + last_wifi_channel;
        if (current_channel > 13) current_channel -= 13;
        deliverySuccess = envoi_now(current_channel, &peerInfo, mess_esp);
        if (deliverySuccess) break;
      }
      etat_now = deliverySuccess ? 2 : 1;  // 2:réussi 1:raté(jamais réussi)
    }
    else if (etat_now == 2)  // envoi précédent :réussi
    {
      deliverySuccess = envoi_now(last_wifi_channel, &peerInfo, mess_esp);
      if (!deliverySuccess) etat_now = 4;  // envoi actuel échoué, apres une réussite
    }
    else if (etat_now == 1 || etat_now == 3) // envoi précédent : échoué ou partiellement réussi
    {
      // on alterne : 1:essaye WIFI_CHANNEL  3:essaye un nouveau canal
      if (etat_now == 1)
      {
        etat_now=3;
        deliverySuccess = envoi_now(WIFI_CHANNEL, &peerInfo, mess_esp);
      }
      else
      {
        etat_now=1;
        deliverySuccess = envoi_now(last_wifi_channel, &peerInfo, mess_esp);
      }

      if (deliverySuccess) etat_now = 2; // envoi actuel réussi
      else
      {
      if (etat_now == 1) last_wifi_channel++; // si on alterne, on change de canal
        if (last_wifi_channel > 13) last_wifi_channel = 1;
      }
    }
    else if (etat_now == 4) // envoi précédent échoué, mais celui d'avant réussi
    {
      // reessaye tous les canaux wifi et on termine par le premier
      for (uint8_t k = 0; k < 14; k++)
      {
        current_channel = k + last_wifi_channel;
        if (current_channel > 13) current_channel -= 13;
        deliverySuccess = envoi_now(current_channel, &peerInfo, mess_esp);
        if (deliverySuccess) break;
      }
      etat_now = deliverySuccess ? 2 : 3;
    }
    else etat_now = 0;

    if (log_detail >= 3) Serial.printf("etat_now:%i\n\r", etat_now);
    return 1 - deliverySuccess;
  }

  Serial.println("Adresse Mac gateway nulle");
  return 2;
}

// appel par le sequenceur pour envoyer 1 message dans la queue.
// appel direct pour envoyer le dernier message de la queue.
// return : 0:parti 1a2:erreur
uint8_t traitement_queue_data_gateway(uint8_t mise_veille, uint8_t node)
{
  uint8_t result = 0;

  if (node >= NB_NODES ||
      !ensure_gateway_queue() ||
      xSemaphoreTake(gatewayProcessMutex, portMAX_DELAY) != pdTRUE)
      {
        result = 2;
      }
  if (result == 2)
  {
    Serial.println("Erreur : queue d'envoi node indisponible");
    return result;
  }

  Message_Struct message;
  uint8_t messageSize = 0;
  bool hasMessage = false;

  if (xSemaphoreTake(gatewayQueueMutex, portMAX_DELAY) == pdTRUE)
  {
    const size_t used = node_buffer_used(node);
    if (used > 0)
    {
      messageSize = Node[node].queue_tx[Node[node].head];
      if (messageSize < 4 || messageSize > 220 ||
          static_cast<size_t>(messageSize) + 1 > used)
      {
        //Serial.println("Corruption du buffer gateway : taille invalide");
        reset_node_buffer(node);
        result = 1;
      }
      else
      {
        node_buffer_read_message(node, &message, messageSize);
        hasMessage = true;
      }
    }
    xSemaphoreGive(gatewayQueueMutex);
  }

  if (hasMessage && result == 0)
  {
    if (log_detail>=4)  Serial.printf("Message statut avant1  : %u\n\r", message.statut);
    if (log_detail>=4) Serial.printf("Node buffer used: %u, messageSize: %u\n\r", node_buffer_used(node), messageSize);
    if (node_buffer_used(node) == messageSize+1) message.statut = (message.statut | 0b100);
    if (log_detail>=4)  Serial.printf("Message statut apres: %u\n\r", message.statut);
    result = envoyer_data_gateway_direct(&message, node);
    if (log_detail >= 3)
      Serial.printf("Message envoye : result=%d, longueur=%d\n\r",
                    result, message.longueur);
    if (result != 0)
      Serial.printf("Message conserve dans le buffer  : result=%d\n\r",
                    result);

    if (result == 0 &&
        xSemaphoreTake(gatewayQueueMutex, portMAX_DELAY) == pdTRUE)
    {
      const size_t usedBefore = node_buffer_used(node);
      const size_t recordSize = static_cast<size_t>(messageSize) + 1;
      if (usedBefore < recordSize)
      {
        Serial.println("Corruption du buffer gateway : longueur incohérente");
        reset_node_buffer(node);
        result = 1;
      }
      else
      {
        Node[node].head =
            (Node[node].head + recordSize) % NB_OCTETS_NODE_TX;
        if (usedBefore == recordSize && Node[node].head != Node[node].tail)
        {
          Serial.println("Corruption du buffer gateway : head != tail");
          reset_node_buffer(node);
          result = 1;
        }
      }
      xSemaphoreGive(gatewayQueueMutex);
    }
  }

  if (result == 0 && xSemaphoreTake(gatewayQueueMutex, portMAX_DELAY) == pdTRUE)
  {
    const uint16_t remaining = gateway_buffer_message_count(node);
    xSemaphoreGive(gatewayQueueMutex);
    if (remaining > 0 && gatewayQueueTimer[node] != NULL)  // autres messages à envoyer
    {
      xTimerStart(gatewayQueueTimer[node], 0); // nota : le timer redémarre à 0 à chaque appel
      if (log_detail >= 1)
        Serial.printf("Messages restants dans le buffer a envoyer : %u\n\r", remaining);
    }
    else // plus de message à envoyer
    {
      if (log_detail >= 2)  Serial.printf("Plus de Messages dans le buffer RTC. Statut:%d Reveil:%d\n\r", My_statut&3, type_reveil);
      if ((type_reveil <=3)  && mise_veille && ((My_statut & 3) == 1))  // reveil timer, PIR ou inconnu
      {
        uint64_t sleep_time = (uint64_t)periode_cycle * 60 * 1000000;
        if (mode_rapide==12)
        sleep_time = (uint64_t)periode_cycle * 1000000;

        passage_deep_sleep( sleep_time, 3); // apres envoi de messages multiples
      }
    }
  }
  else
  {
    if ((type_reveil <=3)  && mise_veille)  // reveil timer, PIR ou inconnu
    {
      uint64_t sleep_time = (uint64_t)periode_cycle * 60 * 1000000;
      if (mode_rapide==12)
      sleep_time = (uint64_t)periode_cycle * 1000000;

      passage_deep_sleep( sleep_time, 4); // apres fin d'essai avec échec d'envoi de messages multiples
    }
  }
  if (log_detail >= 1) Serial.printf("Fin d'envoi du message : result=%d\n\r", result);

  if (result != 2) xSemaphoreGive(gatewayProcessMutex);
  return result;
}

// envoi direct ou mise en queue
// return :
// 0: message mis en queue et parti
// 1à2: message mis en queue, test d'envoi mais erreur
// 3à6 : erreur
// 7: ok :mis en queue ok mais pas envoyé car node en veille
uint8_t envoi_data(Message_Struct mess_esp, uint8_t node)
{
  if (node >= NB_NODES) return 3;

  if (!(Node[node].Nstatut & 3)  ||
      !(Node[node].mac_node[0] || Node[node].mac_node[3] ||
        Node[node].mac_node[4]) ||
      esp_now_actif != 1)
  {
    Serial.println("Adresse Mac destinataire nulle");
    return 3;
  }

  if (!ensure_gateway_queue())
    return 3;

  const size_t messageSize = mess_esp.longueur + 3;
  if (messageSize < 5 || messageSize > 220 ||
      messageSize > sizeof(Message_Struct))
    return 3;

  if (xSemaphoreTake(gatewayQueueMutex, portMAX_DELAY) != pdTRUE)
    return 4;

  const size_t used = node_buffer_used(node);
  const size_t recordSize = messageSize + 1;
  if (used + recordSize >= NB_OCTETS_NODE_TX)
  {
    xSemaphoreGive(gatewayQueueMutex);  // pas assez de place dans le buffer
    return 5;
  }
  mess_esp.statut = (mess_esp.statut & 0x1F) | 0x40;  // bit 0 à 5

  node_buffer_write_message(node, &mess_esp, static_cast<uint8_t>(messageSize));
  xSemaphoreGive(gatewayQueueMutex);

  // Un échec d'ack laisse le premier bloc en tête ; une nouvelle insertion
  // déclenchera une nouvelle tentative.
  uint8_t num_queue = gateway_buffer_message_count(node);
  if (log_detail >=1) Serial.printf("======= ENVOI MESSAGE ===== queue:%i my_statut:%d\n\r",num_queue, My_statut&3);
  if (log_detail>=3)
  {
    Serial.printf("Message ajoute au buffer RTC (taille: %zu, octets utilises: %zu, head: %u, tail: %u)\n\r",
                  messageSize,
                  used + recordSize,
                  Node[node].head,
                  Node[node].tail);
  }
  // Impression du message mis en queue en hexadécimal pour le débogage
  if (log_detail>=2) {
    for (size_t i = 0; i < messageSize; i++)
    {
      Serial.printf("%02X ", ((uint8_t*)&mess_esp)[i]);
    }
    Serial.println();
  }
  if ((Node[node].Nstatut & 3) == 3)  // 3:actif
  {
    Serial.println("envoi message immediat au node");
    return traitement_queue_data_gateway(0, node);  // sans mise en veille à la fin
  }
  else
  {
    Serial.println("pas d'envoi car node en veille");
    return 7; // ok mais node en veille
  }
}

uint8_t envoi_now(uint8_t channel, esp_now_peer_info_t * peerInfo, Message_Struct * message)
{
  uint8_t result = false;
  if (log_detail >= 3) Serial.printf("\n--- Essai canal %d ---\n\r", channel);
  uint8_t actual_channel = 0;
  wifi_second_chan_t second;

  if (WiFi.status() != WL_CONNECTED)
  {
    esp_err_t err = esp_wifi_set_promiscuous(true);
    if (err == ESP_OK)
    {
      err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
      esp_err_t promiscuous_err = esp_wifi_set_promiscuous(false);
      if (err == ESP_OK) err = promiscuous_err;
    }

    esp_err_t get_channel_err = esp_wifi_get_channel(&actual_channel, &second);
    if (err != ESP_OK || get_channel_err != ESP_OK || actual_channel != channel)
    {
      Serial.printf("⚠️ Echec changement canal (demande:%d, actuel:%d, erreur:%s)\n\r",
                    channel, actual_channel,
                    esp_err_to_name(err != ESP_OK ? err : get_channel_err));
      return false;
    }

    delay(50);
    peerInfo->channel = actual_channel;
    if (log_detail >= 1) Serial.printf("STA non connecte : channel actuel: %d\n\r", actual_channel);
  }
  else  // Wifi deja connecté, on ne peut pas changer de canal, on envoie sur le canal actuel
  {
    actual_channel = WiFi.channel();
    peerInfo->channel = actual_channel;
    Serial.printf("STA connecte : channel actuel: %d\n\r", actual_channel);
  }

  esp_err_t peer_err;
  if (esp_now_is_peer_exist(peerInfo->peer_addr))
  {
    peer_err = esp_now_mod_peer(peerInfo);
  }
  else
  {
    peer_err = esp_now_add_peer(peerInfo);
  }
  if (peer_err != ESP_OK)
  {
    Serial.printf("Erreur configuration peer: %s\n\r", esp_err_to_name(peer_err));
    return false;
  }

  ackReceived = 0;
  ackChannel = -1;
  ackExpectedSequence = message->num_seq;
  esp_err_t resulta = esp_now_send(peerInfo->peer_addr, (uint8_t *) message, message->longueur + 3);

  if (log_detail >= 1)
  {
    Serial.printf("Envoi message : ");
    for (int i = 0; i < message->longueur + 3; i++) Serial.printf("%02X ", ((uint8_t*)message)[i]);
      Serial.println();
  }

  if (resulta == ESP_OK)
  {
    if (message->statut & 0b1000)
    {
      ackReceived = 1;  // pas d'ack demandé => ok
    }
    else
    {
      int wait = 0;
      while (!ackReceived && wait < 200)  // max 500ms
      {
        delay(5);
        wait++;
      }
      if (ackReceived && (log_detail >= 2)) Serial.printf("✅ Ack Recu en %i ms\n\r", wait * 5);
    }
    if (ackReceived)
    {
      result = true;
      if (last_wifi_channel != actual_channel)
      {
        last_wifi_channel = actual_channel;
        requete_SetReg(42, last_wifi_channel, 1);
        WIFI_CHANNEL = last_wifi_channel;
        Serial.printf("🔄 Mise à jour canal WiFi valide: %d\n\r", WIFI_CHANNEL);
      }
    }
  }
  else Serial.println("❌ Echec d'envoi");

  return result;
}

//#if defined(ARDUINO_ARCH_ESP32) && defined(WIFI_TX_INFO_T)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
//#if defined(ARDUINO_ARCH_ESP32) && defined(WIFI_TX_INFO_T)
void OnDataSent(const wifi_tx_info_t* info, esp_now_send_status_t status)
#else
void OnDataSent(const uint8_t* mac_addr, esp_now_send_status_t status)
#endif
{
    /*if (status == ESP_NOW_SEND_SUCCESS) {
        ackReceived = true;
        ackChannel = WiFi.channel();  // canal courant
    }*/
}

float absoluteHumidity(float temperature, float relativeHumidity)
{
  return (1324.7f * relativeHumidity / 100.0f *
          exp((17.67f * temperature) / (temperature + 243.5f))) /
         (273.15f + temperature);
}


void traitement_reveil_periodique()
{
  // envoi d'un message pour signaler le réveil périodique
  Serial.printf("longueur HV2%i\n\r", strlen("HV2"));
  envoi_mess_esp("HV2");

}

void Capteur_message_recu(St_Message_t &msgE)
{
  if ((msgE.longueur < 7) || (msgE.longueur > MSG_SIZE))
    return;

  uint8_t code = msgE.msg[2];
  uint8_t code2 = msgE.msg[3];
  uint8_t num_seq = msgE.msg[4];
  uint8_t statut = msgE.msg[5];


  num_sequentiel = num_seq;
  if (code == 'K')
    return;

  if (!(statut & 0b1000)) // demande d'ack => envoi ack
  {
    envoi_ack(msgE);
  }

  Serial.printf("Capteur lg:%i code1: %c code2:%c\n\r", msgE.longueur, code, code2);

  {
    if (code=='V')  // veille
    {
      if (code2=='0')  // arret reveil periodique
      {
        reveil_periodique = 0;
        xTimerStop(xTimer_ReveilPeriodique,100);
      }
      else if (code2=='1')  // activation reveil periodique
      {
        uint16_t periode;
        const uint16_t payloadLength = msgE.longueur - 7;
        if (payloadLength > MAX_PAYLOAD)
          return;
        uint8_t payload[MAX_PAYLOAD + 1] = {};
        memcpy(payload, &msgE.msg[6], payloadLength);
        payload[payloadLength] = 0;
        const bool res = Extract_numerique(payload, periode);
        if (log_detail>=2) Serial.printf("reveil periodique : %isec  res:%i\n\r", periode, res);
        if (res && periode>=10 && periode <=600)  // periode entre 10 secondes et 10 minutes
        {
          reveil_periodique = periode;
          xTimerChangePeriod(xTimer_ReveilPeriodique, periode*(1000/portTICK_PERIOD_MS),100);
          xTimerStart(xTimer_ReveilPeriodique,100);
        }
      }
    }

    //traitement_message_recu_appli(msg);
  }
}

void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
  if ((info == nullptr) || (info->src_addr == nullptr) ||
      (data == nullptr) || (len < 7) ||
      (len > (int)sizeof(Message_Struct))) {
    Serial.println("[ESP-NOW RX] Longueur de message invalide");
    return;
  }

  EspNowRecvMsg_t espRecv = {};

  // niveau de réception RSSI
  if (info != nullptr && info->rx_ctrl != nullptr)  last_rssi = info->rx_ctrl->rssi;
  else last_rssi=0;
  espRecv.rssi = last_rssi;

  memcpy(espRecv.src_addr, info->src_addr, 6);
  memcpy(&espRecv.msg, data, len);
  espRecv.len = len;
  if ((espRecv.msg.longueur < 4) ||
      (espRecv.msg.longueur > MAX_PAYLOAD + 4) ||
      (len != (int)espRecv.msg.longueur + 3))
  {
    Serial.println("[ESP-NOW RX] En-tete Message_Struct invalide");
    return;
  }

  if (log_detail>=1)
  {
    // Afficher le canal WiFi actuel
    uint8_t current_channel;
    wifi_second_chan_t second;
    esp_wifi_get_channel(&current_channel, &second);
    Serial.printf("Message du node:%c canal:%d\n\r", espRecv.msg.emetteur, current_channel);
    Serial.printf("   Donnees recues: ");
    for (uint8_t i = 0; i < len; i++) Serial.printf("%02X ", ((uint8_t*)&(espRecv.msg))[i]);
    Serial.println();
  }


  if (((espRecv.msg.destinataire & 0x7F) == My_Address) &&
      (espRecv.msg.code == 'K'))
  {
    if (log_detail>=1) Serial.println("Ack recu");
    if (ackExpectedSequence == espRecv.msg.num_seq)
    {
      if (log_detail>=2) Serial.println("Ack recu correct");
      ackReceived = true;

      uint8_t node;
      if (ident_node(espRecv.msg.emetteur, &node) == 0)
      {
        const time_t timestamp_now = time(nullptr);
        if (init_time != 0 && timestamp_now > 0 &&
            static_cast<uint64_t>(timestamp_now) <= UINT32_MAX)
          Node[node].dernier_timestamp_reçu =
              static_cast<uint32_t>(timestamp_now);
        else
          Serial.println("[ACK] Heure systeme invalide pour le node");
        if (espRecv.msg.code2 == 1)
        {
          if (log_detail>=2) Serial.println("Le node distant a des messages en attente a envoyer");
          if (((My_statut & 3) != 3) && (gatewayQueueTimer[node] != NULL))
          {
            xTimerStart(gatewayQueueTimer[node], 0);
            if (log_detail >= 3) Serial.println("timer demarre");
          }
        }
      }
    }
    else
    {
      Serial.println("Numéro d'Ack incorrect");
    }
  }

  if (xQueueSend(QueueEspNow, &espRecv, 0) != pdTRUE) {
    Serial.println("⚠️ QueueEspNow pleine");
    return;
  }
  systeme_eve_t evt = { EVENT_ESP_RECV, 0 };
  if (xQueueSend(eventQueue, &evt, 0) != pdTRUE) {
    erreur_queue++;
    Serial.println("⚠️ eventQueue pleine (ESP_RECV)");
  }
}

void envoi_ack(St_Message_t &msg)
{
  Message_Struct ack_msg;
  ack_msg.destinataire = msg.msg[0] | 0x80;  // bit fort à 1 pour indiquer que c'est un message hexadécimal
  ack_msg.emetteur = My_Address ;
  ack_msg.longueur = 4+0;  // longueur du payload
  ack_msg.num_seq = num_sequentiel;  // renvoyer le numéro séquentiel reçu
  ack_msg.statut = 1;  // ce node est en veille
  if (My_statut == 3)  ack_msg.statut = 0b11; // mode actif
  ack_msg.code = 'K';    // code pour ACK

  ack_msg.code2 = 0;     // 0 si pas de message à envoyer, 1 si il y en a.
  uint8_t node;
  uint8_t res_node = conversion_node(msg.msg[0], &node);
  if (!res_node)   // On ne renvoie un ack qu'a un node deja valide
  {
    if (node_buffer_used(node) > 0) ack_msg.code2 = 1;  // il y a des messages dans la queue d'envoi
    envoi_data(ack_msg, node);

    /*esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, src_addr, ESP_NOW_ETH_ALEN);

    peer.channel = 0;          // canal WiFi courant
    peer.ifidx = WIFI_IF_STA;  // interface utilisée
    peer.encrypt = false;

    if (!esp_now_is_peer_exist(peer.peer_addr)) {
      esp_err_t err = esp_now_add_peer(&peer);
      if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
        Serial.printf("Erreur ajout peer: %d (%s)\n",
                      err, esp_err_to_name(err));
        return;
      }
    }

    if (log_detail>=2) Serial.printf("src_addr:%02x:%02x:%02x:%02x:%02x:%02x dest:%02X emetteur:%02X long:%d num_seq:%d stat:%02X code:%c code2:%02X \n",
                  src_addr[0], src_addr[1], src_addr[2], src_addr[3], src_addr[4], src_addr[5],
                  ack_msg.destinataire, ack_msg.emetteur, ack_msg.longueur, ack_msg.num_seq, ack_msg.statut, ack_msg.code, ack_msg.code2);
    esp_err_t result = esp_now_send(src_addr, (uint8_t *)&ack_msg, ack_msg.longueur+3);
    if (result == ESP_OK) {
      if (log_detail>=2) Serial.println(" Accuse de reception envoye");
    } else {
      Serial.printf("❌ Erreur envoi ACK: %i\n", result);
    }*/

  }
}



#ifdef TELEGRAM


static void purge_historique_telegram(uint16_t maintenant)
{
  while (msg_telegram_nb > 0)
  {
    uint16_t age =
        static_cast<uint16_t>(maintenant - msg_telegram_ticks[msg_telegram_tete]);
    if (age < MSG_TELEGRAM_TICKS_24H)
      break;

    if (++msg_telegram_tete >= NB_MSG_TELEGRAM)
      msg_telegram_tete = 0;
    --msg_telegram_nb;
  }

  if (msg_telegram_nb == 0)
    msg_telegram_tete = 0;
}

// 0:autorisé  1:refusé
uint8_t limite_nb_msg_telegram(uint8_t emetteur)
{
  const uint16_t maintenant = static_cast<uint16_t>(millis() >> 16);
  portENTER_CRITICAL(&msg_telegram_mux);
  purge_historique_telegram(maintenant);

  const uint8_t limite24 =
      Lim24h < NB_MSG_TELEGRAM ? Lim24h : NB_MSG_TELEGRAM;
  const uint8_t max_emetteur_10m = Lim10m / 2;
  const uint8_t max_emetteur_1h = Lim1h / 2;
  const uint8_t max_emetteur_24h = limite24 / 2;
  uint8_t total10m = 0, total1h = 0, total24h = 0;
  uint8_t emetteur10m = 0, emetteur1h = 0, emetteur24h = 0;
  uint8_t index = msg_telegram_tete;

  for (uint8_t i = 0; i < msg_telegram_nb; ++i)
  {
    const uint16_t age =
        static_cast<uint16_t>(maintenant - msg_telegram_ticks[index]);
    const bool meme_emetteur = msg_telegram_emetteurs[index] == emetteur;

    if (age < MSG_TELEGRAM_TICKS_24H)
    {
      ++total24h;
      if (meme_emetteur) ++emetteur24h;
    }
    if (age < MSG_TELEGRAM_TICKS_1H)
    {
      ++total1h;
      if (meme_emetteur) ++emetteur1h;
    }
    if (age < MSG_TELEGRAM_TICKS_10M)
    {
      ++total10m;
      if (meme_emetteur) ++emetteur10m;
    }

    if (++index >= NB_MSG_TELEGRAM)
      index = 0;
  }

  if (total10m >= Lim10m || emetteur10m >= max_emetteur_10m ||
      total1h >= Lim1h || emetteur1h >= max_emetteur_1h ||
      total24h >= limite24 || emetteur24h >= max_emetteur_24h)
  {
    portEXIT_CRITICAL(&msg_telegram_mux);
    return 1;
  }

  uint8_t prochain = msg_telegram_tete + msg_telegram_nb;
  if (prochain >= NB_MSG_TELEGRAM)
    prochain -= NB_MSG_TELEGRAM;
  msg_telegram_ticks[prochain] = maintenant;
  msg_telegram_emetteurs[prochain] = emetteur;
  ++msg_telegram_nb;
  portEXIT_CRITICAL(&msg_telegram_mux);
  return 0;
}


void entretien_limite_nb_msg_telegram()
{
  portENTER_CRITICAL(&msg_telegram_mux);
  purge_historique_telegram(static_cast<uint16_t>(millis() >> 16));
  portEXIT_CRITICAL(&msg_telegram_mux);
}

bool telegramWriteAll(esp_http_client_handle_t client,
                             const char *data, size_t length)
{
  while (length > 0)
  {
    const int written = esp_http_client_write(
        client, data, static_cast<int>(length));
    if (written <= 0)
      return false;
    data += written;
    length -= static_cast<size_t>(written);
  }
  return true;
}

bool validTelegramChatId(const char *value)
{
  if (value == nullptr || value[0] == '\0')
    return false;

  const char *digit = value;
  if (*digit == '-')
    ++digit;
  if (*digit == '\0')
    return false;
  for (; *digit != '\0'; ++digit)
    if (*digit < '0' || *digit > '9')
      return false;
  return true;
}

bool validTelegramTokenParts()
{
  if (tel_token1[0] == '\0' || tel_token2[0] == '\0')
    return false;

  for (const char *digit = tel_token1; *digit != '\0'; ++digit)
    if (*digit < '0' || *digit > '9')
      return false;
  for (const char *character = tel_token2;
       *character != '\0'; ++character)
    if (!isalnum(static_cast<unsigned char>(*character)) &&
        *character != '_' && *character != '-')
      return false;
  return true;
}

bool telegramBuildBotToken(char *botToken, size_t capacity)
{
  if (!validTelegramTokenParts() || !validTelegramChatId(chat_id))
  {
    Serial.println("[TELEGRAM] Configuration incomplete or invalid");
    return false;
  }

  const int tokenLength = snprintf(botToken, capacity, "%s:%s",
                                  tel_token1, tel_token2);
  if (tokenLength <= 0 || static_cast<size_t>(tokenLength) >= capacity)
  {
    Serial.println("[TELEGRAM] Bot token length invalid");
    return false;
  }
  return true;
}


String telegramBuildUrl(const char *botToken, const char *endpoint)
{
  String url = "https://api.telegram.org/bot";
  url += botToken;
  url += "/";
  url += endpoint;
  return url;
}

esp_http_client_handle_t telegramInitHttpClient(const char *url)
{
  esp_http_client_config_t config = {};
  config.url = url;
  config.timeout_ms = 30000;
  config.crt_bundle_attach = esp_crt_bundle_attach;

  esp_http_client_handle_t client = esp_http_client_init(&config);
  if (client == nullptr)
    Serial.println("[TELEGRAM] HTTP client initialization failed");
  return client;
}



esp_err_t telegramOpenPostRequest(
    esp_http_client_handle_t client, const char *contentType,
    int contentLength, const char **failureStage)
{
  *failureStage = "setting POST method";
  esp_err_t error = esp_http_client_set_method(client, HTTP_METHOD_POST);
  if (error == ESP_OK)
  {
    *failureStage = "setting Content-Type";
    error = esp_http_client_set_header(client, "Content-Type", contentType);
  }
  if (error == ESP_OK)
  {
    *failureStage = "opening HTTP request";
    error = esp_http_client_open(client, contentLength);
  }
  return error;
}

bool telegramFetchStatus(esp_http_client_handle_t client, int *statusCode)
{
  if (esp_http_client_fetch_headers(client) < 0)
    return false;
  *statusCode = esp_http_client_get_status_code(client);
  return true;
}

void telegramCleanupHttpClient(esp_http_client_handle_t client)
{
  esp_http_client_close(client);
  esp_http_client_cleanup(client);
}

bool sendMsgToTelegram(const char *message)
{
  if (message == nullptr || message[0] == '\0')
  {
    Serial.println("[TELEGRAM] Invalid msg");
    return false;
  }

  const size_t messageLength = strlen(message);
  if (messageLength > 4096)
  {
    Serial.println("[TELEGRAM] msg trop long");
    return false;
  }

  char botToken[48];
  if (!telegramBuildBotToken(botToken, sizeof(botToken)))
    return false;

  String body;
  if (!body.reserve(16 + strlen(chat_id) + 3 * messageLength))
  {
    Serial.println("[TELEGRAM] pb alloc");
    return false;
  }
  body = "chat_id=";
  body += chat_id;
  body += "&text=";
  const char hex[] = "0123456789ABCDEF";
  for (size_t i = 0; i < messageLength; ++i)
  {
    const unsigned char character =
        static_cast<unsigned char>(message[i]);
    const bool unreserved =
        (character >= 'A' && character <= 'Z') ||
        (character >= 'a' && character <= 'z') ||
        (character >= '0' && character <= '9') ||
        character == '-' || character == '_' ||
        character == '.' || character == '~';
    if (unreserved)
    {
      body += static_cast<char>(character);
    }
    else
    {
      body += '%';
      body += hex[character >> 4];
      body += hex[character & 0x0F];
    }
  }

  if (body.length() > INT_MAX)
  {
    Serial.println("[TELEGRAM] request pb");
    return false;
  }

  String url = telegramBuildUrl(botToken, "sendMessage");

  if (log_detail>=3)
  {
    //Serial.printf("[TELEGRAM] Request URL: %s\n\r", url.c_str());
    //Serial.printf("[TELEGRAM] Request method: POST\n\r");
    //Serial.printf(
    //    "[TELEGRAM] Request header: Content-Type: "
    //    "application/x-www-form-urlencoded\n\r");
    //Serial.printf("[TELEGRAM] Request header: Content-Length: %lu\n\r",
    //              static_cast<unsigned long>(body.length()));
    Serial.printf("[TELEGRAM] Request body: %s\n\r", body.c_str());
  }

  esp_http_client_handle_t client = telegramInitHttpClient(url.c_str());
  if (client == nullptr)
    return false;

  const char *failureStage = nullptr;
  const esp_err_t clientError = telegramOpenPostRequest(
      client, "application/x-www-form-urlencoded",
      static_cast<int>(body.length()), &failureStage);
  bool requestOk = clientError == ESP_OK;

  if (requestOk)
  {
    failureStage = "writing request body";
    requestOk = telegramWriteAll(client, body.c_str(), body.length());
  }

  int statusCode = 0;
  if (requestOk)
  {
    failureStage = "reading response headers";
    requestOk = telegramFetchStatus(client, &statusCode);
  }

  char responseBody[257];
  size_t responseLength = 0;
  if (requestOk && statusCode != 200)
  {
    while (responseLength < sizeof(responseBody) - 1)
    {
      const int bytesRead = esp_http_client_read(
          client, responseBody + responseLength,
          sizeof(responseBody) - 1 - responseLength);
      if (bytesRead <= 0)
        break;
      responseLength += static_cast<size_t>(bytesRead);
    }
    responseBody[responseLength] = '\0';
  }

  telegramCleanupHttpClient(client);

  const bool sent = requestOk && statusCode == 200;
  if (sent)
  {
    if (log_detail >= 3) Serial.println("[TELEGRAM] Message sent");
  }
  else if (!requestOk)
  {
    if (clientError != ESP_OK)
      Serial.printf("[TELEGRAM] Error %d - %s \n\r",
                    static_cast<int>(clientError), failureStage);
    else
      Serial.printf("[TELEGRAM] Fail %s\n\r", failureStage);
  }
  else
  {
    Serial.printf("[TELEGRAM] fail http %d)\n\r", statusCode);
    if (responseLength > 0)
      Serial.printf("[TELEGRAM] API response: %s\n\r", responseBody);
    else
      Serial.println("[TELEGRAM] API response body unavailable");
  }
  return sent;
}

#endif // TELEGRAM


bool write_log_SD(const char *format, ...)
{
  #ifdef SDCARD
    char date[20];
    time_t maintenant = time(NULL);
    struct tm date_locale;

    if (init_time == 0 || maintenant == (time_t)-1 ||
        localtime_r(&maintenant, &date_locale) == NULL ||
        date_locale.tm_mon < 0 || date_locale.tm_mon > 11 ||
        snprintf(date, sizeof(date), "%02d-%s-%02d %02d:%02d:%02d ",
                date_locale.tm_mday, LOG_MONTHS[date_locale.tm_mon],
                (date_locale.tm_year + 1900) % 100, date_locale.tm_hour,
                date_locale.tm_min, date_locale.tm_sec) != 19)
    {
      snprintf(date, sizeof(date), "00-UNK-00 00:00:00 ");
      Serial.println("[LOG SD] Heure non initialisee");
    }

    if (format == NULL)
    {
      Serial.println("[LOG SD] Format invalide");
      return false;
    }

    va_list args;
    va_start(args, format);
    va_list copie;
    va_copy(copie, args);
    int longueur_texte = vsnprintf(NULL, 0, format, copie);
    va_end(copie);
    if (longueur_texte < 0)
    {
      va_end(args);
      Serial.println("[LOG SD] Erreur de formatage");
      return false;
    }

    const size_t longueur_date = 19;
    size_t taille = longueur_date + (size_t)longueur_texte + 2;
    char *ligne = (char *)malloc(taille);
    if (ligne == NULL)
    {
      va_end(args);
      Serial.println("[LOG SD] Memoire insuffisante");
      return false;
    }

    memcpy(ligne, date, longueur_date);
    int resultat = vsnprintf(ligne + longueur_date, (size_t)longueur_texte + 1,
                            format, args);
    va_end(args);
    if (resultat != longueur_texte)
    {
      free(ligne);
      Serial.println("[LOG SD] Erreur de formatage");
      return false;
    }

    for (size_t i = longueur_date; i < longueur_date + (size_t)longueur_texte; ++i)
      if (ligne[i] == '\0' || ligne[i] == '\r' || ligne[i] == '\n')
        ligne[i] = ' ';
    ligne[taille - 2] = '\n';
    ligne[taille - 1] = '\0';

    bool succes =
        appendFile(SD_MMC, "/log.txt", (const uint8_t *)ligne, taille - 1) == 0;
    free(ligne);
  #endif
  return succes;
}

bool write_capt_SD(uint8_t emetteur, const char *format, ...)
{
  if (!isalnum((unsigned char)emetteur))
  {
    Serial.printf("[CAPTEUR SD] Adresse invalide: %u\n\r", emetteur);
    return false;
  }

  time_t maintenant = time(nullptr);
  if (init_time == 0 || maintenant <= 0 ||
      (uint64_t)maintenant > UINT32_MAX)
  {
    Serial.println("[CAPTEUR SD] Heure systeme invalide");
    return false;
  }

  if (format == nullptr)
  {
    Serial.println("[CAPTEUR SD] Format invalide");
    return false;
  }

  va_list args;
  va_start(args, format);
  va_list copie;
  va_copy(copie, args);
  int longueur_donnees = vsnprintf(nullptr, 0, format, copie);
  va_end(copie);
  if (longueur_donnees < 0)
  {
    va_end(args);
    Serial.println("[CAPTEUR SD] Erreur de formatage");
    return false;
  }

  char timestamp[11];
  int longueur_timestamp =
      snprintf(timestamp, sizeof(timestamp), "%lu",
               (unsigned long)(uint32_t)maintenant);
  if (longueur_timestamp <= 0 ||
      (size_t)longueur_timestamp >= sizeof(timestamp))
  {
    va_end(args);
    Serial.println("[CAPTEUR SD] Erreur de formatage du timestamp");
    return false;
  }

  const size_t longueur_prefixe = (size_t)longueur_timestamp + 1;
  const size_t longueur_ligne = longueur_prefixe + (size_t)longueur_donnees;
  char *ligne = (char *)malloc(longueur_ligne + 2);
  if (ligne == nullptr)
  {
    va_end(args);
    Serial.println("[CAPTEUR SD] Memoire insuffisante");
    return false;
  }

  memcpy(ligne, timestamp, (size_t)longueur_timestamp);
  ligne[longueur_timestamp] = ',';
  int resultat = vsnprintf(ligne + longueur_prefixe,
                           (size_t)longueur_donnees + 1, format, args);
  va_end(args);
  if (resultat != longueur_donnees)
  {
    free(ligne);
    Serial.println("[CAPTEUR SD] Erreur de formatage");
    return false;
  }

  for (size_t i = longueur_prefixe; i < longueur_ligne; ++i)
    if (ligne[i] == '\0' || ligne[i] == '\r' || ligne[i] == '\n')
      ligne[i] = ' ';
  ligne[longueur_ligne] = '\n';
  ligne[longueur_ligne + 1] = '\0';

  char chemin[32];
  int longueur_chemin =
      snprintf(chemin, sizeof(chemin), "/Capteurs/Capteur_%c", emetteur);
  if (longueur_chemin < 0 ||
      (size_t)longueur_chemin >= sizeof(chemin))
  {
    free(ligne);
    Serial.println("[CAPTEUR SD] Chemin invalide");
    return false;
  }

  bool succes = appendFile(SD_MMC, chemin, (const uint8_t *)ligne,
                           longueur_ligne + 1) == 0;
  free(ligne);
  return succes;
}
