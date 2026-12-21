#ifndef VARIABLES_H

#define VARIABLES_H

#include <stddef.h>  // for size_t

//----------    CONFIGURATION  ---------------------------

#define END_NODE // Si non defini : il s'agit de la gateway

#define Add_ESP32_Gateway 'B'

#ifdef END_NODE
     #define ADDRESS 'D'   // mettre a jour surtout l'eeprom : 01VEF22:Adresse
     //#define ESP32_ATTACHED_TO_STM32  // ESP32 est raccorde a un STM32 par UART; commenter pour un ESP autonome.
    //#define ESP_VEILLE     // Rôle principal 
     //#define CAMERA
     //#define STM32  // Liaison UART avec le STM32 sur GPIO44 (RX) et GPIO43 (TX)
     //#define ENVOI_LORA
     #define NB_NODES 1

#else   // Gateway
   #define ADDRESS Add_ESP32_Gateway  // Gateway ESP32   // mettre a jour aussi l'eeprom : 01VEF22:Adresse
   #define NB_NODES 10  // 10 capteurs (camera, temp,..)
   #define STM32  // Liaison UART avec le STM32 sur GPIO44 (RX) et GPIO43 (TX)
   #define ENVOI_LORA
   #define TELEGRAM
#endif

//-------------------------------------------------------


#ifdef __cplusplus
  #include <Arduino.h>  // for IPAddress, String types
  // TODO surv web: decommenter ces déclarations lors de la réactivation du contrôle HTTP.
  
  class AsyncWebServerRequest;
  uint32_t logRootHttpRequest(AsyncWebServerRequest *request);
  
  // Forward-declare C++ LPC types/functions so C files including this header don't
  // try to parse C++-only declarations or include C++ headers like <cassert>.
  struct lpc_settings_t;
  int encode_lpc(const lpc_settings_t &settings);
#else
  // C-mode: provide opaque declarations for Arduino C++ types so C files can
  // reference extern variables without including Arduino headers.
  typedef struct IPAddress IPAddress;
  typedef struct String String;
#endif


// variables externes
#define Version "V1.5"



// Hardware
//#define MODE_WT32  // WT32-Eth01 sinon ESP32-CAM ou DOIT ESP32 Devkit V1

//#define DEBUG  // mode station, pas de websocket, pas de sécurite, emulation valeurs STM32
//#define ESP32_v1    // DOIT ESP32 DEVKIt V1


//#define ESP32_v1  // esp32cam
//#define ESP32_uPesy  // uPesy_vroom
#define ESP32_S3
//#define ESP32_Fire2

//#define ESP_TJ_ACTIF

#ifdef ESP_VEILLE
  // en veille 11uA
  // activation pendant 0,4 secondes à 40mA, chaque 15 minutes => 17uA en moyenne
  // si bouton => activation pendant 30 secondes à 120mA (correspnd à 2 jours de veille)
  #define GRAPH2  1 // 0:HUMID_ABS  1:HUMID_REL  2:Capteur PIR
  #define GRAPH3  0
  //#define PIR_ACTIF
  

  //#define Temp_int_HDC1080  // Capteur I2C HDC1080
  #define MODE_Wifi  // Wifi sinon Ethernet
  //#define Sans_securite
  //#define WatchDog
  #define Sans_EspNow
  #define Sans_websocket
  #define OTA
  #define ENVOI
  #define STOCKAGE

#else  // Toujours actif
  //#define ESP32_Fire2_C6
  #define GRAPH2  1 // 0:HUMID_ABS  1:HUMID_REL  2:Capteur PIR
  #define GRAPH3  0
  #define MODE_Wifi  // Wifi sinon Ethernet
  #define Sans_websocket
  #define Sans_securite
  //#define WatchDog
  #define OTA
  #define ENVOI
  #define STOCKAGE

#endif

//#define ENVOI_TEMP_HYGRO // Activer l'envoi des valeurs de température et d'humidité
#define BTN_COUNT 1  // Nombre de boutons


#define SDCARD
//#define Temp_int_DHT22

#define SERVER_ADD 'H'  // envoi des donnees capteur au serveur gateway



#define LATITUDE "48.8461"  // Garches => pour récupération Temp Ext
#define LONGITUDE "2.1889"

//#define CAPT_I2C

//#define Temp_int_DS18B20

// Réseau
//#define NO_RESEAU

//#define Wifi_AP    // AP sinon STA

// #define OTA


// Definir le canal WIFI ici (doit correspondre au routeur pour l'esp_remote)
// ⚠️ IMPORTANT : Ce canal DOIT correspondre au canal de votre routeur WiFi
// "garches" Pour le trouver : regardez les logs de l'esp_remote au démarrage

const uint8_t MAC_SERVEUR[] = {0xB0, 0xCB, 0xD8, 0xE9, 0x0C, 0x74};

#define MSG_SIZE 110
#define MAX_PAYLOAD  MSG_SIZE-8
#define MAX_TEMP 30   // taille max autorisée pour l'envoi des temp/humid

constexpr uint8_t NB_MSG_TELEGRAM = 40;

typedef struct __attribute__((packed)) {   // packed permet d'éviter les octets de padding ajoutés par le compilateur
    uint8_t destinataire;
    uint8_t emetteur;
    uint8_t longueur;
    uint8_t code;
    uint8_t code2;
    uint8_t num_seq;  // pour renvoi Ack
    uint8_t statut;  //  bit0-1:node actif(C) bit2:dernier message  bit3:1:pas d'ack 
    uint8_t payload[MAX_PAYLOAD];
} Message_Struct;


#define NB_OCTETS_NODE_TX 5000  // Définir la taille du buffer de transmission vers la gateway

typedef struct {
  uint8_t Add_node;  // adresse node
  uint8_t type_node;  // 1:camera, 2:capt temp
  uint16_t nb_mess_recu;
  uint8_t Nstatut;  // bits0-1:00:inactif, 01:mode A(veille), 10:modeB(balise), 11:mode C 
  uint8_t mac_node[6];
  uint32_t dernier_timestamp_reçu; // derniere reception de message en s
  uint32_t dernier_tick6s; // en 6s
  bool offset_valide;
  uint8_t num_sequentiel;
  uint8_t actif;  // 1:inactif 2:actif
  uint8_t ordre;  // 100 à 200
  uint8_t nom_capt[13];
  uint16_t head;
  uint16_t tail;
  uint8_t queue_tx[NB_OCTETS_NODE_TX];
} S_Node;


extern S_Node Node[NB_NODES];

// structure des paramètres 
typedef enum ParamType {
  U8,
  U16,
  IP,
  STR,
  U32
} ParamType;

typedef struct Param {
  const char* key;
  uint8_t order;
  ParamType type;
 
  uint32_t min16;   // numeric lower bound (used for U8/U16/U32)
  uint32_t max16;   // numeric upper bound
 
  uint32_t def_u16; // default numeric value (fits U8/U16/U32)
  uint8_t rtc_retained; // 1: preserve the value when RTC state is valid
  uint8_t persist_nvs;  // 1: write parameter changes to NVS
  const char* def_str;
  void* var;
  uint8_t size;      // taille du buffer (0 pour U8/U16)
} Param;

// Forward declarations for variables used in PARAMS
extern uint8_t My_Address;
extern uint8_t log_detail;
extern uint8_t mode_reseau;
extern uint16_t nb_reset;
extern  uint8_t mode_rapide;
extern  uint8_t periode_cycle;
extern uint8_t DelaiWebsocket;
extern  uint8_t skip_graph;
extern uint16_t Seuil_batt_sonde;
extern  uint8_t Nb_jours_Batt_log;
extern uint8_t vit_cpu;
extern uint8_t pas_de_veille;
extern  uint16_t prolong_veille;
extern  uint8_t action_stockage;
extern  uint8_t action_envoi;
extern uint8_t freq_envoi;
extern uint8_t boot_rapide;
extern char latitude[];
extern char longitude[];

extern  uint8_t last_wifi_channel;
extern uint8_t WIFI_CHANNEL;
extern uint8_t local_ip[4];
extern uint8_t gateway[4];
extern uint8_t subnet[4];
extern uint8_t primaryDNS[4];
extern uint8_t secondaryDNS[4];
extern char mac_gw_str[20];
extern uint8_t ip_serveur[4];

extern char nom_routeur[];
extern char mdp_routeur[];
extern uint8_t websocket_on;
extern char ip_websocket[];
extern uint8_t id_websocket;
extern char tel_token1[];
extern char tel_token2[];
extern char chat_id[];

extern uint8_t cap_nb_images;
extern uint8_t cap_interval_dsec;
extern uint8_t cap_size;
extern uint8_t cap_jpg_comp;
extern uint8_t im_x_debut;
extern uint8_t im_x_fin;
extern uint8_t im_y_debut;
extern uint8_t im_y_fin;

extern uint8_t Lim10m, Lim1h, Lim24h;

extern uint16_t val_test;
extern uint8_t battery_level;
extern uint8_t photo_video_en_cours;

extern uint8_t param_tx; // parametre d'ack pour communication esp_now : 0:non 1:oui

// Current camera JPEG quality (camera sensor 'quality' value, e.g. 63..4)
extern uint8_t current_sensor_quality;

extern const size_t PARAMS_COUNT;
extern Param PARAMS[];

extern IPAddress ipServeur;

template<typename T>
void payloadWrite(uint8_t* payload, uint8_t& pos, const T& value)
{
    memcpy(&payload[pos], &value, sizeof(T));
    pos += sizeof(T);
}

extern int8_t last_rssi;

//  -------  CONFIGURATION DES PINS
//  -----------------------------------------------

/* PINOUT DOIT :
0: pour programmation
1: TX pour prog & debug
2: OUT2 : sortie PAC
3: RX pour prog & debug
4: OUT1 : sortie Pompe
5(pin4:markIO35): OUT3 : sortie Arret
12: Btn_reveil
14: SDA Eclairs
15: DSB1820 capteur temp piscine
17: SCL Eclairs
21-22 : SDA, SCL HDC1080
32: IN:capteur DHT22 N°2
33: IN:capteur DHT22 N°1
35:(pin17) (in only) IN : interruption éclairs
36: (in only) IN : capteur pression
39: (in only) IN
*/
/*#define BTN1 14  // Defaut secteur (pullup)
#define BTN2 12  // intrusion    (pullup)
#define BTN3 14  // autoprotection    (pullup)
#define BTN4 15  // marche/Arret    (no pull)  0V:arret 12V:marche
#define BNT5 16  // Reset pour Accesspoint*/


// Pin Reveil
#ifdef ESP32_v1
  #define PIN_REVEIL 12  // Pin de réveil (Bouton externe)
#endif
#ifdef ESP32_Fire2    // Firebeetle
  #define PIN_REVEIL 4  // Pin de réveil (Bouton externe) PIN RTC : 0 à 7
#endif
#ifdef ESP32_uPesy
  #define PIN_REVEIL 34  // Pin de réveil (Bouton externe)
#endif
#ifdef ESP32_S3
  #define PIN_REVEIL 14  // Pin de réveil (Bouton externe)
  #define PIN_Vbatt 10        // Pin Surveillance Batterie (LiPo/2)
  #define PIN_REVEIL2 11  // Pin d'entrée pour interruption (ex: detecteur)
  #define PIN_OUT0 4     // Power pour alimenter le capteur PIR : 10uA
  #define PIN_SDA 8
  #define PIN_SCL 9
#endif

// Structure d'un message uart
#ifdef __cplusplus
static_assert(sizeof(Message_Struct) <= MSG_SIZE - 1,
              "Message_Struct ne tient pas dans St_Message_t");
#endif

typedef struct {
  char message[MSG_SIZE];
  uint16_t length;
} UartMessage;

typedef struct {
  uint16_t longueur;  // longueur
  char msg[MSG_SIZE];
} St_Message_t;

typedef struct {
    uint8_t length;          // Longueur du message (champs data)
    uint8_t dest;          // dest
    uint8_t type;            // Type : 0=ASCII, 1=Binaire
    uint8_t param; // bit0:dernier  bit1-2:reenvoi(00:non, 01:2 fois, 10:5 fois)   bit3:différé   bit4:pas d'ack  bit5:RX apres  bit6-7:classe
    uint8_t data[MSG_SIZE];        // Données du message
} out_message_t;

enum : uint8_t {
  UART_ROUTE_DEBUG = 2,
  UART_ROUTE_STM32 = 1,
  HTTP_ROUTE = 3,
  ESPNOW_ROUTE=4
};

enum : uint8_t {
  UART_ADDRESS_ESP = '0',
  UART_ADDRESS_STM32 = '1',
  UART_ADDRESS_DEBUG = '2'
};

typedef struct {
  uint8_t first;
  uint8_t last;
  uint8_t route;
} UartRouteEntry;

extern const UartRouteEntry uartRouteTable[];
extern const uint8_t uartRouteTableCount;

uint8_t envoi_data(St_Message_t mess_esp, uint8_t node);
float readBatteryVoltage();
uint8_t lectureHeure();
void requete_status(char* json_response, uint8_t socket, uint8_t type);
void recep_message1(St_Message_t* messa);  // recept_uart1
// ASCII format starts with destination; source is 0 when attached, otherwise My_Address. param is kept for API compatibility.
uint8_t envoie_mess_ASC(uint8_t param, const char* format, ...);
// Binary input is [destination, payload length, payload...]; longueur excludes a NUL byte.
uint8_t envoie_mess_bin(uint8_t* mess);
uint8_t envoie_mess_bin_source(uint8_t* mess, uint8_t emitter);
bool traitement_fichier_lora(St_Message_t* mess);
void demarrer_envoi_fichier_lora();
uint8_t annuler_reception_fichier_lora(uint8_t source);
uint8_t obtenir_infos_transfert_fichier_lora(uint8_t* source,
                                              uint32_t* taille_totale,
                                              uint32_t* taille_recue);
void traiter_reception_fichier_lora_event(const char *finalPath);
void maj_etat_chaudiere_delai(uint8_t delai);
void modif_timer_cycle(void);
void traitement_rx(St_Message_t& mess);
uint8_t conversion_node(uint8_t emetteur, uint8_t *node);
uint8_t requete_Get_appli(const char* var, float* valeur);
#ifdef __cplusplus
extern const char LOG_MONTHS[12][4];
bool write_log_SD(const char *format, ...)
    __attribute__((format(printf, 1, 2)));
bool write_capt_SD(uint8_t emetteur, const char *format, ...)
    __attribute__((format(printf, 2, 3)));
// Lit le prefixe numerique d'une chaine ASCII terminee par NUL.
bool Extract_numerique(const uint8_t* message, uint8_t& value);
bool Extract_numerique(const uint8_t* message, uint16_t& value);
uint8_t requete_Set_appli(String param, float valf);
#else
uint8_t requete_Set_appli(const char* param, float valf);
#endif
uint8_t requete_GetReg(int reg, float* valeur);
uint8_t capture_video_sd();
uint8_t capture_photo_sd();
uint8_t encodeFile();
uint8_t decodeFile();
bool sendFileToTelegram(const char *path, const char *message);
bool sendMsgToTelegram(const char *message);
void entretien_limite_nb_msg_telegram();
bool time32_vers_date_ascii(uint32_t time32, char *dateAscii, size_t taille);
bool date_ascii_vers_time32(const char *dateAscii, uint32_t *time32);
#ifdef SDCARD
void init_capt_from_sd(void);
void lecture_liste_detection(void);
#endif
// True si l'image camera est geree ici; ne pas lancer l'envoi Telegram generique.
bool associer_fichier_detection_telegram(const char *chemin);
uint8_t reponse_mess_ASC(const uint8_t* message_in,	const char* format, ...);

uint8_t  setup_camera();
void server_routes_camera();

// Capture AVI in background (no HTTP response). Implemented in app_httpd.cpp
uint8_t capture_avi_b();

// encode_lpc is a C++ function; only declare for C++ compilation
#ifdef __cplusplus
int encode_lpc(const lpc_settings_t &settings);
#endif
void  activation_writelog();
void setup_nvs_rtc();
uint8_t setup_appli();
void debut_appli();
void enreg_24h( uint8_t veille);
void printMemoryStatus();
void resetI2C();
void i2cRecovery();
void i2cBootRecovery();
uint16_t selec_graph(uint8_t code, uint16_t hum, uint16_t ha, uint16_t pir);
void detection_pir();
uint8_t envoi_valeur_instant(float Tint, float Humid, float HA, float vbatt);
void envoi_temp_hygro();
void writeLogG(uint8_t code, uint16_t c1, uint16_t c2, uint16_t c3);

void passage_deep_sleep(uint64_t temps, uint8_t index);
void envoi_ack(St_Message_t &msg);

extern float Vbatt_ESP;   // Tension batterie ESP
extern float Vbatt_Th;   // Tension batterie thermomètre
extern bool Vbatt_Th_I;  // indicateur de réception batt sonde
extern unsigned long last_remote_Text_time, last_remote_Tint_time, last_remote_heure_time;
extern struct tm timeinfo;
extern int BTN_PIN[];  // Pins des boutons
extern uint8_t mac_gw[6];

extern uint8_t num_err_queue[];

// ESP32-C6 : pins restant à 0 au reset et au boot : 2, 3, 4, 6, 7, 14
const int PIN_Chaudiere = 2;
const int PIN_Text = 36;  //  Text:Entrée analogique 32 à 36 et 39
#ifdef ESP32_v1
const int PIN_RXModbus = 16;  // s3:18  devkitv1:16 RO
const int PIN_TXModbus = 17;  // s3:17  devkitv1:17 DI
#endif
#ifdef ESP32_Fire2
const int PIN_RXModbus = 18;  // s3:18  devkitv1:16 RO
const int PIN_TXModbus = 17;  // s3:17  devkitv1:17 DI
#endif
#ifdef ESP32_uPesy
const int PIN_RXModbus = 16;  // s3:18  devkitv1:16 RO
const int PIN_TXModbus = 17;  // s3:17  devkitv1:17 DI
#endif

const int PIN_on = 19;  // allumage et extinction d'un système avec 2 boutons
const int PIN_off = 19;
// const int PIN_RE = 32;
// const int PIN_DE = 33;
const int PIN_RXSTM = 44;  // RX ESP32 depuis TX STM32
const int PIN_TXSTM = 43;  // TX ESP32 vers RX STM32
// #define sorties analogique : 25 ou 26 (avec Dacwrite)

// Modbus
#ifdef ESP32_v1
#define MAX485_RE_NEG 32  // S3:35  devkitv1:32
#define MAX485_DE 33      // s3:36  devkitv1:33
#endif
#ifdef ESP32_Fire2
#define MAX485_RE_NEG 35  // S3:35
#define MAX485_DE 36      // s3:36
#endif
#ifdef ESP32_uPesy
#define MAX485_RE_NEG 32  // S3:35  devkitv1:32
#define MAX485_DE 33      // s3:36  devkitv1:33
#endif

/* ESP32S3 : Serial0:Pin 42 et 43
 */

#define car_fin_trame 13

typedef enum {
  EVENT_NONE = 0,
  EVENT_INIT,
  EVENT_UART,
  EVENT_SENSOR,
  EVENT_ERREUR,
  EVENT_GPIO_ON,
  EVENT_GPIO_OFF,
  EVENT_ESP_RECV,
  EVENT_ESP_RECALAGE,
  EVENT_ECOUTE_WebSock,
  EVENT_GATEWAY_QUEUE,
  EVENT_REVEIL_PERIODIQUE,
  EVENT_WATCHDOG,
  EVENT_24H,
  EVENT_3min,
  EVENT_CYCLE,
  EVENT_PRISE_VIDEO,
  EVENT_PRISE_PHOTO,
  EVENT_ENVOI_FICHIER,
  EVENT_ENCODE_LPC,
  EVENT_DECODE_LPC,
  EVENT_UART1,
   EVENT_TEST_RESEAU,
   EVENT_NETWORK_INIT_DONE,
   EVENT_TIME_SYNC,
   EVENT_ENVOI_FICHIER_LORA,
   EVENT_RECEPTION_FICHIER
} systeme_eve_type_t;

// Structure d'un événement tache sequenceur
typedef struct {
  systeme_eve_type_t type;  // Type d'événement
  uint32_t data;            // Donnée associée (ex: valeur capteur, byte UART)
  char path[80];            // Chemin final pour EVENT_RECEPTION_FICHIER
} systeme_eve_t;

// Structure pour la queue de réception ESP-NOW (message + adresse source)
typedef struct {
  uint8_t src_addr[6];
  St_Message_t msg;
  int len;
  int8_t rssi;
} EspNowRecvMsg_t;

/* Codes erreur*/
#define Code_erreur_Tint 1
#define Code_erreur_Text 2
#define Code_erreur_Heure 3
#define Code_erreur_depass_tab_status 4
#define Code_erreur_queue_full 5
#define Code_erreur_Json 5
#define Code_erreur_queue 6
#define Code_erreur_google 7
#define Code_erreur_http_local 8
#define Code_erreur_wifi 9
#define Code_erreur_esp_now 10
#define Code_erreur_uart_timeout 11


#ifdef __cplusplus
constexpr int NB_Graphique = 6;  // Temp Ext, Temp int, Chaud, MoyText, MoyTint, Cout,
constexpr int NB_Val_Graph = 99;
#else
#define NB_Graphique 6
#define NB_Val_Graph 99
#endif

#define NB_VAL_TAB 12

#define MAX_DUMP 6900              // 600 + 1050 car par graphique
extern char buffer_dmp[MAX_DUMP];  // max 250 logs, 16 octets chacun

extern  uint8_t esp_now_actif;  // 0:esp_now inactif  1:actif

extern uint8_t protocole;
extern uint16_t nb_reset;
extern QueueHandle_t eventQueue;  // File d'attente des événements sequenceur
extern uint16_t erreur_queue;
extern TimerHandle_t debounceTimer;
extern  uint16_t prolong_veille;


extern float Tint, Text, Humid;

extern uint16_t date_ac;
extern uint32_t Tick_6s;
extern uint8_t cpt_securite;
extern uint8_t rtc_valid;  // 0:cold reset  1:reset apres deep sleep
extern  uint16_t   cpt_cycle_batt;                   // Compteur cycles pour mesure batterie
extern volatile uint8_t ackReceived;  // global pour indiquer que le peer a acké
extern volatile int ackChannel;       // canal où ça a marché
extern uint8_t num_sequentiel;  // pour Ack

extern volatile uint8_t init_time;
extern float heure;

extern unsigned long last_remote_Tint_time, last_remote_Text_time,
    last_remote_heure_time;
extern  uint16_t err_Tint, err_Text, err_Heure;

extern  float tempI_moy24h, tempE_moy24h, Hum_24h, HA_moy24h, PIR_24h;
extern  uint16_t cpt24_Tint, cpt24_Text, cpt24_Hum, cpt24_HA, cpt24_PIR;


extern  int16_t graphique[NB_Val_Graph][NB_Graphique];
extern uint16_t Seuil_batt_arret_ESP;  // millivolt
extern uint8_t type_reveil;  //0:pas de reveil 1: réveil par timer, 2: réveil par bouton_reveil 3:reveil par PIR 10:tj actif
extern uint8_t compteur_graph;

extern  uint8_t etat_now;

extern bool force_stay_awake;
extern unsigned long wake_up_time;  // Temps de réveil/dernière activité

extern uint8_t sdcard_ok, camera_ok;
extern uint8_t code_nb_images;

void writeLog(uint8_t code, uint8_t c1, uint8_t c2, uint8_t c3,
              const char* message);
void debounceCallback(TimerHandle_t xTimer);
uint16_t crc16_arc(const uint8_t* data, size_t length);
void log_erreur(uint8_t code, uint8_t valeur,
                uint8_t val2);  // Code:1:Tint, 2:Text, 3:TPac;
void init_10_secondes();
void setup_0();
void setup_nvs();
void setup_1();
void setup_2();
uint8_t requete_action_appli(const char* reg, uint16_t data);
void appli_event_on(systeme_eve_t evt);
void appli_event_off(systeme_eve_t evt);
#ifdef __cplusplus
uint8_t requete_GetReg_appli(int reg, float* valeur);
uint8_t requete_SetReg_appli(int param, float valeurf);
uint8_t requete_Get_String_appli(uint8_t type, String var, char* valeur);
uint8_t requete_Set_String_appli(int param, const char* texte);
uint8_t requete_SetReg(int param, float valeurf, uint8_t secu);
uint8_t lecture_Tint(float* mesure, float *hum );
uint8_t lecture_Text(float* mesure);
#else
uint8_t requete_Get_appli(const char* var, float* valeur);
uint8_t requete_Set_appli(const char* param, float valf);
uint8_t requete_GetReg_appli(int reg, float* valeur);
uint8_t requete_SetReg_appli(int param, float valeurf);
uint8_t requete_Get_String_appli(uint8_t type, const char* var, char* valeur);
uint8_t requete_Set_String_appli(int param, const char* texte);
#endif
void event_cycle();
void envoi_detection();


// Fonctions WiFi
uint8_t connectWiFiWithDiagnostic();
void diagnoseWiFiError();
void protectUARTDuringWiFi();

// Configuration DHT22
#define DHT22_TIMEOUT_MS 5000       // Timeout de lecture DHT22 en millisecondes
#define DHT22_MIN_INTERVAL_MS 2000  // Intervalle minimum entre lectures DHT22

#endif