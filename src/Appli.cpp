

/*
16/11/2026:ajout surveillance capteur camera et site web
18/11/2026:boot rapide, décalage init reseau, tables codes camera, Aj décalage framesize,
TODO :


PIN ESP32 : Ecriture à l'endroit ESP32 S3 CAM (de haut en bas)
gauche : reset, TX(43), Rx(44), 19(usb), 20(usb), 0, GND, 3V3
droite 41, 40(sd), 39(sd), 38(sd), 47, 14, gnd, 5V
Nov 2026 :
Ram : 29.2% (used 95700 bytes from 327680 bytes)
Flash Node: [========  ]  84.3% (used 1712295 bytes from 2031616 bytes)
Flash Gateway:

Messages : 
WLDx : Liste des détections

*/
#include <Arduino.h>
#include <ctype.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>
#include <math.h>

#include "variables.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Preferences.h>  // pour nvs eeprom
#include <ArduinoJson.h>
#include <ESPAsyncWebServer.h>
#include <HTTPClient.h>
#include <DHT.h>
#ifndef END_NODE
  #include "surveillance.h"
  #include "page_gateway.h"
#endif

extern AsyncWebServer server;

#define NB_DETECT_PIR 30

#ifdef SDCARD
  #include "SDMMC.h"
#endif
#include "camera.h"


// Seeed Studio XIAO ESP32S3 Sense
// Waveshare ESP32-S3-CAM
// OV3660 : 2048×1536 (3 MP) 1/5" DVP 68° 8/10-bit Raw RGB data
// JPEG compression, YUV/YCbCr422, RGB565
// OV2660

extern WiFiClient client;
extern Preferences preferences_nvs;  // Déclaration externe

/* Topologie des Nodes :
  B:Gateway ESP32
  A:Gateway STM32
  C-H : Camera ESP32+STM32
  I-Y : Noeuds STM32 isolés
  a-h : Noeuds ESP32 isolés (a-c:par http  d-h:par esp-now)
  w-z : destinations locales
*/ 
#ifdef END_NODE  // table de routage
  #ifdef ESP32_ATTACHED_TO_STM32   
    const UartRouteEntry uartRouteTable[] = {
      { UART_ADDRESS_STM32, UART_ADDRESS_STM32, UART_ROUTE_STM32 },
      { UART_ADDRESS_DEBUG, UART_ADDRESS_DEBUG, UART_ROUTE_DEBUG },
      { 'A', 'Z', UART_ROUTE_STM32 },
      { 'a', 'z', UART_ROUTE_STM32 },
      { '3', '3', HTTP_ROUTE},
      { '4', '4', ESPNOW_ROUTE}
    };
  #else  // End Node ESP32 independant - comm par esp-now : d->h
    const UartRouteEntry uartRouteTable[] = {  // Uart1-Debug : 1, Z   ESP:0,D,  Uart2-stm:A-z
      { 'A', 'Y', ESPNOW_ROUTE },
      { '2', '2', UART_ROUTE_STM32 },
      { '1', '1', UART_ROUTE_DEBUG },
      { 'Z', 'Z', UART_ROUTE_DEBUG },
      { '3', '3', HTTP_ROUTE},
      { '4', '4', ESPNOW_ROUTE}
    };
  #endif
#else  // Gateway
  const UartRouteEntry uartRouteTable[] = {  // ESP:0,B   Serial-UartUSB-Debug : 1, x    Serial1-Uart0-stm:A-v
    { '1', '1', UART_ROUTE_STM32 },
    { '2', '2', UART_ROUTE_DEBUG },
    { 'x', 'x', UART_ROUTE_DEBUG },
    { 'A', 'Y', UART_ROUTE_STM32 },
    { 'y', 'z', UART_ROUTE_STM32 },
    { 'w', 'w', HTTP_ROUTE},
    { '3', '3', HTTP_ROUTE},
    { '4', '4', ESPNOW_ROUTE},
    { 'a', 'c', HTTP_ROUTE},
    { 'd', 'h', ESPNOW_ROUTE}
  };
#endif

const uint8_t uartRouteTableCount =
    sizeof(uartRouteTable) / sizeof(uartRouteTable[0]);
extern uint8_t My_statut; // 0:inconnu 1:veille 2:balise 3:tj actif
extern uint16_t nb_err_reseau;
extern  uint16_t TextV, TintV, HumV, HAV;  // pour stockage dans la partition log_flashG
extern volatile uint8_t ackExpectedSequence;
extern TimerHandle_t gatewayQueueTimer;

RTC_NOINIT_ATTR uint8_t etat_ESP_stop;  // 0:normal 1:arrêté pour batterie faible (deepsleep longue duree)
RTC_NOINIT_ATTR uint8_t cpt24h_batt;
RTC_NOINIT_ATTR float PIR_24h=0;
RTC_NOINIT_ATTR uint16_t cpt24_PIR=0, PIRV=0;
RTC_NOINIT_ATTR uint32_t envoi_6s_prec=0, Mesure_6s_prec;
RTC_NOINIT_ATTR uint32_t Tick_6s;
RTC_NOINIT_ATTR float TintPrec=20;

RTC_NOINIT_ATTR uint8_t  WIFI_CHANNEL;
RTC_NOINIT_ATTR uint16_t Seuil_batt_sonde;  // millivolt
RTC_NOINIT_ATTR uint8_t Nb_jours_Batt_log;
RTC_NOINIT_ATTR uint8_t freq_envoi, cpt_mesure, cpt_nb_val;
RTC_NOINIT_ATTR uint16_t valTemp[NB_VAL_TAB], valHum[NB_VAL_TAB];
RTC_NOINIT_ATTR uint32_t valTick[NB_VAL_TAB];

RTC_NOINIT_ATTR uint8_t compteur_graph;
RTC_NOINIT_ATTR uint16_t compteur_24h;

struct liste_detection_s
{
	uint32_t time32;
	uint8_t source;
	uint8_t nb_detect;
	uint8_t code_fic;
};

uint8_t index_detection=0;
liste_detection_s liste_detection[NB_DETECT_PIR];

#if defined(SDCARD) && !defined(END_NODE)
static constexpr uint8_t SURVEILLANCE_MAX_SHAPES = 15;
static constexpr uint8_t SURVEILLANCE_HISTOGRAM_BINS = 12;

struct surveillance_capteur_s
{
  uint8_t adresse;
  float x;
  float y;
};

struct surveillance_forme_s
{
  uint8_t type;
  float x1;
  float y1;
  float x2;
  float y2;
  float rayon;
  float largeur;
  float hauteur;
};

enum : uint8_t
{
  SURVEILLANCE_LINE,
  SURVEILLANCE_CIRCLE,
  SURVEILLANCE_RECT
};

static float surveillance_largeur = 1000.0f;
static float surveillance_hauteur = 700.0f;
static surveillance_capteur_s surveillance_capteurs[NB_NODES] = {};
static surveillance_forme_s surveillance_formes[SURVEILLANCE_MAX_SHAPES] = {};
static uint8_t surveillance_nb_capteurs = 0;
static uint8_t surveillance_nb_formes = 0;
static bool surveillance_carte_chargee = false;

static bool surveillance_nombre_json(JsonVariantConst valeur, float &resultat)
{
  if (valeur.isNull() || valeur.is<bool>() || valeur.is<const char *>() ||
      valeur.is<JsonArrayConst>() || valeur.is<JsonObjectConst>())
    return false;

  resultat = valeur.as<float>();
  return isfinite(resultat);
}

static bool charger_carte_capteurs(void)
{
  const char *chemin = "/carte_capteurs";
  if (!SD_MMC.exists(chemin))
  {
    if (log_detail >= 1)
      Serial.printf("[SURVEILLANCE] Fichier %s absent\n\r", chemin);
    return false;
  }

  File fichier = SD_MMC.open(chemin, FILE_READ);
  if (!fichier)
  {
    Serial.printf("[SURVEILLANCE] Erreur ouverture de %s\n\r", chemin);
    return false;
  }

  DynamicJsonDocument document(4096);
  const DeserializationError erreur = deserializeJson(document, fichier);
  fichier.close();
  if (erreur)
  {
    Serial.printf("[SURVEILLANCE] JSON invalide: %s\n\r", erreur.c_str());
    return false;
  }

  float largeur;
  float hauteur;
  if (!surveillance_nombre_json(document["width"], largeur) ||
      !surveillance_nombre_json(document["height"], hauteur) ||
      largeur <= 0.0f || hauteur <= 0.0f ||
      !document["sensors"].is<JsonArrayConst>() ||
      !document["shapes"].is<JsonArrayConst>())
  {
    Serial.printf("[SURVEILLANCE] Structure invalide dans %s\n\r", chemin);
    return false;
  }

  JsonArrayConst capteurs = document["sensors"].as<JsonArrayConst>();
  JsonArrayConst formes = document["shapes"].as<JsonArrayConst>();
  if (capteurs.size() > NB_NODES || formes.size() > SURVEILLANCE_MAX_SHAPES)
  {
    Serial.println("[SURVEILLANCE] Trop de capteurs ou de formes");
    return false;
  }

  surveillance_capteur_s nouveaux_capteurs[NB_NODES] = {};
  surveillance_forme_s nouvelles_formes[SURVEILLANCE_MAX_SHAPES] = {};
  uint8_t nombre_capteurs = 0;
  uint8_t nombre_formes = 0;

  for (JsonVariantConst valeur_capteur : capteurs)
  {
    if (!valeur_capteur.is<JsonObjectConst>())
    {
      Serial.println("[SURVEILLANCE] Entree capteur invalide");
      return false;
    }

    JsonObjectConst capteur = valeur_capteur.as<JsonObjectConst>();
    const char *adresse = capteur["address"] | "";
    surveillance_capteur_s &nouveau = nouveaux_capteurs[nombre_capteurs];
    if (strlen(adresse) != 1 ||
        !surveillance_nombre_json(capteur["x"], nouveau.x) ||
        !surveillance_nombre_json(capteur["y"], nouveau.y) ||
        nouveau.x < 0.0f || nouveau.x > largeur ||
        nouveau.y < 0.0f || nouveau.y > hauteur)
    {
      Serial.println("[SURVEILLANCE] Coordonnees ou adresse capteur invalides");
      return false;
    }

    nouveau.adresse = static_cast<uint8_t>(adresse[0]);
    for (uint8_t i = 0; i < nombre_capteurs; ++i)
    {
      if (nouveaux_capteurs[i].adresse == nouveau.adresse)
      {
        Serial.println("[SURVEILLANCE] Adresse capteur dupliquee");
        return false;
      }
    }
    ++nombre_capteurs;
  }

  for (JsonVariantConst valeur_forme : formes)
  {
    if (!valeur_forme.is<JsonObjectConst>())
    {
      Serial.println("[SURVEILLANCE] Entree forme invalide");
      return false;
    }

    JsonObjectConst forme = valeur_forme.as<JsonObjectConst>();
    const char *type = forme["type"] | "";
    surveillance_forme_s &nouvelle = nouvelles_formes[nombre_formes];

    if (strcmp(type, "line") == 0)
    {
      nouvelle.type = SURVEILLANCE_LINE;
      if (!surveillance_nombre_json(forme["x1"], nouvelle.x1) ||
          !surveillance_nombre_json(forme["y1"], nouvelle.y1) ||
          !surveillance_nombre_json(forme["x2"], nouvelle.x2) ||
          !surveillance_nombre_json(forme["y2"], nouvelle.y2) ||
          nouvelle.x1 < 0.0f || nouvelle.x1 > largeur ||
          nouvelle.x2 < 0.0f || nouvelle.x2 > largeur ||
          nouvelle.y1 < 0.0f || nouvelle.y1 > hauteur ||
          nouvelle.y2 < 0.0f || nouvelle.y2 > hauteur)
      {
        Serial.println("[SURVEILLANCE] Ligne invalide");
        return false;
      }
    }
    else if (strcmp(type, "circle") == 0)
    {
      nouvelle.type = SURVEILLANCE_CIRCLE;
      if (!surveillance_nombre_json(forme["x"], nouvelle.x1) ||
          !surveillance_nombre_json(forme["y"], nouvelle.y1) ||
          !surveillance_nombre_json(forme["r"], nouvelle.rayon) ||
          nouvelle.x1 < 0.0f || nouvelle.x1 > largeur ||
          nouvelle.y1 < 0.0f || nouvelle.y1 > hauteur ||
          nouvelle.rayon <= 0.0f)
      {
        Serial.println("[SURVEILLANCE] Cercle invalide");
        return false;
      }
    }
    else if (strcmp(type, "rect") == 0)
    {
      nouvelle.type = SURVEILLANCE_RECT;
      if (!surveillance_nombre_json(forme["x"], nouvelle.x1) ||
          !surveillance_nombre_json(forme["y"], nouvelle.y1) ||
          !surveillance_nombre_json(forme["w"], nouvelle.largeur) ||
          !surveillance_nombre_json(forme["h"], nouvelle.hauteur) ||
          nouvelle.x1 < 0.0f || nouvelle.x1 + nouvelle.largeur > largeur ||
          nouvelle.y1 < 0.0f || nouvelle.y1 + nouvelle.hauteur > hauteur ||
          nouvelle.largeur <= 0.0f || nouvelle.hauteur <= 0.0f)
      {
        Serial.println("[SURVEILLANCE] Rectangle invalide");
        return false;
      }
    }
    else
    {
      Serial.println("[SURVEILLANCE] Type de forme inconnu");
      return false;
    }
    ++nombre_formes;
  }

  surveillance_largeur = largeur;
  surveillance_hauteur = hauteur;
  memset(surveillance_capteurs, 0, sizeof(surveillance_capteurs));
  memset(surveillance_formes, 0, sizeof(surveillance_formes));
  memcpy(surveillance_capteurs, nouveaux_capteurs,
         nombre_capteurs * sizeof(surveillance_capteur_s));
  memcpy(surveillance_formes, nouvelles_formes,
         nombre_formes * sizeof(surveillance_forme_s));
  surveillance_nb_capteurs = nombre_capteurs;
  surveillance_nb_formes = nombre_formes;
  surveillance_carte_chargee = true;
  if (log_detail >= 1)
    Serial.printf("[SURVEILLANCE] Carte chargee: %u capteur(s), %u forme(s)\n\r",
                  static_cast<unsigned>(surveillance_nb_capteurs),
                  static_cast<unsigned>(surveillance_nb_formes));
  return true;
}
#endif

#ifdef SDCARD
void lecture_liste_detection(void)
{
  memset(liste_detection, 0, sizeof(liste_detection));
  index_detection = 0;

  const char *chemin = "/detection/detections_pir";
  if (!SD_MMC.exists(chemin))
  {
    if (log_detail >= 2)
      Serial.println("[DETECTION] Aucun historique sur la carte SD");
    return;
  }

  File fichier = SD_MMC.open(chemin, FILE_READ);
  if (!fichier)
  {
    Serial.println("[DETECTION] Erreur ouverture du fichier d'historique");
    return;
  }

  const size_t taille_enregistrement = sizeof(liste_detection_s);
  const size_t taille_fichier = fichier.size();
  const size_t taille_complete =
      taille_fichier - (taille_fichier % taille_enregistrement);
  const size_t nombre_enregistrements = taille_complete / taille_enregistrement;
  const size_t a_charger =
      nombre_enregistrements < NB_DETECT_PIR
          ? nombre_enregistrements
          : NB_DETECT_PIR;
  const size_t debut = (nombre_enregistrements - a_charger) *
                       taille_enregistrement;

  if ((a_charger > 0) && !fichier.seek(static_cast<uint32_t>(debut)))
  {
    fichier.close();
    Serial.println("[DETECTION] Erreur de positionnement dans l'historique");
    return;
  }

  if (taille_fichier != taille_complete && log_detail >= 1)
    Serial.println("[DETECTION] Enregistrement incomplet final ignore");

  size_t chargees = 0;
  for (size_t i = 0; i < a_charger; ++i)
  {
    liste_detection_s detection = {};
    if (fichier.read(reinterpret_cast<uint8_t *>(&detection),
                     taille_enregistrement) != taille_enregistrement)
    {
      Serial.println("[DETECTION] Erreur de lecture de l'historique");
      break;
    }

    liste_detection[a_charger - 1 - i] = detection;
    ++chargees;
  }
  fichier.close();

  if ((chargees > 0) && (chargees < a_charger))
    memmove(liste_detection, liste_detection + a_charger - chargees,
            chargees * sizeof(liste_detection_s));
  index_detection = static_cast<uint8_t>(chargees);

  if (log_detail >= 1)
    Serial.printf("[DETECTION] %u detection(s) chargee(s)\n\r",
                  static_cast<unsigned>(index_detection));
}
#endif

constexpr uint8_t  PIR_NB_TS  = 32;     // taille max de l'historique
static RTC_NOINIT_ATTR uint32_t pir_ts[PIR_NB_TS];  // horodatages (s, horloge RTC)
static RTC_NOINIT_ATTR uint8_t  pir_head;           // prochaine case d'écriture


RTC_NOINIT_ATTR uint8_t Capt_tps_max;
RTC_NOINIT_ATTR uint8_t Capt_seuil_temp;
RTC_NOINIT_ATTR uint8_t Capt_nb_val_max;
RTC_NOINIT_ATTR uint16_t Capt_tps_total_max;
RTC_NOINIT_ATTR uint8_t delai_detection;

// variables Detection PIR
RTC_NOINIT_ATTR uint16_t cpt_detection_PIR_fenetre=0;


RTC_NOINIT_ATTR uint8_t pause_detection;
RTC_NOINIT_ATTR unsigned long last_detection_time=0;

RTC_NOINIT_ATTR uint8_t Lim10m, Lim1h, Lim24h;


constexpr uint8_t NB_ATTENTES_IMAGE_TELEGRAM = 20;
constexpr uint32_t TIMEOUT_IMAGE_TELEGRAM_MS = 180000;  // en ms. Timeout pour envoyer le msg de detection
// si on ne reçoit pas le fichier image
constexpr uint32_t CONTROLE_TRANSFERT_TELEGRAM_MS = 30000;
constexpr size_t TAILLE_CHEMIN_IMAGE_TELEGRAM = 80;

struct attente_image_telegram_s
{
  bool active;
  bool fichier_recu;
  uint8_t emetteur;
  uint8_t nb_detect;
  uint8_t code_fic;
  uint8_t code_envoye;
  bool timeout_actif;
  uint32_t debut_timeout;
  uint32_t dernier_controle;
  char dateAscii[14];
  char chemin[TAILLE_CHEMIN_IMAGE_TELEGRAM];
};

static attente_image_telegram_s attentes_image_telegram[NB_ATTENTES_IMAGE_TELEGRAM];
static TaskHandle_t handle_tache_attente_image_telegram;
static bool demarrage_tache_image_telegram;
static portMUX_TYPE attente_image_telegram_mux = portMUX_INITIALIZER_UNLOCKED;

uint8_t code_nb_images=0;
uint8_t photo_video_en_cours=0;
uint8_t battery_level=0;

// fonctions internes
uint8_t eval_action_batt_frequence();
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len);

//#if defined(ARDUINO_ARCH_ESP32) && defined(WIFI_TX_INFO_T)
void OnDataSent(const wifi_tx_info_t* info, esp_now_send_status_t status);
/*#else
void OnDataSent(const uint8_t* mac_addr, esp_now_send_status_t status);
#endif*/

uint8_t parseMacString(const char* str, uint8_t mac[6]);
float absoluteHumidity(float temperature, float relativeHumidity);
uint8_t enreg_valeur();

// fonctions externes
uint8_t nbIm_to_code (uint8_t nb_images);
uint8_t limite_nb_msg_telegram(uint8_t emetteur);


#ifdef Temp_int_DS18B20
  OneWireNg_CurrentPlatform ow(PIN_DS18B20, false);
  OneWireNg_DS18B20 sensor(&ow);

  // Capteur temperature Dallas DS18B20  Temperature intérieure
  typedef uint8_t DeviceAddress[8];
  const int PIN_Tint = 13;      // Tint:Entrée onewire GPIO DS18B20
  //OneWire oneWire(PIN_Tint);
  //DallasTemperature ds(&oneWire);
  int nb_capteurs_temp = 1;  //DS18B20
  DeviceAddress Thermometer[5];
  DeviceAddress adds;
#endif

#ifdef Temp_int_HDC1080
  ClosedCube_HDC1080 hdc1080;
#endif

// Temperature intérieure
float Tint, Text, Humid;

uint16_t err_Tint, err_Text, err_Heure;  // compteurs d'erreurs


// Entrée analogique pour mesurer la température exterieure
uint16_t Text1, Text2, Text1Val, Text2Val;  // valeurs pour calibration (T*10)

#define resolutionADC 4095
#define TBETA 3950  // Coefficient Beta de la thermistance
uint16_t TBeta;
#define R0E 10000  // Résistance à 25° pour une NTC10K
uint16_t Therm0;

uint16_t S_analo_max;  // voltage pour 20°C
float Teau = 18;
float TRef = 18;

#define TPACMIN 10
#define TPACMAX 30
uint8_t TPacMin, TPacMax;

// Régulation
#define MODE 1  // 1:STM32 PID  2:ESP PID
uint8_t Mode;

int readLastLogsG(int nombre);

#ifdef Temp_int_DS18B20
  void printAddress(DeviceAddress deviceAddress) {
    for (uint8_t i = 0; i < 8; i++) {
      Serial.print("0x");
      if (deviceAddress[i] < 0x10) Serial.print("0");
      Serial.print(deviceAddress[i], HEX);
      if (i < 7) Serial.print(", ");
    }
    Serial.println("");
  }
#endif

void init_10_secondes()
{
}

//setup au debut
void setup_0()
{

   BTN_PIN[0] = PIN_REVEIL;
   //BTN_PIN[1] = PIN_REVEIL2;  // Detecteur PIR

  /*if (NB_Graphique==6)
  {
    graphique[0][0] = 180;  //Tint - vert
    graphique[1][0] = 185;
    graphique[2][0] = 190;

    graphique[0][1] = 110;  // Text - bleu
    graphique[1][1] = 80;
    graphique[2][1] = 103;
    graphique[3][1] = 95;

    graphique[0][2] = 150;  // Chaud
    graphique[1][2] = 150;
    graphique[2][2] = 200;
    graphique[3][2] = 200;

    graphique[0][3] = 185;  // Tint moy
    graphique[1][3] = 183;
    graphique[2][3] = 183;
    graphique[3][3] = 195;

    graphique[0][4] = 35;   // Text moy
    graphique[1][4] = 38;
    graphique[2][4] = 42;
    graphique[3][4] = 32;

    graphique[0][5] = 50;  // cout
    graphique[1][5] = 55;
    graphique[2][5] = 48;
    graphique[3][5] = 52;
  }*/
}


// setup apres la lecture nvs, avant démarrage reseau
void setup_1()
{
  // initialisation capteur de température intérieur
    Tint = 15;
    #ifdef Temp_int_DHT22
      dht[0].begin();
    #endif

    #ifdef Temp_int_HDC1080

      #ifdef ESP32_v1
        Wire.begin(21, 22); // Forçage des pins SDA=21, SCL=22 pour ESP32 DevKit V1
      #endif
      #ifdef ESP32_Fire2
        Wire.begin(19, 20); // Forçage des pins SDA=20, SCL=21 pour ESP32 Firebeetle 2
      #endif
      #ifdef ESP32_uPesy
        Wire.begin(21, 22); // Forçage des pins SDA=21, SCL=22 pour ESP32 uPesy
      #endif

      hdc1080.begin(0x40);
      /*if (i2cDevicePresent(0x40)) {
        Serial.println("HDC1080 détecté");
        hdc1080.begin(0x40);
      } else {
        Serial.println("HDC1080 ABSENT");
      }*/
    #endif


    #ifdef Temp_int_DS18B20
      ds.begin();  // Startup librairie DS18B20
      nb_capteurs_temp = ds.getDeviceCount();
      Serial.print("Nb Capteurs DS18B20:");
      Serial.println(nb_capteurs_temp);
      if (nb_capteurs_temp > 1) nb_capteurs_temp = 1;
      int j;
      for (j = 0; j < nb_capteurs_temp; j++) {
        Serial.print(" Capteur :");
        ds.getAddress(Thermometer[j], j);
        printAddress(Thermometer[j]);
      }
    #endif

    // lecture initiale temperature interieure
    /*uint8_t Tint_err = lecture_Tint(&Tint);
    if ((Tint < 1) || (Tint > 45)) {
      Tint = 20.0;
      Tint_err = 7;
    }
    if (Tint_err) log_erreur(Code_erreur_Tint, Tint_err, 1);
    else
      Serial.printf("Temp int:%.2f\n\r", Tint);  */
}

// apres demarrage reseau
void setup_2()
{

  #if defined(END_NODE) && !defined(ESP32_ATTACHED_TO_STM32)

    // creation du node gateway
    Node[0].Add_node = Add_ESP32_Gateway;
    Node[0].Nstatut = 3;  // tout le temps actif
    Node[0].actif = 2;
    if (mac_gw[0] || mac_gw[1] || mac_gw[2] ||
        mac_gw[3] || mac_gw[4] || mac_gw[5])
    {
      memcpy(Node[0].mac_node, mac_gw, sizeof(Node[0].mac_node));
    }
    if (log_detail >= 2)
    {
        Serial.printf("[ESP-NOW] Node B initialise, MAC %02X:%02X:%02X:%02X:%02X:%02X\n\r",
               mac_gw[0], mac_gw[1], mac_gw[2], mac_gw[3], mac_gw[4], mac_gw[5]);
    }
  #endif

  // lecture des données sauvegardées dans la partition log_flashG
  #ifdef PARTITION_G
  readLastLogsG(99);
  #endif

  #ifndef ESP_VEILLE  // Toujours actif

    // Configuration WiFi en mode Station pour ESP-NOW

    if ((mode_reseau==13) )
      WiFi.mode(WIFI_STA);

    // 🔍 DIAGNOSTIC: Forcer le canal WiFi
    uint8_t current_channel;
    wifi_second_chan_t second;
    esp_wifi_get_channel(&current_channel, &second);
    if (log_detail>=2) Serial.printf("Canal WiFi AVANT config ESP-NOW: %d\n\r", current_channel);

    // Forcer le canal si nécessaire (doit correspondre au routeur)
    // esp_wifi_set_promiscuous(true);
    // esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    // esp_wifi_set_promiscuous(false);

    //if ((mode_reseau==13) )
    //else
    //  Serial.println(WiFi.softAPmacAddress());
    if (log_detail>=2)
    {
      Serial.println(WiFi.macAddress());

      // Stockage de l'adresse MAC dans le tableau mac_gw[6]
      Serial.printf("   MAC dest : %02X:%02X:%02X:%02X:%02X:%02X\n\r",
              mac_gw[0], mac_gw[1], mac_gw[2],
              mac_gw[3], mac_gw[4], mac_gw[5]);


      Serial.printf("   Canal WiFi: %d\n\r", current_channel);
      Serial.println("   En attente de messages...");
      Serial.println("======================================\n\r");

      delay(2000); // 2 secondes de pause pour lire
    }
  #endif
}



void appli_event_on(systeme_eve_t evt)
{
  if (evt.data ==0)  // BTN0
  {
    #ifdef CAMERA
      // Action à effectuer lorsque BTN0 est activé
      if (photo_video_en_cours==0)
      {
        code_nb_images = eval_action_batt_frequence();
        if (log_detail>=3) Serial.printf("BTN0:code_nb_images: %i  battery_level: %i  cpt_detection_PIR_fenetre: %i\n\r", code_nb_images, battery_level, cpt_detection_PIR_fenetre);

        if ((code_nb_images>=1) && (code_nb_images<10))
        {
          if (code_nb_images==1)
            systeme_eve_t evt = { EVENT_PRISE_PHOTO, 0 };
          else
            systeme_eve_t evt = { EVENT_PRISE_VIDEO, 0 };

          photo_video_en_cours=3;
          BaseType_t xres = xQueueSend(eventQueue, &evt, (TickType_t)(10 / portTICK_PERIOD_MS));
          if (xres != pdTRUE)
          {
            if (erreur_queue<5) num_err_queue[erreur_queue]=8;
            erreur_queue++;
          }

        }
      }
    #else  // pas de camera => envoi simple d'un message de detection : WDEPMCxxxx
        const time_t timestamp = time(nullptr);
        uint8_t messag[] = "BxWDEP00xxxx";
        messag[5] = 1;  // nb de détection : 1
        messag[1] = 10;
        const uint32_t time32 = static_cast<uint32_t>(timestamp);
        memcpy(&messag[8], &time32, sizeof(time32));
        envoie_mess_bin(messag);

    #endif
  }
}

void appli_event_off(systeme_eve_t evt)
{
  // Detecteur PIR activé
  if (evt.data == 1)
  {
    detection_pir();
  }

}

#if defined(SDCARD) && !defined(END_NODE)
static const char *nom_capteur_surveillance(uint8_t adresse)
{
  for (uint8_t i = 0; i < NB_NODES; ++i)
  {
    if ((Node[i].Add_node == adresse) && (Node[i].nom_capt[0] != '\0'))
      return reinterpret_cast<const char *>(Node[i].nom_capt);
  }
  return "";
}

struct surveillance_statistiques_s
{
  uint32_t periode_a;
  uint32_t periode_b;
  uint32_t age_derniere_detection;
  uint32_t histogramme[SURVEILLANCE_HISTOGRAM_BINS];
};

static bool periode_surveillance_valide(int valeur, bool periodeA)
{
  if (periodeA)
  {
    return (valeur == 3) || (valeur == 6) || (valeur == 12) ||
           (valeur == 24) || (valeur == 48) || (valeur == 96) ||
           (valeur == 336);
  }
  return (valeur == 5) || (valeur == 15) || (valeur == 30) ||
         (valeur == 60) ||
         (valeur == 120) || (valeur == 240);
}

static void envoyer_donnees_surveillance(AsyncWebServerRequest *request)
{
  if (!surveillance_carte_chargee)
  {
    request->send(503, "application/json",
                  "{\"error\":\"Carte /carte_capteurs absente ou invalide\"}");
    return;
  }

  const int periodeA = request->hasParam("a")
                           ? request->getParam("a")->value().toInt()
                           : 24;
  const int periodeB = request->hasParam("b")
                           ? request->getParam("b")->value().toInt()
                           : 60;
  if (!periode_surveillance_valide(periodeA, true) ||
      !periode_surveillance_valide(periodeB, false))
  {
    request->send(400, "application/json",
                  "{\"error\":\"Periode A ou B invalide\"}");
    return;
  }

  const time_t maintenant = time(nullptr);
  if (maintenant <= 0)
  {
    request->send(503, "application/json",
                  "{\"error\":\"Horloge systeme non initialisee\"}");
    return;
  }

  surveillance_statistiques_s statistiques[NB_NODES] = {};
  for (uint8_t i = 0; i < surveillance_nb_capteurs; ++i)
    statistiques[i].age_derniere_detection = UINT32_MAX;

  const uint64_t secondesA = static_cast<uint64_t>(periodeA) * 60 * 60;
  const uint64_t secondesB = static_cast<uint64_t>(periodeB) * 60;
  const uint64_t fenetreHistorique =
      secondesA > (4 * secondesB) ? secondesA : (4 * secondesB);

  const char *chemin = "/detection/detections_pir";
  if (SD_MMC.exists(chemin))
  {
    File fichier = SD_MMC.open(chemin, FILE_READ);
    if (!fichier)
    {
      request->send(500, "application/json",
                    "{\"error\":\"Lecture du journal de detections impossible\"}");
      return;
    }

    const size_t tailleEnregistrement = sizeof(liste_detection_s);
    const size_t tailleFichier = fichier.size();
    const size_t tailleComplete =
        tailleFichier - (tailleFichier % tailleEnregistrement);
    bool erreurLecture = false;

    for (size_t offset = 0; offset < tailleComplete;
         offset += tailleEnregistrement)
    {
      liste_detection_s detection = {};
      if (fichier.read(reinterpret_cast<uint8_t *>(&detection),
                       tailleEnregistrement) != tailleEnregistrement)
      {
        erreurLecture = true;
        break;
      }

      const uint64_t timestamp = detection.time32;
      if ((timestamp > static_cast<uint64_t>(maintenant)) ||
          ((static_cast<uint64_t>(maintenant) - timestamp) >=
           fenetreHistorique))
        continue;

      uint8_t indexCapteur = surveillance_nb_capteurs;
      for (uint8_t i = 0; i < surveillance_nb_capteurs; ++i)
      {
        if (surveillance_capteurs[i].adresse == detection.source)
        {
          indexCapteur = i;
          break;
        }
      }
      if (indexCapteur >= surveillance_nb_capteurs)
        continue;

      const uint64_t age =
          static_cast<uint64_t>(maintenant) - timestamp;
      if (age < statistiques[indexCapteur].age_derniere_detection)
        statistiques[indexCapteur].age_derniere_detection =
            static_cast<uint32_t>(age);
      const uint32_t nombreDetections = detection.nb_detect;
      if (age < secondesA)
      {
        statistiques[indexCapteur].periode_a += nombreDetections;
        const uint8_t intervalle =
            static_cast<uint8_t>((age * SURVEILLANCE_HISTOGRAM_BINS) /
                                 secondesA);
        const uint8_t indexHistogramme =
            SURVEILLANCE_HISTOGRAM_BINS - 1 - intervalle;
        statistiques[indexCapteur].histogramme[indexHistogramme] +=
            nombreDetections;
      }
      if (age < secondesB)
        statistiques[indexCapteur].periode_b += nombreDetections;
    }
    fichier.close();
    if (erreurLecture)
    {
      request->send(500, "application/json",
                    "{\"error\":\"Erreur pendant la lecture du journal\"}");
      return;
    }
  }

  DynamicJsonDocument document(6144);
  JsonObject racine = document.to<JsonObject>();
  racine["width"] = surveillance_largeur;
  racine["height"] = surveillance_hauteur;
  racine["periodA"] = periodeA;
  racine["periodB"] = periodeB;

  JsonArray formes = racine.createNestedArray("shapes");
  for (uint8_t i = 0; i < surveillance_nb_formes; ++i)
  {
    const surveillance_forme_s &forme = surveillance_formes[i];
    JsonObject element = formes.createNestedObject();
    if (forme.type == SURVEILLANCE_LINE)
    {
      element["type"] = "line";
      element["x1"] = forme.x1;
      element["y1"] = forme.y1;
      element["x2"] = forme.x2;
      element["y2"] = forme.y2;
    }
    else if (forme.type == SURVEILLANCE_CIRCLE)
    {
      element["type"] = "circle";
      element["x"] = forme.x1;
      element["y"] = forme.y1;
      element["r"] = forme.rayon;
    }
    else
    {
      element["type"] = "rect";
      element["x"] = forme.x1;
      element["y"] = forme.y1;
      element["w"] = forme.largeur;
      element["h"] = forme.hauteur;
    }
  }

  JsonArray capteurs = racine.createNestedArray("sensors");
  for (uint8_t i = 0; i < surveillance_nb_capteurs; ++i)
  {
    const surveillance_capteur_s &capteur = surveillance_capteurs[i];
    JsonObject element = capteurs.createNestedObject();
    char adresse[2] = {static_cast<char>(capteur.adresse), '\0'};
    element["address"] = adresse;
    element["name"] = nom_capteur_surveillance(capteur.adresse);
    element["x"] = capteur.x;
    element["y"] = capteur.y;
    element["countA"] = statistiques[i].periode_a;
    element["countB"] = statistiques[i].periode_b;
    if (statistiques[i].age_derniere_detection == UINT32_MAX)
      element["lastDetectionAgeSeconds"] = nullptr;
    else
      element["lastDetectionAgeSeconds"] =
          statistiques[i].age_derniere_detection;

    JsonArray histogramme = element.createNestedArray("histogram");
    for (uint8_t j = 0; j < SURVEILLANCE_HISTOGRAM_BINS; ++j)
      histogramme.add(statistiques[i].histogramme[j]);
  }

  if (document.overflowed())
  {
    request->send(500, "application/json",
                  "{\"error\":\"Reponse de surveillance trop volumineuse\"}");
    return;
  }

  String reponse;
  reponse.reserve(measureJson(document));
  serializeJson(document, reponse);
  request->send(200, "application/json", reponse);
}

static bool lire_dernieres_valeurs_capteur(uint8_t adresse, String &valeurs)
{
  char chemin[40];
  snprintf(chemin, sizeof(chemin), "/Capteurs/Capteur_%c", adresse);
  if (!SD_MMC.exists(chemin))
    snprintf(chemin, sizeof(chemin), "/capteurs/Capteur_%c", adresse);
  if (!SD_MMC.exists(chemin))
  {
    valeurs = "";
    return true;
  }

  File fichier = SD_MMC.open(chemin, FILE_READ);
  if (!fichier)
    return false;

  const size_t taille = fichier.size();
  if (taille == 0)
  {
    fichier.close();
    valeurs = "";
    return true;
  }
  if (taille > 256)
  {
    if (!fichier.seek(taille - 256))
    {
      fichier.close();
      return false;
    }
    fichier.readStringUntil('\n');
  }

  String derniereLigne;
  while (fichier.available())
  {
    String ligne = fichier.readStringUntil('\n');
    ligne.trim();
    if (ligne.length() > 0)
      derniereLigne = ligne;
  }
  fichier.close();

  const int separateur = derniereLigne.indexOf(',');
  if (separateur >= 0)
    valeurs = derniereLigne.substring(separateur + 1);
  else
    valeurs = "";
  return true;
}

static void envoyer_donnees_gateway(AsyncWebServerRequest *request)
{
  if (!sdcard_ok)
  {
    request->send(503, "application/json",
                  "{\"error\":\"Carte SD non disponible\"}");
    return;
  }

  const time_t maintenant = time(nullptr);
  if (init_time == 0 || maintenant <= 0 ||
      static_cast<uint64_t>(maintenant) > UINT32_MAX)
  {
    request->send(503, "application/json",
                  "{\"error\":\"Horloge systeme non initialisee\"}");
    return;
  }

  uint32_t detections1h = 0;
  uint32_t detections24h = 0;
  uint32_t detections7j = 0;
  const char *cheminDetection = "/detection/detections_pir";
  if (SD_MMC.exists(cheminDetection))
  {
    File fichier = SD_MMC.open(cheminDetection, FILE_READ);
    if (!fichier)
    {
      request->send(500, "application/json",
                    "{\"error\":\"Lecture des detections impossible\"}");
      return;
    }

    const size_t tailleEnregistrement = sizeof(liste_detection_s);
    const size_t tailleFichier = fichier.size();
    const size_t tailleComplete =
        tailleFichier - (tailleFichier % tailleEnregistrement);
    for (size_t offset = 0; offset < tailleComplete;
         offset += tailleEnregistrement)
    {
      liste_detection_s detection = {};
      if (fichier.read(reinterpret_cast<uint8_t *>(&detection),
                       tailleEnregistrement) != tailleEnregistrement)
      {
        fichier.close();
        request->send(500, "application/json",
                      "{\"error\":\"Erreur de lecture des detections\"}");
        return;
      }

      const uint64_t timestamp = detection.time32;
      if (timestamp > static_cast<uint64_t>(maintenant))
        continue;
      const uint64_t age = static_cast<uint64_t>(maintenant) - timestamp;
      if (age < 7ULL * 24 * 60 * 60)
        detections7j += detection.nb_detect;
      if (age < 24ULL * 60 * 60)
        detections24h += detection.nb_detect;
      if (age < 60ULL * 60)
        detections1h += detection.nb_detect;
    }
    fichier.close();
  }

  DynamicJsonDocument document(4096);
  document["detections1h"] = detections1h;
  document["detections24h"] = detections24h;
  document["detections7d"] = detections7j;
  JsonArray capteurs = document.createNestedArray("sensors");

  for (uint8_t i = 0; i < NB_NODES; ++i)
  {
    const S_Node &node = Node[i];
    if (node.Add_node == 0 || node.actif == 0)
      continue;

    String dernieresValeurs;
    if (!lire_dernieres_valeurs_capteur(node.Add_node, dernieresValeurs))
    {
      request->send(500, "application/json",
                    "{\"error\":\"Lecture d'un fichier capteur impossible\"}");
      return;
    }

    JsonObject capteur = capteurs.createNestedObject();
    char adresse[2] = {static_cast<char>(node.Add_node), '\0'};
    char nom[sizeof(node.nom_capt) + 1];
    size_t longueurNom = 0;
    while (longueurNom < sizeof(node.nom_capt) &&
           node.nom_capt[longueurNom] != '\0')
      ++longueurNom;
    memcpy(nom, node.nom_capt, longueurNom);
    nom[longueurNom] = '\0';
    if (longueurNom == 0)
      memcpy(nom, adresse, sizeof(adresse));

    char type[5];
    if (isprint(static_cast<unsigned char>(node.type_node)))
      snprintf(type, sizeof(type), "%c", node.type_node);
    else
      snprintf(type, sizeof(type), "%u",
               static_cast<unsigned>(node.type_node));

    capteur["address"] = adresse;
    capteur["name"] = nom;
    capteur["type"] = type;
    capteur["lastValues"] = dernieresValeurs;
    if ((node.dernier_timestamp_reçu != 0) &&
        (node.dernier_timestamp_reçu <= static_cast<uint32_t>(maintenant)))
      capteur["lastReceptionSeconds"] =
          static_cast<uint32_t>(maintenant) - node.dernier_timestamp_reçu;
    else
      capteur["lastReceptionSeconds"] = nullptr;
  }

  if (document.overflowed())
  {
    request->send(500, "application/json",
                  "{\"error\":\"Reponse du tableau de bord trop volumineuse\"}");
    return;
  }

  String reponse;
  reponse.reserve(measureJson(document));
  serializeJson(document, reponse);
  request->send(200, "application/json", reponse);
}

static bool lire_dernieres_lignes(const char *chemin, uint16_t nombre,
                                  String &contenu)
{
  if (!SD_MMC.exists(chemin))
  {
    contenu = "Fichier absent sur la carte SD.";
    return true;
  }

  File fichier = SD_MMC.open(chemin, FILE_READ);
  if (!fichier)
    return false;

  const size_t taille = fichier.size();
  if (taille == 0)
  {
    fichier.close();
    contenu = "";
    return true;
  }
  size_t debut = taille;
  uint16_t nouvellesLignes = 0;
  uint8_t bloc[256];
  bool debutTrouve = false;
  while (debut > 0 && !debutTrouve)
  {
    const size_t debutBloc =
        debut > sizeof(bloc) ? debut - sizeof(bloc) : 0;
    const size_t tailleBloc = debut - debutBloc;
    if (!fichier.seek(debutBloc) ||
        fichier.read(bloc, tailleBloc) != tailleBloc)
    {
      fichier.close();
      return false;
    }

    for (size_t i = tailleBloc; i > 0; --i)
    {
      if (bloc[i - 1] == '\n' && ++nouvellesLignes > nombre)
      {
        debut = debutBloc + i;
        debutTrouve = true;
        break;
      }
    }
    if (!debutTrouve)
      debut = debutBloc;
  }

  if (!debutTrouve)
    debut = 0;
  const size_t longueur = taille - debut;
  if (longueur > 32768 || !fichier.seek(debut))
  {
    fichier.close();
    return false;
  }

  contenu = "";
  contenu.reserve(longueur);
  while (fichier.available())
  {
    const int caractere = fichier.read();
    if (caractere < 0)
    {
      fichier.close();
      return false;
    }
    contenu += static_cast<char>(caractere);
  }
  fichier.close();
  return contenu.length() == longueur;
}

static void envoyer_fichier_gateway(AsyncWebServerRequest *request)
{
  if (!sdcard_ok)
  {
    request->send(503, "text/plain", "Carte SD non disponible");
    return;
  }

  if (!request->hasParam("file") || !request->hasParam("count"))
  {
    request->send(400, "text/plain", "Parametres file/count requis");
    return;
  }

  const String type = request->getParam("file")->value();
  const int nombre = request->getParam("count")->value().toInt();
  if ((nombre != 5) && (nombre != 15) && (nombre != 200))
  {
    request->send(400, "text/plain", "Nombre de lignes invalide");
    return;
  }

  const char *chemin = nullptr;
  if (type == "log")
    chemin = "/log.txt";
  else if (type == "errors")
    chemin = "/erreurs.txt";
  else
  {
    request->send(400, "text/plain", "Fichier invalide");
    return;
  }

  String contenu;
  if (!lire_dernieres_lignes(chemin, static_cast<uint16_t>(nombre), contenu))
  {
    request->send(500, "text/plain", "Lecture du fichier impossible");
    return;
  }
  request->send(200, "text/plain; charset=utf-8", contenu);
}
#endif

void setupRoutes_appli()
{
  #ifndef END_NODE
    server.on("/Gateway", HTTP_GET, [](AsyncWebServerRequest *request) {
      request->send(200, "text/html", gateway_dashboard_html);
    });

    server.on("/GatewayData", HTTP_GET, [](AsyncWebServerRequest *request) {
      #ifdef SDCARD
        envoyer_donnees_gateway(request);
      #else
        request->send(503, "application/json",
                      "{\"error\":\"Carte SD non disponible\"}");
      #endif
    });

    server.on("/GatewayFile", HTTP_GET, [](AsyncWebServerRequest *request) {
      #ifdef SDCARD
        envoyer_fichier_gateway(request);
      #else
        request->send(503, "text/plain", "Carte SD non disponible");
      #endif
    });

    server.on("/Surveillance", HTTP_GET, [](AsyncWebServerRequest *request) {
      request->send(200, "text/html", surveillance_html);
    });

    server.on("/SurveillanceData", HTTP_GET, [](AsyncWebServerRequest *request) {
      #ifdef SDCARD
        envoyer_donnees_surveillance(request);
      #else
        request->send(503, "application/json",
                      "{\"error\":\"Carte SD non disponible\"}");
      #endif
    });
  #endif
}

void init_rtc_variables_appli()  // initialisation si perte d'alim
{
  num_sequentiel=0;
  pir_head = 0;
  cpt_detection_PIR_fenetre = 0;
  PIR_24h=0;
}

void init_ram_variables_appli()  // initialisation à chaque démarrage/reset/réveil
{
}


//Setup appli, avant SD card et camera
uint8_t setup_appli()
{
  uint8_t continue_setup=1;  // continue le setup après return sauf si 0

  if (!rtc_valid)  // initialisation si perte d'alim
  {
    last_wifi_channel = WIFI_CHANNEL;  // prochain canal WiFi à utiliser après perte d'alim
    if (log_detail>=3) Serial.printf("Prochain canal WiFi a utiliser apres perte d'alim: %d\n\r", last_wifi_channel);
  }

  // -------------  Capteur/Detecteur : stockage ou envoie infos à la gateway -------------------

  if (type_reveil ==2)   // Detection PIR
  {
    detection_pir();
    uint64_t sleep_time = (uint64_t)periode_cycle * 60 * 1000000;
    if (mode_rapide==12)
    sleep_time = (uint64_t)periode_cycle * 1000000;
    passage_deep_sleep( sleep_time, 10); // au power-on apres detection PIR
  }
  else
  {
    if (type_reveil == 4)    // BTN => type_reveil=4
    {
      // La valeur de prolong_veille est chargée depuis la NVS plus bas dans setup().
      // Recalculer l'échéance ici évite d'utiliser une valeur RTC obsolète.
      wake_up_time = millis() + prolong_veille*1000;
      delay(100);  // délai pour différencier appui court de appui long
      uint8_t etat_BTN0 = digitalRead(BTN_PIN[0]);  // repos-pull_up => 1, appui => 0
      if (log_detail>=1)Serial.printf("Etat BTN0: %i  type_reveil:%i\n\r", etat_BTN0, type_reveil);
      if (!etat_BTN0)  // BTN encore appuyé
      {
        continue_setup=1;
        My_statut = 3;
      }
      else
      {
        continue_setup=0;
      }
    }
    else
    if (type_reveil != 10)  continue_setup=0;


    if (type_reveil == 1)    // reveil par timer
    {
      event_cycle(); //
      continue_setup=0;  // ne continue pas le setup après réveil par timer
    }
    else // BTN ou power on
    {
      if (log_detail>=2) Serial.printf("milli H1: %lu\n\r", millis());
      envoi_temp_hygro();  // 30ms
       if (log_detail>=2) Serial.printf("milli H3: %lu\n\r", millis());
    }

    if (!continue_setup)
    {
      if (gatewayQueueTimer != NULL && xTimerIsTimerActive(gatewayQueueTimer) != pdFALSE)
      {
          if (log_detail>=3) Serial.println("Le timer Envoi_now tourne encore => pas de veille");
      }
      else  //
      {
        uint64_t sleep_time = (uint64_t)periode_cycle * 60 * 1000000;
        if (mode_rapide==12)
        sleep_time = (uint64_t)periode_cycle * 1000000;
        passage_deep_sleep( sleep_time, 11); // apres power-on suite mesure temperature/hygrometrie
      }
    }
  }
  return continue_setup;
}

//Setup appli,à la fin du setpup (avant réseau)
void debut_appli()
{
  //  battery_level = 0;  // permet de ne pas encoder en lpc la photo et de ne pas l'envoyer au serveur
  // determination action photo/video suite à detection_pir, mesure batterylevel

    // Action à effectuer lorsque BTN0 est activé
    /*if (photo_video_en_cours==0)
    {
      code_nb_images = eval_action_batt_frequence();
      if (log_detail>=3) Serial.printf("BTN0:code_nb_images: %i  battery_level: %i  cpt_detection_PIR_fenetre: %i\n\r", code_nb_images, battery_level, cpt_detection_PIR_fenetre);

      if ((code_nb_images>=1) && (code_nb_images<10))
      {
        if (code_nb_images==1)
          systeme_eve_t evt = { EVENT_PRISE_PHOTO, 0 };
        else
          systeme_eve_t evt = { EVENT_PRISE_VIDEO, 0 };

        photo_video_en_cours=3;
        BaseType_t xres = xQueueSend(eventQueue, &evt, (TickType_t)(10 / portTICK_PERIOD_MS));
        if (xres != pdTRUE)
        {
          if (erreur_queue<5) num_err_queue[erreur_queue]=8;
          erreur_queue++;
        }

      }
    }
    */
}

void setup_3()
{
}

void traitement_recalage_espnow(uint8_t node)
{
}

// log batterie et Temp moyenne toutes les 24h.
void enreg_24h( uint8_t veille)
{
    // Log toutes les jours/semaines : nb d'erreurs wifi et batteries
  float vbatt = readBatteryVoltage();
  if (log_detail>=1) Serial.printf("24h - Nb jours batt log: %i vbatt:%.2f\n\r", Nb_jours_Batt_log, vbatt);

  if (Nb_jours_Batt_log)
  {
    if (log_detail>=3) Serial.printf("Tension Batterie : %.2f V\n\r", vbatt);

    if ((Seuil_batt_arret_ESP) && (vbatt < Seuil_batt_arret_ESP) && (vbatt > 2000))
    {
      #ifdef SDCARD
        write_log_SD("Batt tres faible %imV", vbatt);
      #else
        writeLog('S', 7, 0, 0, "Batt Stp");  // Stop batterie trop faible
      #endif
      etat_ESP_stop = 1;
    }
    cpt24h_batt++;
    if (cpt24h_batt >= Nb_jours_Batt_log)  // log chaque X jour
    {
      cpt24h_batt=0;

      //Serial.printf("Tension Batterie 24h : %.2f %.2f V\n\r", vbatt, Vbatt_Th);
      if (veille)
      {
        #ifdef SDCARD
          write_log_SD("KeepAlive 24h : %imV", vbatt);
        #else
          writeLog('K', (uint8_t)((vbatt-2.0)*100), 0, 0, "24H_Res");
        #endif
      }
      else
      {
        #ifdef SDCARD
          write_log_SD("KeepAlive 24h : %imV  nb_err_reseau:%i", vbatt, nb_err_reseau);
        #else
          if (nb_err_reseau>255) nb_err_reseau=255;
          writeLog('K', (uint8_t)((vbatt-2.0)*100), 0, (uint8_t)nb_err_reseau, "24H_Res");
        #endif
        nb_err_reseau=0;
      }
    }
  }

  // erreurs Tint, Text, heure
  if (err_Tint>254) err_Tint=255;
  if (err_Tint)
            log_erreur(Code_erreur_Tint, err_Tint,0);
  if (err_Text>254) err_Text=255;
  if (err_Text)
            log_erreur(Code_erreur_Text, err_Text,0);
  if (err_Heure>254) err_Heure=255;
  if (err_Heure)
            log_erreur(Code_erreur_Heure, err_Heure,0);
  err_Tint=0;
  err_Text=0;
  err_Heure=0;

  // graphique des temperatures quotidiennes
  uint16_t tempI=1, tempE=1, Hum=1, HA=1, PIR=1;
  if (cpt24_Tint)  tempI = (uint16_t)(tempI_moy24h/cpt24_Tint*10);
  Serial.printf("tempI: %i cpt24_Tint: %i Temp24h I:%.2f \n\r", tempI, cpt24_Tint, tempI_moy24h);
  if (cpt24_Text)  tempE = (uint16_t)(tempE_moy24h/cpt24_Text*10);
  if (cpt24_Hum) Hum = (uint16_t)(Hum_24h/cpt24_Hum*10);
  if (cpt24_HA) HA = (uint16_t)(HA_moy24h/cpt24_HA*10);
  PIR = (uint16_t)(PIR_24h);
  if (!tempI) tempI=1;  // permet d'afficher quand meme le point sur le graphique
  if (!tempE) tempE=1;  // permet d'afficher quand meme le point sur le graphique
  if (!Hum) Hum=1;  // permet d'afficher quand meme le point sur le graphique
  if (!HA) HA=1;  // permet d'afficher quand meme le point sur le graphique
  if (!PIR) PIR=1;  // permet d'afficher quand meme le point sur le graphique
  TextV = tempE;
  TintV = tempI;
  HumV = Hum;
  HAV = HA;
  PIRV = PIR;

  //Serial.printf("Temp24h I:%.2f %i E:%.2f %i C:%.2f %i\n\r", tempI_moy24h, cpt24_Tint, tempE_moy24h, cpt24_Text, cout_moy24h, cpt24_Cout);

  tempI_moy24h=0;
  tempE_moy24h=0;
  Hum_24h=0;
  HA_moy24h=0;
  PIR_24h=0;
  cpt24_Tint=0;
  cpt24_Text=0;
  cpt24_Hum=0;
  cpt24_HA=0;
  cpt24_PIR=0;

  uint8_t i;
  for (i = NB_Val_Graph - 1; i; i--) {
    graphique[i][3] = graphique[i - 1][3];
    graphique[i][4] = graphique[i - 1][4];
    graphique[i][5] = graphique[i - 1][5];
  }
  graphique[0][3] = tempI;
  graphique[0][4] = selec_graph(GRAPH2, HA, Hum, PIR);
  graphique[0][5] = selec_graph(GRAPH3, HA, Hum, PIR);

  if (log_detail>=1) Serial.printf("Graphique 24h : Tint:%i Text:%i Hum:%i HA:%i\n\r", tempI, tempE, Hum, HA);
  #ifdef PARTITION_G
    writeLogG('G', tempI, HA, Hum); // Enregistrment en Flash des 3 valeurs du graphique
  #endif

  #ifdef ESP_NOW
    // Tick, Temp, Hum, Vbatt
    if (action_envoi && esp_now_actif)
    {
      /*Message_Struct message;

      message.destinataire = SERVER_ADD | 0x80;  // 0x80 = message hexa
      message.emetteur = My_Address;
      message.statut = 0b01;  // mode veille
      if (My_statut == 3)  message.statut = 0b11; // mode actif
      message.statut &= 0b10111;  // Ack demandé bit3=0;
      num_sequentiel++;
      message.num_seq = num_sequentiel;
      message.code = 'C';
      message.code2 = 'J';

      uint8_t pos = 0;
      message.payload[pos++] = (uint8_t) Tick_6s;
      message.payload[pos++] = (uint8_t) (Tick_6s >> 8);
      message.payload[pos++] = Tick_6s >> 16;
      payloadWrite(message.payload, pos, tempI);
      payloadWrite(message.payload, pos, Hum);
      payloadWrite(message.payload, pos, (uint16_t)(vbatt*100));
      message.longueur = 4 + pos;

      uint8_t result = envoi_data(message, 0);  // envoi chaque 24h des valeurs à la gateway*/
    }
  #endif
}

void event_cycle()  // toutes les 10 minutes  (Power on, Timer on, inconnu)
{

  // timeout sur le cycle en cours
  if (photo_video_en_cours) photo_video_en_cours--;

  if (mode_rapide)  Tick_6s += ((uint16_t)periode_cycle)/6; // ajouter le temps correspondant
  else  Tick_6s += (uint16_t)periode_cycle*10;


  // Récupération de la température extérieure par internet
  //fetch_internet_temp();
  Text = 0;

  // lecture temp-humi
  uint8_t err_Tint = lecture_Tint(&Tint, &Humid);
  if (err_Tint)
    log_erreur(Code_erreur_Tint, err_Tint, 1);
  else
    if (log_detail>=2) Serial.printf("Temp int:%.2f Humid:%.2f\n\r", Tint, Humid);

  float HA = absoluteHumidity(Tint, Humid);

  float tempI_moy15m, tempE_moy15m, HA_moy15m, Hum_moy15m, PIR_moy15m;
  uint8_t cpt15_Tint, cpt15_Text, cpt15_HA, cpt15_Hum, cpt15_PIR;

  tempI_moy15m += Tint;
  cpt15_Tint++;
  tempE_moy15m += Text;
  cpt15_Text++;
  HA_moy15m += HA;
  cpt15_HA++;
  Hum_moy15m += Humid;
  cpt15_Hum++;
  PIR_moy15m += cpt_detection_PIR_fenetre/4;
  cpt15_PIR++;

  // chaque 15 minutes
  compteur_graph++;
  if (compteur_graph >= skip_graph)  // 1 valeur sur x
  {
    int16_t tempI_arrondi = 200;
    int16_t tempE_arrondi = 150;
    int16_t HA_arrondi = 10;
    int16_t Hum_arrondi = 500;
    int16_t PIR_arrondi = 0;

     if (cpt15_Tint > 0) {  tempI_arrondi = round(tempI_moy15m / cpt15_Tint * 100);  }
     if (cpt15_Text > 0) {  tempE_arrondi = round(tempE_moy15m / cpt15_Text * 100); }
     if (cpt15_HA > 0) {    HA_arrondi = round(HA_moy15m / cpt15_HA * 100); }
     if (cpt15_Hum > 0) {   Hum_arrondi = round(Hum_moy15m / cpt15_Hum * 100); }
     if (cpt15_PIR > 0) {   PIR_arrondi = round(PIR_moy15m / cpt15_PIR * 10); }

    compteur_graph = 0;
    for (uint8_t i = NB_Val_Graph - 1; i; i--) {
      graphique[i][0] = graphique[i - 1][0];
      graphique[i][1] = graphique[i - 1][1];
      graphique[i][2] = graphique[i - 1][2];
    }
    graphique[0][0] = tempI_arrondi; // 20°C => 2000
    graphique[0][1] = selec_graph(GRAPH2, HA_arrondi, Hum_arrondi, PIR_arrondi);
    graphique[0][2] = selec_graph(GRAPH3, HA_arrondi, Hum_arrondi, PIR_arrondi);


    if (action_envoi)
    {
      if (freq_envoi)  // envoi periodique activé
      {
        cpt_mesure++;
        if (cpt_mesure >= freq_envoi)  // mesure toutes les x valeurs (x*skip_graph*15 minutes)
        {
          if (log_detail>=3) Serial.printf("Mesure periodique toutes les %i valeurs (cpt_mesure=%i)\n\r", freq_envoi, cpt_mesure);
          cpt_mesure=0;
          enreg_valeur();  // enreg puis envoi  par ESP-NOW
          TintPrec = Tint;
        }
      }
      else // envoi lorsque les valeurs évoluent
      {
        uint8_t enreg=0;
        float diffTint = (Tint - TintPrec)*100;  // en 0,01°C
        if (diffTint > Capt_seuil_temp) enreg=1;
        Serial.printf("Temp Int: %.2f , Temp Int Prec: %.2f , Seuil: %i\n\r", Tint, TintPrec, Capt_seuil_temp);
        if (-diffTint > Capt_seuil_temp) enreg=1;
        if ((Tick_6s - Mesure_6s_prec) > Capt_tps_max*10) enreg=1;
        Serial.printf("Tick_6s : %i, Mesure_6s_prec: %i, Capt_tps_max: %i\n\r", Tick_6s, Mesure_6s_prec, Capt_tps_max);
        if (enreg) {
          Serial.printf("Envoi  (cpt_nb_val=%i)\n\r", cpt_nb_val);
          enreg_valeur();  // enreg puis envoi  par ESP-NOW
          TintPrec = Tint;
          Mesure_6s_prec = Tick_6s;
        }
      }
    }
    tempI_moy15m = 0;
    tempE_moy15m = 0;
    HA_moy15m = 0;
    Hum_moy15m = 0;
    PIR_moy15m = 0;
    cpt15_Tint = 0;
    cpt15_Text = 0;
    cpt15_HA = 0;
    cpt15_Hum = 0;
    cpt15_PIR = 0;
  }
  tempI_moy24h += Tint;
  cpt24_Tint++;
  tempE_moy24h += Text;
  cpt24_Text++;
  HA_moy24h += HA;
  cpt24_HA++;
  Hum_24h += Humid;
  cpt24_Hum++;
  //PIR_24h += cpt_detection_PIR_fenetre/4; // chaque 15 min
  //cpt24_PIR++;

  //Serial.printf("fin cycle :reveil:%i cpt:%i %i tint:%i 24h:%i\n\r", type_reveil, compteur_graph, skip_graph, graphique[0][0], compteur_24h);
  if (log_detail>=1) Serial.printf("compteur 24h:%i\n\r", compteur_24h);

  if (type_reveil != 10)      // si diff de toujours actif => compteur 24h
  {
    compteur_24h++;
    if (compteur_24h >= (uint16_t)24*60/periode_cycle) // )  // toutes les 24h
    {
      Serial.println("24h");
      activation_writelog();
      enreg_24h(1);  // et envoi si actif
      compteur_24h=0;
    }
  }
}

// Called from the event loop when EVENT_PRISE_VIDEO is dequeued.
// Delegate actual AVI capture to the background capture function implemented
// in the camera HTTP module so the event task performs the long-running work.
uint8_t capture_video_sd()
{
    //Serial.println("capture_video_sd(): event— starting background AVI capture");
    return capture_avi_b();
}

uint8_t eval_action_batt_frequence()
{
   /* determination du nb d'images/video à prendre suite à detection pir
   0 : aucune action
   1 : photo jpg : 1 image
   2 à 9 : video 2img/sec en multiples de 2 : 2-4-8-16-32-64-128-256(2min)
   conditions : état de la batterie et nb de detections récentes durant la fenetre de 10 minutes
   niveau = niveau de base (batterie) - pénalité (détections récentes)
   */
    // Batterie LiPo : 3.3V = 0%, 4.2V = 100% (approximation linéaire)
    float vbatt = readBatteryVoltage();
    int batt = (int)((vbatt - 3.3f) / (4.2f - 3.3f) * 100.0f);
    if (batt < 0) batt = 0;
    if (batt > 100) batt = 100;
    battery_level = batt;

    // cpt_detection_PIR_fenetre inclut déjà la détection courante (fenêtre 1h)
    uint16_t recent = (cpt_detection_PIR_fenetre > 0) ? cpt_detection_PIR_fenetre - 1 : 0;

    // 1. Niveau de base selon la batterie
    int level;
    if      (batt < 10) level = 0;   // protection batterie
    else if (batt < 25) level = 1;
    else if (batt < 40) level = 3;
    else if (batt < 55) level = 5;
    else if (batt < 70) level = 6;
    else if (batt < 85) level = 7;
    else                level = 9;

    // 2. Pénalité selon les détections récentes
    if (recent >= 11) level = 0;     // rafale : on laisse passer
    int penalty;
    if      (recent <= 1)  penalty = 0;
    else if (recent <= 3)  penalty = 1;
    else if (recent <= 7)  penalty = 2;
    else if (recent <= 9) penalty = 3;
    else                   penalty = 4;
    if (batt < 40) penalty *= 2;    // batterie faible : plus strict

    // 3. Résultat : si la pénalité épuise le niveau, aucune action
    level -= penalty;
    if (log_detail >= 3) Serial.printf("batt=%0.2fV %i%%, recent=%i, level=%i, penalty=%i\n\r", vbatt, batt, recent, level, penalty);
    if (level < 1) return 1;
    return (uint8_t)level;
}



void detection_pir()
{
  // determination du nombre de détection PIR durant la dernière heure et 24h
  {
    constexpr uint32_t PIR_FENETRE_S = 3600; // 1 heure

    uint32_t now = (uint32_t)time(nullptr);
    if (pir_head >= PIR_NB_TS || cpt_detection_PIR_fenetre > PIR_NB_TS)  // RTC non initialisée
    {
      pir_head = 0;
      cpt_detection_PIR_fenetre = 0;
    }
    // supprime les plus anciennes détections hors fenêtre (ou postérieures à now : horloge recalée)
    while (cpt_detection_PIR_fenetre > 0)
    {
      uint8_t oldest = (pir_head + PIR_NB_TS - cpt_detection_PIR_fenetre) % PIR_NB_TS;
      uint32_t ts = pir_ts[oldest];
      if (ts > now || (now - ts) > PIR_FENETRE_S) cpt_detection_PIR_fenetre--;
      else break;
    }
    // enregistre la détection courante
    pir_ts[pir_head] = now;
    pir_head = (pir_head + 1) % PIR_NB_TS;
    if (cpt_detection_PIR_fenetre < PIR_NB_TS) cpt_detection_PIR_fenetre++;
  }

  PIR_24h++;

  // determination action photo/video suite à detection_pir, mesure batterylevel
    code_nb_images = eval_action_batt_frequence();


    if (!photo_video_en_cours)
    {
      //writeLog('P', code_nb_images, battery_level, cpt_detection_PIR_fenetre, "PIR nb I");

      if (code_nb_images==1)
      {
        photo_video_en_cours=3;
        systeme_eve_t evt = { EVENT_PRISE_PHOTO, 0 };  // Exemple : donnée = 123
        BaseType_t xres = xQueueSend(eventQueue, &evt, (TickType_t)(10 / portTICK_PERIOD_MS));
        if (xres != pdTRUE)
        {
          if (erreur_queue<5) num_err_queue[erreur_queue]=7;
          erreur_queue++;
        }
      }
      if ((code_nb_images>1) && (code_nb_images<10))
      {
        photo_video_en_cours=3;
        systeme_eve_t evt = { EVENT_PRISE_VIDEO, 0 };  // Exemple : donnée = 123
        BaseType_t xres = xQueueSend(eventQueue, &evt, (TickType_t)(10 / portTICK_PERIOD_MS));
        if (xres != pdTRUE)
        {
          if (erreur_queue<5) num_err_queue[erreur_queue]=8;
          erreur_queue++;
        }
      }
    }
    else {
      //writeLog('E', code_nb_images, 0, 0, "PIR cour");

    }
}

char* requete_status_appli(char *json_response, char *p, uint8_t type)
{
  p += sprintf(p, "\"PIR_D\":%i,", cpt_detection_PIR_fenetre); // derniere heure
  p += sprintf(p, "\"PIR_V\":%i,", PIRV); // veille
  return p;
}

// type 1
uint8_t requete_Get_appli(const char* var, float *valeur)
  //uint8_t requete_Get_appli (String var, float *valeur)
{
  uint8_t res=1;

  if (strncmp(var, "Tint",5) == 0) {
    res = 0;
    *valeur = Tint;
  }
  if (strncmp(var, "Text",5) == 0) {
    res = 0;
    *valeur = Text;
  }

  return res;
}


// type 1
uint8_t requete_Set_appli (String param, float valf)
{
  uint8_t res=1;
  int8_t val = round(valf);
  (void)val;

    if (param == "consigne")     // Forcage consigne, rajouter duree
    {
      if ((valf >= 6.0) && (valf <= 22.0))  // 6°C à 22°C
      {
          res = 0;
      }
    }

  return res;
}

// type 2
uint8_t requete_GetReg_appli(int reg, float *valeur)
{
  uint8_t res = 1;

  // Most numeric parameters are now returned via the generic PARAMS table.
  // Keep here only application-specific dynamic reads that are not present
  // in the PARAMS table.

  if (reg == 41)  // registre 41 : canal WiFi actuel (dynamic)
  {
    res = 0;
    uint8_t current_channel;
    wifi_second_chan_t second;
    esp_wifi_get_channel(&current_channel, &second);
    *valeur = (float)current_channel;
  }

  return res;
}

// type 2
uint8_t requete_SetReg_appli(int param, float valeurf)
{
  int16_t valeur = int16_t(round(valeurf));
  uint8_t res = 1;
  (void)valeur;

  return res;
}

// type 4
uint8_t requete_Get_String_appli(uint8_t type, String var, char *valeur)
{
  uint8_t res=1;
  int paramV = var.toInt();
  // valeur limité a 50 caractères

  if (paramV == 60)  // registre 60 : adresse MAC ce module
  {
    res = 0;
    strncpy(valeur, WiFi.macAddress().c_str(), 18);
  }
  if (paramV == 61)  // registre 61 : adresse MAC GW
  {
    res = 0;
    snprintf(valeur, 18,
           "%02X:%02X:%02X:%02X:%02X:%02X",
           mac_gw[0], mac_gw[1], mac_gw[2],
           mac_gw[3], mac_gw[4], mac_gw[5]);
  }
  if (paramV >= 148 && paramV <= (148 + 'z' - '0'))
  {
    char adresse = (char)(paramV - 100);
    char nvs_key[5];
    snprintf(nvs_key, sizeof(nvs_key), "nc_%c", adresse);
    String nom = preferences_nvs.getString(nvs_key, "");
    if (nom.length() > 0)
    {
      nom.toCharArray(valeur, 50);
      res = 0;
    }
  }

  return res;
}


// type 4
uint8_t requete_Set_String_appli(int param, const char *texte)
{
  uint8_t res=1;
  IPAddress ip;

    // Noms des capteurs : param 148 = adresse '0' (ASCII 48), 149 = '1', etc.
    // adresse = (char)(param - 100)
    if (param >= 148 && param <= (148 + 'z' - '0'))
    {
      char adresse = (char)(param - 100);

      // Sauvegarde en NVS
      char nvs_key[5];
      snprintf(nvs_key, sizeof(nvs_key), "nc_%c", adresse);
      if (preferences_nvs.putString(nvs_key, texte) == 0)
        return res;

      // Mise à jour en RAM dans Capt[]
      for (uint8_t i = 0; i < NB_NODES; i++)
      {
        if (Node[i].Add_node == (uint8_t)adresse)
        {
          strncpy((char*)Node[i].nom_capt, texte, sizeof(Node[i].nom_capt) - 1);
          Node[i].nom_capt[sizeof(Node[i].nom_capt) - 1] = '\0';
          break;
        }
      }
      Serial.printf("nom capteur '%c' => \"%s\"\n\r", adresse, texte);
      res = 0;
    }

    if (param == 61)  // registre 61 : adresse Mac GW
    {
      if (!parseMacString(texte, mac_gw))
      {
          Serial.println("MAC dest invalide");
      }
      else
      {
        preferences_nvs.putString("MacGW", texte);
        res = 0;
      }
    }

  return res;
}



bool time32_vers_date_ascii(uint32_t time32, char *dateAscii, size_t taille)
{
  if (dateAscii == nullptr || taille < 14)
    return false;

  const time_t timestamp = static_cast<time_t>(time32);
  struct tm dateLocale;
  if (localtime_r(&timestamp, &dateLocale) == nullptr)
    return false;

  const int ecrits = snprintf(
      dateAscii, taille, "%02d%02d%02d-%02d%02d%02d",
      (dateLocale.tm_year + 1900) % 100, dateLocale.tm_mon + 1,
      dateLocale.tm_mday, dateLocale.tm_hour, dateLocale.tm_min,
      dateLocale.tm_sec);
  return ecrits == 13;
}

bool date_ascii_vers_time32(const char *dateAscii, uint32_t *time32)
{
  if (dateAscii == nullptr || time32 == nullptr || strlen(dateAscii) != 13 ||
      dateAscii[6] != '-')
    return false;

  for (uint8_t i = 0; i < 13; ++i)
    if (i != 6 && !isdigit(static_cast<unsigned char>(dateAscii[i])))
      return false;

  const uint8_t annee =
      static_cast<uint8_t>((dateAscii[0] - '0') * 10 + dateAscii[1] - '0');
  struct tm dateLocale = {};
  // Le format YY est interprete dans la plage 2000-2099.
  dateLocale.tm_year = 100 + annee;
  dateLocale.tm_mon =
      (dateAscii[2] - '0') * 10 + dateAscii[3] - '0' - 1;
  dateLocale.tm_mday =
      (dateAscii[4] - '0') * 10 + dateAscii[5] - '0';
  dateLocale.tm_hour =
      (dateAscii[7] - '0') * 10 + dateAscii[8] - '0';
  dateLocale.tm_min =
      (dateAscii[9] - '0') * 10 + dateAscii[10] - '0';
  dateLocale.tm_sec =
      (dateAscii[11] - '0') * 10 + dateAscii[12] - '0';
  dateLocale.tm_isdst = -1;

  const time_t timestamp = mktime(&dateLocale);
  if (timestamp < 0 ||
      static_cast<uint64_t>(timestamp) > UINT32_MAX)
    return false;

  struct tm dateVerifiee;
  if (localtime_r(&timestamp, &dateVerifiee) == nullptr ||
      dateVerifiee.tm_year != 100 + annee ||
      dateVerifiee.tm_mon !=
          (dateAscii[2] - '0') * 10 + dateAscii[3] - '0' - 1 ||
      dateVerifiee.tm_mday !=
          (dateAscii[4] - '0') * 10 + dateAscii[5] - '0' ||
      dateVerifiee.tm_hour !=
          (dateAscii[7] - '0') * 10 + dateAscii[8] - '0' ||
      dateVerifiee.tm_min !=
          (dateAscii[9] - '0') * 10 + dateAscii[10] - '0' ||
      dateVerifiee.tm_sec !=
          (dateAscii[11] - '0') * 10 + dateAscii[12] - '0')
    return false;

  *time32 = static_cast<uint32_t>(timestamp);
  return true;
}

static bool extraire_infos_fichier_telegram(const char *chemin,
                                             uint8_t *emetteur,
                                             char dateAscii[14])
{
  if (chemin == nullptr || emetteur == nullptr || dateAscii == nullptr)
    return false;

  const char *nom = strrchr(chemin, '/');
  nom = (nom == nullptr) ? chemin : nom + 1;
  if (strlen(nom) < 17 || nom[0] != 'C' || nom[2] != '-' ||
      nom[9] != '-' || nom[16] != '-')
    return false;

  char dateFichier[14];
  memcpy(dateFichier, nom + 3, 13);
  dateFichier[13] = '\0';

  uint32_t time32Fichier;
  if (!date_ascii_vers_time32(dateFichier, &time32Fichier))
    return false;
  (void)time32Fichier;

  *emetteur = static_cast<uint8_t>(nom[1]);
  memcpy(dateAscii, dateFichier, sizeof(dateFichier));
  return true;
}

static void tache_attente_image_telegram(void *parameter)
{
  (void)parameter;
  for (;;)
  {
    portENTER_CRITICAL(&attente_image_telegram_mux);
    const bool demarrageEnCours = demarrage_tache_image_telegram;
    portEXIT_CRITICAL(&attente_image_telegram_mux);
    if (!demarrageEnCours)
      break;
    vTaskDelay(1);
  }

  for (;;)
  {
    const uint32_t maintenant = millis();

    for (uint8_t i = 0; i < NB_ATTENTES_IMAGE_TELEGRAM; ++i)
    {
      attente_image_telegram_s demande = {};
      uint8_t emetteurControle = 0;
      bool envoyer = false;
      bool controlerTransfert = false;

      portENTER_CRITICAL(&attente_image_telegram_mux);
      attente_image_telegram_s &attente = attentes_image_telegram[i];
      if (attente.active)
      {
        if (attente.fichier_recu)
        {
          demande = attente;
          attente.active = false;
          envoyer = true;
        }
        else if ((attente.timeout_actif &&
                  static_cast<uint32_t>(maintenant - attente.debut_timeout) >=
                      TIMEOUT_IMAGE_TELEGRAM_MS) ||
                 static_cast<uint32_t>(maintenant - attente.dernier_controle) >=
                     CONTROLE_TRANSFERT_TELEGRAM_MS)
        {
          attente.dernier_controle = maintenant;
          emetteurControle = attente.emetteur;
          controlerTransfert = true;
        }
      }
      portEXIT_CRITICAL(&attente_image_telegram_mux);

      if (envoyer)
      {
        if (limite_nb_msg_telegram(demande.emetteur) == 0)
        {
          char message[96];
          snprintf(message, sizeof(message),
                   "Detection Catalane : Cam:%c Nb detect:%u Video:%c%c",
                   demande.emetteur,
                   static_cast<unsigned>(demande.nb_detect), demande.code_fic,
                   demande.code_envoye);
          sendFileToTelegram(demande.chemin, message);
          if (log_detail >= 3) Serial.printf("Detection Catalane : Cam:%c Nb detect:%u Video:%c%c\n\r",
                   demande.emetteur,
                   static_cast<unsigned>(demande.nb_detect), demande.code_fic,
                   demande.code_envoye);
        }
        else
        {
          Serial.printf("[TELEGRAM] Image refusee par la limite pour %c\n\r",
                        demande.emetteur);
        }
      }
      else if (controlerTransfert)
      {
        uint8_t sourceTransfert = 0;
        uint32_t tailleTotale = 0;
        uint32_t tailleRecue = 0;
        const uint8_t statut = obtenir_infos_transfert_fichier_lora(
            &sourceTransfert, &tailleTotale, &tailleRecue);

        bool expiree = false;
        portENTER_CRITICAL(&attente_image_telegram_mux);
        attente_image_telegram_s &attente = attentes_image_telegram[i];
        if (attente.active && !attente.fichier_recu)
        {
          if (statut == 0)
          {
            attente.timeout_actif = false;
          }
          else if (statut == 1)
          {
            if (!attente.timeout_actif)
            {
              attente.timeout_actif = true;
              attente.debut_timeout = maintenant;
            }
            else if (static_cast<uint32_t>(maintenant - attente.debut_timeout) >=
                     TIMEOUT_IMAGE_TELEGRAM_MS)
            {
              demande = attente;
              attente.active = false;
              expiree = true;
            }
          }
          else
          {
            attente.timeout_actif = false;
          }
        }
        portEXIT_CRITICAL(&attente_image_telegram_mux);

        if (statut == 0 && sourceTransfert == emetteurControle)
          Serial.printf("[TELEGRAM] Transfert image en cours pour %c: %lu/%lu octets\n\r",
                        emetteurControle, (unsigned long)tailleRecue,
                        (unsigned long)tailleTotale);
        else if (statut == 0)
          Serial.printf("[TELEGRAM] Autre transfert actif (%c), attente image de %c\n\r",
                        sourceTransfert, emetteurControle);
        else if (statut == 1)
          Serial.printf("[TELEGRAM] Aucun transfert actif; attente image de %c\n\r",
                        emetteurControle);
        else
          Serial.printf("[TELEGRAM] Lecture transfert impossible (%u)\n\r",
                        static_cast<unsigned>(statut));

        if (expiree)
        {
          Serial.printf("[TELEGRAM] Delai sans transfert expire pour %c; envoi du texte seul\n\r",
                        demande.emetteur);
          if (limite_nb_msg_telegram(demande.emetteur) == 0)
          {
            char message[96];
            snprintf(message, sizeof(message),
                     "Detection Catalane : Cam:%c Nb detect:%u Video:%c%c",
                     demande.emetteur,
                     static_cast<unsigned>(demande.nb_detect), demande.code_fic,
                     demande.code_envoye);
            sendMsgToTelegram(message);
            if (log_detail >= 3)
              Serial.printf("Detection Catalane timeout : Cam:%c Nb detect:%u Video:%c%c\n\r",
                            demande.emetteur,
                            static_cast<unsigned>(demande.nb_detect),
                            demande.code_fic, demande.code_envoye);
          }
          else
          {
            Serial.printf("[TELEGRAM] Message de secours refuse par la limite pour %c\n\r",
                          demande.emetteur);
          }
        }
      }
    }

    bool attenteActive = false;
    portENTER_CRITICAL(&attente_image_telegram_mux);
    for (uint8_t i = 0; i < NB_ATTENTES_IMAGE_TELEGRAM; ++i)
      if (attentes_image_telegram[i].active)
      {
        attenteActive = true;
        break;
      }
    if (!attenteActive)
      handle_tache_attente_image_telegram = nullptr;
    portEXIT_CRITICAL(&attente_image_telegram_mux);

    if (!attenteActive)
      vTaskDelete(nullptr);

    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
  }
}

static bool ajouter_attente_image_telegram(uint8_t emetteur,
                                            uint8_t nbDetect,
                                            uint8_t codeFic,
                                            uint8_t codeEnvoye,
                                            uint32_t time32)
{
  char dateAscii[14];
  if (!time32_vers_date_ascii(time32, dateAscii, sizeof(dateAscii)))
  {
    Serial.printf("[TELEGRAM] Timestamp invalide pour l'image de %c\n\r",
                  emetteur);
    return false;
  }

  const uint32_t maintenant = millis();
  bool ajout = false;
  bool demarrerTache = false;

  portENTER_CRITICAL(&attente_image_telegram_mux);
  for (uint8_t i = 0; i < NB_ATTENTES_IMAGE_TELEGRAM; ++i)
  {
    attente_image_telegram_s &attente = attentes_image_telegram[i];
    if (!attente.active)
    {
      attente = {};
      attente.active = true;
      attente.emetteur = emetteur;
      attente.nb_detect = nbDetect;
      attente.code_fic = codeFic;
      attente.code_envoye = codeEnvoye;
      attente.dernier_controle = maintenant;
      memcpy(attente.dateAscii, dateAscii, sizeof(dateAscii));
      ajout = true;
      break;
    }
  }

  if (ajout && handle_tache_attente_image_telegram == nullptr &&
      !demarrage_tache_image_telegram)
  {
    demarrage_tache_image_telegram = true;
    demarrerTache = true;
  }
  portEXIT_CRITICAL(&attente_image_telegram_mux);

  if (!ajout)
  {
    Serial.println("[TELEGRAM] File d'attente des images pleine");
    return false;
  }

  if (demarrerTache)
  {
    TaskHandle_t nouvelleTache = nullptr;
    if (xTaskCreate(tache_attente_image_telegram, "TgImageWait", 6144,
                    nullptr, 1, &nouvelleTache) != pdPASS)
    {
      portENTER_CRITICAL(&attente_image_telegram_mux);
      for (uint8_t i = 0; i < NB_ATTENTES_IMAGE_TELEGRAM; ++i)
        attentes_image_telegram[i].active = false;
      demarrage_tache_image_telegram = false;
      portEXIT_CRITICAL(&attente_image_telegram_mux);
      Serial.println("[TELEGRAM] Impossible de creer la tache d'attente image");
      return false;
    }

    portENTER_CRITICAL(&attente_image_telegram_mux);
    handle_tache_attente_image_telegram = nouvelleTache;
    demarrage_tache_image_telegram = false;
    portEXIT_CRITICAL(&attente_image_telegram_mux);
  }
  else
  {
    portENTER_CRITICAL(&attente_image_telegram_mux);
    TaskHandle_t tache = handle_tache_attente_image_telegram;
    portEXIT_CRITICAL(&attente_image_telegram_mux);
    if (tache != nullptr)
      xTaskNotifyGive(tache);
  }

  return true;
}

bool associer_fichier_detection_telegram(const char *chemin)
{
  if (chemin == nullptr)
    return false;

  const char *nom = strrchr(chemin, '/');
  nom = (nom == nullptr) ? chemin : nom + 1;
  if (strlen(nom) < 3 || nom[0] != 'C' || nom[2] != '-')
    return false;

  uint8_t emetteurFichier = 0;
  char dateAsciiFichier[14];
  if (!extraire_infos_fichier_telegram(chemin, &emetteurFichier,
                                       dateAsciiFichier))
  {
    Serial.printf("[TELEGRAM] Nom d'image camera invalide: %s\n\r", nom);
    return true;
  }

  TaskHandle_t tache = nullptr;
  bool associe = false;
  portENTER_CRITICAL(&attente_image_telegram_mux);
  for (uint8_t i = 0; i < NB_ATTENTES_IMAGE_TELEGRAM; ++i)
  {
    attente_image_telegram_s &attente = attentes_image_telegram[i];
    if (attente.active && !attente.fichier_recu &&
        attente.emetteur == emetteurFichier &&
        memcmp(attente.dateAscii, dateAsciiFichier,
               sizeof(dateAsciiFichier)) == 0)
    {
      strncpy(attente.chemin, chemin, sizeof(attente.chemin) - 1);
      attente.fichier_recu = true;
      tache = handle_tache_attente_image_telegram;
      associe = true;
      break;
    }
  }
  portEXIT_CRITICAL(&attente_image_telegram_mux);

  if (associe && tache != nullptr)
    xTaskNotifyGive(tache);
  else if (!associe)
    Serial.printf("[TELEGRAM] Image camera sans detection correspondante: %s\n\r",
                  nom);
  return true;
}


static void insertion_nom(char *message, uint8_t emetteur)
{
  for (uint8_t i = 0; i < NB_NODES; ++i)
  {
    if (Node[i].Add_node == emetteur)
    {
      size_t longueur_nom = 0;
      while (longueur_nom < sizeof(Node[i].nom_capt) &&
             Node[i].nom_capt[longueur_nom] != '\0')
        ++longueur_nom;

      if (longueur_nom > 0)
      {
        memcpy(message, Node[i].nom_capt, longueur_nom);
        message[ longueur_nom] = '\0';
      }
      return;
    }
  }
}


void traitement_rx_appli(uint8_t* message_in, uint8_t longueur_m)
{
  uint8_t emetteur = message_in[1] & 0x7F;



  #ifndef END_NODE
      //   --------  BBBBBBBBBBB   ------------------

      if ((longueur_m == 12) && (message_in[2] == 'B') && (message_in[3] == 'O')   // BOOecctdb
          && (message_in[4] == 'O'))
      {
        uint8_t emetteur = message_in[5];
        uint8_t cause_reset = message_in[6]-'0';
        uint8_t classe = message_in[7]-'0';
        uint8_t code_type = message_in[8];
        uint8_t batterie = message_in[10];

        write_log_SD("BOOT capteur:%c reset=%i classe=%i type=%c batterie=%c",
                       emetteur, cause_reset, classe, code_type, batterie);

      }

      //   --------  KKKKKKKKKKK   ------------------

    if ((message_in[2] == 'K') &&  (message_in[3] == 'E')  // KEAetcbddd
       && (message_in[4] == 'A') && (longueur_m == 13) )
    {
        uint8_t emetteur = message_in[5];
        uint8_t code_type = message_in[6];
        uint8_t classe = message_in[7]-'0';
        uint8_t batterie = message_in[8];
        uint8_t derive_tps = message_in[9];
        uint8_t derive_classeB = message_in[10];

        uint8_t index_node;
        if (conversion_node(emetteur, &index_node) != 1)
        {
          const time_t timestamp_now = time(nullptr);
          Node[index_node].dernier_timestamp_reçu = static_cast<uint32_t>(timestamp_now);
          Node[index_node].type_node = code_type;
          Node[index_node].Nstatut = classe;
          Node[index_node].actif = 1;
        }

        write_capt_SD(emetteur, "Ba:%c,Dt:%c,Dc:%c",
                      batterie, derive_tps, derive_classeB);

    }
  #endif

    // --------- TTTTTTTTTTTT  ----------------  Test

    if (log_detail>=2) Serial.printf("lg lg_m:%i\n\r");
    if ((longueur_m == 6) && (message_in[2] == 'T') &&    // T6A
      (message_in[3] == '6') && (message_in[4] == 'A'))   
    {
        Serial.println("T6A");
        const time_t timestamp = time(nullptr);
        uint8_t messag[] = "BxWDEP00xxxx";
        messag[5] = 1;  // nb de détection : 1
        messag[1] = 10;
        const uint32_t time32 = static_cast<uint32_t>(timestamp);
        memcpy(&messag[8], &time32, sizeof(time32));
        envoie_mess_bin(messag);
    }

    if ((longueur_m == 6) && (message_in[2] == 'T') &&    // T7x
      (message_in[3] == '7') )   // T7x
    {
      const time_t timestamp = time(nullptr);
      if (timestamp <= 0 ||  static_cast<uint64_t>(timestamp) > UINT32_MAX)
          Serial.println("[T7] Heure systeme invalide");
      else
      {
        uint8_t messag[] = "BxWDE3D0AAAA";
        messag[5] = message_in[4]-'0';
        messag[1] = 10;
        const uint32_t time32 = static_cast<uint32_t>(timestamp);
        memcpy(&messag[8], &time32, sizeof(time32));
        envoie_mess_bin(messag);
      }
    }

    if ((longueur_m == 8) && (message_in[2] == 'T') &&     // T8SoNbCo  02T8D10
      (message_in[3] == '8') )   
    {
      const time_t timestamp = time(nullptr);
      const uint32_t time32 = static_cast<uint32_t>(timestamp);

      // ajout au tableau des détections, fifo
      const uint8_t lastIndex =
          index_detection < NB_DETECT_PIR ? index_detection : NB_DETECT_PIR - 1;
      for (uint8_t i = lastIndex; i > 0; --i)
        liste_detection[i] = liste_detection[i - 1];

      liste_detection[0].time32 = time32;
      liste_detection[0].source = message_in[4];
      liste_detection[0].nb_detect = message_in[5]-'0';
      liste_detection[0].code_fic = message_in[6];
      if (index_detection < NB_DETECT_PIR)
        ++index_detection;
      else
        index_detection = NB_DETECT_PIR;

      #ifdef SDCARD
        if (sdcard_ok)
        {
          if (createDir(SD_MMC, "/detection"))
          {
            File detectionFile =
                SD_MMC.open("/detection/detections_pir", FILE_APPEND);
            if (detectionFile)
            {
              detectionFile.write(
                  reinterpret_cast<const uint8_t *>(&liste_detection[0]),
                  sizeof(liste_detection[0]));
              detectionFile.close();
            }
          }
        }
      #endif

			reponse_mess_ASC(message_in, "OK");
    }
    if ((longueur_m == 6) && (message_in[2] == 'T') &&     // T9x
      (message_in[3] == '9') )   
    {
      uint8_t messag[] = "xlAAAx";
      messag[5] = message_in[4];
      messag[1] = 4;
      param_tx = 0;  // 0 = pas d'ack
			envoie_mess_bin(messag);
    }

    // --------- WWWWWWWWWWWWWWWWw  ----------------  Webcam
  #ifndef END_NODE
  
    if ((longueur_m == 7) && (message_in[2] == 'W') &&      // WLCA: recharge carte_capteurs
        (message_in[3] == 'L') && (message_in[4] == 'C') &&
        (message_in[5] == 'A'))
    {
      reponse_mess_ASC(message_in,
                       charger_carte_capteurs() ? "OK" : "ER");
    }

    if ((longueur_m >= 7) && (message_in[2] == 'W') &&
        (message_in[3] == 'L') && (message_in[4] == 'D'))  // WLDx Liste des detections
    {
      buffer_dmp[0] = '\0';
      uint8_t requested = 0;
      if (!Extract_numerique(message_in + 5, requested) ||
          (requested == 0) || (requested > 99))
      {
        snprintf(buffer_dmp, MAX_DUMP, "Erreur: nb attendu entre 1 et %i", NB_DETECT_PIR);
      }
      else
      {
        const uint8_t available =
            index_detection < NB_DETECT_PIR ? index_detection : NB_DETECT_PIR;
        const uint8_t rows =
            requested < available ? requested : available;

        if (rows == 0)
        {
          snprintf(buffer_dmp, MAX_DUMP, "Aucune detection disponible");
        }
        else
        {
          size_t offset = 0;

          for (uint8_t i = 0; i < rows; ++i)
          {
            char dateAscii[14];
            bool validTimestamp =
                time32_vers_date_ascii(liste_detection[i].time32,
                                       dateAscii, sizeof(dateAscii));
            uint8_t month = 0;
            if (validTimestamp)
            {
              month = static_cast<uint8_t>(
                  (dateAscii[2] - '0') * 10 + dateAscii[3] - '0');
              validTimestamp = (month >= 1) && (month <= 12);
            }

            char dateTime[24];
            if (validTimestamp)
            {
              snprintf(dateTime, sizeof(dateTime),
                       "%.2s/%s %.2s:%.2s:%.2s",
                       dateAscii + 4, LOG_MONTHS[month - 1], dateAscii + 7,
                       dateAscii + 9, dateAscii + 11);
            }
            else
            {
              snprintf(dateTime, sizeof(dateTime), "----");
            }

            const size_t remaining = MAX_DUMP - offset;
            const int written = snprintf(
                buffer_dmp + offset, remaining,
                "%s %c-",
                dateTime,
                static_cast<char>(liste_detection[i].source));
            if ((written < 0) || (static_cast<size_t>(written) >= remaining))
            {
              snprintf(buffer_dmp, MAX_DUMP,
                       "Erreur: reponse detections trop longue");
              break;
            }

            const uint8_t emetteur_detection = liste_detection[i].source;
            insertion_nom(buffer_dmp + offset + static_cast<size_t>(written),
                          emetteur_detection);
            const size_t longueur_ligne = strlen(buffer_dmp + offset);
            const size_t remaining_fin = MAX_DUMP - offset - longueur_ligne;
            const int written_fin = snprintf(
                buffer_dmp + offset + longueur_ligne, remaining_fin,
                " Nb:%u Img:%c%s",
                static_cast<unsigned>(liste_detection[i].nb_detect),
                static_cast<char>(liste_detection[i].code_fic),
                (i + 1 < rows) ? "\n" : "");
            if ((written_fin < 0) ||
                (static_cast<size_t>(written_fin) >= remaining_fin))
            {
              snprintf(buffer_dmp, MAX_DUMP,
                       "Erreur: reponse detections trop longue");
              break;
            }
            offset += longueur_ligne + static_cast<size_t>(written_fin);
          }
        }
      }
    }

    if ((longueur_m == 13) && (message_in[2] == 'W') &&
      (message_in[3] == 'D') && (message_in[4] == 'E'))   // WDEPMCxxxx 
      //  P:nb de détection  M:code_max_fichier(0:pas de fichier)  C:code(0:pas de fichier)
    {
      uint8_t nb_detect = message_in[5];
      uint8_t code_fic = message_in[6];
      uint8_t code_envoye = message_in[7];
      uint32_t time32;
      memcpy(&time32, &message_in[8], sizeof(time32));
      if (log_detail>=2) Serial.printf("detection Nb Pir:%i Code:%c Envoi:%c Time:%08X\n\r", 
        nb_detect, code_fic, code_envoye, time32);

      // ajout au tableau des détections, fifo
      const uint8_t lastIndex =
          index_detection < NB_DETECT_PIR ? index_detection : NB_DETECT_PIR - 1;
      for (uint8_t i = lastIndex; i > 0; --i)
        liste_detection[i] = liste_detection[i - 1];

      liste_detection[0].time32 = time32;
      liste_detection[0].source = emetteur;
      liste_detection[0].nb_detect = nb_detect;
      liste_detection[0].code_fic = code_fic;
      if (index_detection < NB_DETECT_PIR)
        ++index_detection;
      else
        index_detection = NB_DETECT_PIR;

      // enregistrement sur carte SD
      #ifdef SDCARD
        if (sdcard_ok)
        {
          if (createDir(SD_MMC, "/detection"))
          {
            File detectionFile =
                SD_MMC.open("/detection/detections_pir", FILE_APPEND);
            if (detectionFile)
            {
              detectionFile.write(
                  reinterpret_cast<const uint8_t *>(&liste_detection[0]),
                  sizeof(liste_detection[0]));
              detectionFile.close();
            }
          }
        }
      #endif

      // envoi message Telegram
      //if (code_envoye=='0')  //  pas de fichier image, on envoie le message immédiatement
      //{
        uint8_t flag_envoi = limite_nb_msg_telegram(emetteur);
        if (!flag_envoi)
        {
          char message[96];
          snprintf(message, sizeof(message), "Detection Catalane : %c-", emetteur);
          insertion_nom(message + 23, emetteur);
          size_t lg_message = strlen(message);
          snprintf(message + lg_message, sizeof(message) - lg_message, " Nb detect:%i Video:%c%c",
                   nb_detect, code_fic, code_envoye);
          sendMsgToTelegram( message);
          if (log_detail>=3) Serial.printf("%s", message);
        }
        else if (log_detail>=3) Serial.printf("limite atteinte");
      /*}
      else
      {  // on attend de recevoir le fichier image pour envoyer le message
        Serial.println("Attente reception fichier");
        ajouter_attente_image_telegram(emetteur, nb_detect, code_fic,
                                      code_envoye, time32);
      }*/
    }
  #endif
}



// type5 : reception message ACTION par uart ou par page web
uint8_t requete_action_appli(const char *reg, uint16_t data)
{
  uint8_t res=1;


  if (strcmp(reg, "Pho") == 0)
    {
      res=0;
      battery_level = 0;  // permet de ne pas encoder en lpc la photo et de ne pas l'envoyer au serveur
      systeme_eve_t evt = { EVENT_PRISE_PHOTO, 0 };  // Exemple : donnée = 123
      BaseType_t xres = xQueueSend(eventQueue, &evt, (TickType_t)(10 / portTICK_PERIOD_MS));
      if (xres != pdTRUE)
      {
        if (erreur_queue<5) num_err_queue[erreur_queue]=3;
        erreur_queue++;
      }
      strcpy(buffer_dmp, "Ok photo");
    }

  if (strcmp(reg, "Vid") == 0)
    {
      res=0;
      code_nb_images = nbIm_to_code(cap_nb_images);
      systeme_eve_t evt = { EVENT_PRISE_VIDEO, 0 };  // Exemple : donnée = 123
      BaseType_t xres = xQueueSend(eventQueue, &evt, (TickType_t)(10 / portTICK_PERIOD_MS));
      if (xres != pdTRUE)
      {
        if (erreur_queue<5) num_err_queue[erreur_queue]=3;
        erreur_queue++;
      }
      strcpy(buffer_dmp, "Ok debut video");
    }

  if (strcmp(reg, "Tel") == 0)
  {
    #ifdef TELEGRAM
      sendMsgToTelegram("Test Catalane : ");
    #endif
  }

  if (strcmp(reg, "Tin") == 0)
    {
      res=0;
      float humid;
      uint8_t Tint_erreur = lecture_Tint(&Tint, &humid);
      Serial.println(Tint_erreur);
      Serial.println(Tint);
      Serial.println(humid);
    }


  return res;
}


// erreur :0:ok  sinon erreur 2 à 7
uint8_t lecture_Tint(float *mesure, float*humid)
{
  uint8_t Tint_erreur = 7;
  float valeur = 20;
  float valeur2 = 50;

  #ifdef Temp_int_DHT22
    //dht[0].begin();

    if (digitalRead(PIN_Tint22) == HIGH || digitalRead(PIN_Tint22) == LOW)
    {
      valeur =  dht[0].readTemperature();
      if (isnan(valeur))
      {
        valeur = 20.0;
        Tint_erreur = 6;
        Serial.println("---DHT:non numérique");
      }
      else
      {
        Tint_erreur=0;
      }
    }
    else
      Serial.println("---DHT:signal non stable!");
  #endif

  #ifdef Temp_int_HDC1080
    valeur = hdc1080.readTemperature();
    if (isnan(valeur)) {
      valeur = 20.0;
      Tint_erreur = 4;
    } else {
      Tint_erreur=0;
    }
    if (log_detail>=3) Serial.printf("lecture Tint : %.2f Humid:%.2f Tint_erreur:%i\n\r", valeur, valeur2, Tint_erreur);
  #endif

  #ifdef Temp_int_DS18B20
    valeur = ds.getTemperature();
    Tint_erreur=0;
  #endif

  if (valeur > 50) Tint_erreur = 2;
  if (valeur < -20) Tint_erreur = 3;
  if (Tint_erreur) {
    valeur = 20.0;
    valeur2 = 50.0;
  }
  *mesure = valeur;
  *humid = valeur2;
  return Tint_erreur;
}



//mesure temperature exterieure
uint8_t lecture_Text(float *mesure) {
  uint8_t Text_erreur = 0;
  int16_t Val_Text = 1600;
  float valeur;

  #ifdef MODBUS
    Text_erreur = read_modbus(2, &Val_Text);  // registre 1-2-3 pour temp exterieure
    valeur = (float)Val_Text / 10;
  #else
    valeur = 18.0;

    /*#ifndef DEBUG_SANS_Sonde_Ext
        Val_Text = analogRead( PIN_Text );  // 0 à 4096
        //Serial.println(Val_Text);
      #endif*/
    // calibration
    // Text1:100(10°C) Text1Val:500
    // Text2:200(20°C) Text2Val:2000
    //valeur = ((float)(Text1Val-Val_Text)/(Text1Val-Text2Val)*(Text2-Text1) + Text1)/10;

    /*float Vmesure = ((float)Val_Text / resolutionADC) * 3.66;
      float Rntc = 15000 * Vmesure / (3.3 - Vmesure);  // Calcul de la résistance de la thermistance
      float T_kelvin = 1.0 / ((1.0 / 298.15) + (1.0 / TBeta) * log(Rntc / Therm0));    // Calcul de la température en Kelvin
      valeur = T_kelvin - 273.15;    // Conversion en °C */
    //Serial.printf("val_text:%i vmesure:%.3f rntc:%.0f T_kelvin:%.1f valeur:%.1f\n", Val_Text, Vmesure, Rntc, T_kelvin, valeur);
  #endif

  if ((valeur < -30.0) || (valeur > 60.0)) Text_erreur = 1;
  if (!Val_Text) Text_erreur = 2;

  *mesure = valeur;
  return Text_erreur;
}



uint8_t fetch_internet_temp() {

  uint8_t res=1;

  // 1. Vérifier si le réseau est disponible avant de commencer
  if (WiFi.status() != WL_CONNECTED) {
    // Si vous utilisez l'Ethernet, remplacez par le test approprié
    return res;
  }

  HTTPClient http;

  // 2. Définir un timeout court (2000ms au lieu des 5-10s par défaut)
  http.setTimeout(2000);

  char url[150];  // assez grand pour contenir toute l'URL
  sprintf(url, "http://api.open-meteo.com/v1/forecast?latitude=%s&longitude=%s&current=temperature_2m", latitude, longitude);


  if (http.begin(url)) {
    int httpCode = http.GET();
    if (httpCode == 200) {
      String payload = http.getString();
      DynamicJsonDocument doc(512);
      DeserializationError error = deserializeJson(doc, payload);

      if (!error) {
        float temp = doc["current"]["temperature_2m"] | NAN;
        if (!isnan(temp) && temp > -50.0 && temp < 60.0)
        {
          res = 0;
          Text = temp;
          //Serial.printf("Météo Garches : %.1f°C\n", Text);
          uint32_t mil = millis();
          if (mil - last_remote_Text_time > 35*60*1000) // le precedent message est vieux de plus de 35 minutes
            err_Text++;
          last_remote_Text_time = mil;
          cpt24_Text++;
          tempE_moy24h += Text;
        }
      } else {
        Serial.printf("Erreur parsing JSON Météo : %s\n\r", error.c_str());
      }
    } else {
      Serial.printf("Erreur HTTP Météo (%d) : %s\n\r", httpCode, http.errorToString(httpCode).c_str());
    }
    http.end();
  }
  return res;
}

void event_mesure_temp()  // toutes les 15 minutes
{
  uint8_t i;

  // Récupération de la température extérieure par internet
  fetch_internet_temp();


  compteur_graph++;
  if (compteur_graph >= skip_graph)  // 1 valeur sur x
  {
    compteur_graph = 0;
    for (i = NB_Val_Graph - 1; i; i--) {
      graphique[i][0] = graphique[i - 1][0];
      graphique[i][1] = graphique[i - 1][1];
      graphique[i][2] = graphique[i - 1][2];
    }
    graphique[0][0] = round(Tint * 10);
    graphique[0][1] = round(Text * 10);

    graphique[0][2] = 0;  // 14:arret 16:marche
  }

    // cout moyen
}




float readBatteryVoltage() {
  // Lecture ADC (0-4095) sur PIN_Vbatt
  // Sur ESP32 DevKit V1, l'ADC est calibré par défaut

  /*int raw = analogRead(PIN_Vbatt);
  // Conversion:
  // raw / 4095.0 * 3.3V (tension ref approx) * 2 (pont diviseur) * 1.1 (facteur corection empirique souvent nécessaire sur ESP32)
  float voltage = (raw / 4095.0) * 3.3 * 2.5; */
  float voltage = 4.1; // Tension en dur pour les CPU qui n'ont pas de pin batterie
  return voltage;
}




void traitement_espnow_recv(EspNowRecvMsg_t &recv) {
  St_Message_t &msg = recv.msg;
  int len = recv.len;
  uint8_t *src_addr = recv.src_addr;

  // 🔍 DIAGNOSTIC: Afficher infos de réception
  if (log_detail >=1)  Serial.println("\n========== RECEPTION ESP-NOW ==========");
  if (log_detail>=3)
  {
    Serial.printf("   Adresse MAC source: ");
    for (int i = 0; i < 6; i++) {
      Serial.printf("%02X", src_addr[i]);
      if (i < 5) Serial.print(":");
    }
    Serial.println();
  }

  // Afficher le canal WiFi actuel
  uint8_t current_channel;
  wifi_second_chan_t second;
  esp_wifi_get_channel(&current_channel, &second);
  if (log_detail>=4) Serial.printf("   Canal WiFi actuel: %d\n\r", current_channel);
  if (log_detail>=3)Serial.printf("   Taille recue: %d octets\n\r", len);

  if ((len < 5) || (len > sizeof(St_Message_t)) ||
     (msg.longueur < 4) || (msg.longueur > MAX_PAYLOAD + 4) ||
      (len != static_cast<int>(msg.longueur))) 
  {
    Serial.println("[ESP-NOW RX] Message_Struct invalide");
    return;
  }

  if (log_detail>=1)
  {
    Serial.printf("   Donnees recues: ");
    for (uint8_t i = 0; i < len; i++) Serial.printf("%02X ", ((uint8_t*)&msg.msg)[i]);
    Serial.println();
  }

  const uint8_t emetteur = static_cast<uint8_t>(msg.msg[1]) & 0x7F;
  uint8_t node = 0;
  uint8_t res = conversion_node(emetteur, &node);
  if (res != 1)
  {
    if (res) // 2 : node créé : ajout adresse mac
    {
      memcpy(Node[node].mac_node, src_addr, sizeof(Node[node].mac_node));
      if (log_detail >= 2)
        Serial.printf("[ESP-NOW RX] MAC memorisee pour node %c\n\r", emetteur);
    }
    else
    {
      // 0 node trouvé : vérification que c'est la même adresse mac
      bool macConnue = false;
      for (uint8_t i = 0; i < sizeof(Node[node].mac_node); ++i)
      {
        if (Node[node].mac_node[i] != 0)
        {
          macConnue = true;
          break;
        }
      }

      if (!macConnue)
      {
        memcpy(Node[node].mac_node, src_addr, sizeof(Node[node].mac_node));
        if (log_detail >= 2)
          Serial.printf("[ESP-NOW RX] MAC memorisee ok pour node %c\n\r", emetteur);
      }
      else if (memcmp(Node[node].mac_node, src_addr, sizeof(Node[node].mac_node)) != 0)
      {
        Serial.printf("[ESP-NOW RX] MAC differente node %c => remplacement \n\r", emetteur);
        memcpy(Node[node].mac_node, src_addr, sizeof(Node[node].mac_node));
      }
    }

    traitement_rx(msg);
  }
}

uint8_t enreg_valeur()
{

  //Serial.printf("Envoi AAA cpt_nb_val:%d\n\r", cpt_nb_val);
  if (!esp_now_actif) return 0;

  if (cpt_nb_val >= NB_VAL_TAB) cpt_nb_val = 0;
  valTemp[cpt_nb_val] = (uint16_t)((Tint+40) * 100);
  valHum[cpt_nb_val] = (uint16_t)(Humid * 100);
  valTick[cpt_nb_val] = Tick_6s; // chaque 6 secondes

  cpt_nb_val++;
  uint8_t envoi=0;

  if (cpt_nb_val >= Capt_nb_val_max) envoi=1;
  if (freq_envoi)  // si frequence fixe periodique : envoi si temps total dépassé
  {
    if ((Tick_6s - envoi_6s_prec)*10 >= Capt_tps_total_max) envoi=1;
  }

  if (envoi)
  {
    //Serial.printf("Envoi BBB %d valeurs Temp-HR-Ecart\n\r", cpt_nb_val);
    /*Message_Struct message;

    message.destinataire = SERVER_ADD | 0x80;  // 0x80 = message hexa
    message.emetteur = My_Address;
    message.statut = 0b01;  // mode veille
    if (My_statut == 3)  message.statut = 0b11; // mode actif
    num_sequentiel++;
    message.num_seq = num_sequentiel;
    message.code = 'C';
    message.code2 = 'T';

    message.payload[0] = cpt_nb_val;

    uint8_t pos = 1;
    for (uint8_t cpt = 0; cpt < cpt_nb_val; cpt++)
    {
      message.payload[pos++] = (uint8_t) valTick[cpt];
      message.payload[pos++] = (uint8_t) (valTick[cpt] >> 8);
      message.payload[pos++] = valTick[cpt] >> 16;
      payloadWrite(message.payload, pos, valTemp[cpt]);
      payloadWrite(message.payload, pos, valHum[cpt]);
      if (log_detail>=4)  Serial.printf("   %.2f°C %.2f%% %d min\n\r", valTemp[cpt]/100.0-40, valHum[cpt]/100.0, valTick[cpt]/10);
    }
    // Taille réelle du message envoyé
    message.longueur = 4 + pos;

    uint8_t result = envoi_data(message, 0);   // envoi périodique des valeurs à la gateway


    if (result == ESP_OK) {
        if (log_detail>=1) Serial.printf("✅ %d valeurs Tick-Temp-HR envoyées\n\r",  message.payload[0]);
        for (uint8_t cpt = 0; cpt < message.payload[0]; cpt++)
        {
          if (log_detail>=1) Serial.printf("Time: %d min   %.2f°C %.2f%%\n\r", valTick[cpt]/10, valTemp[cpt]/100.0-40, valHum[cpt]/100.0);
        }
        cpt_nb_val=0;
        envoi_6s_prec = Tick_6s;  // mettre à jour le temps du dernier envoi
    } else {
        Serial.printf("❌ Erreur envoi ESP-NOW : %d\n\r", result);
        if (log_detail>=4)
        {
          //activation_writelog();
          //writeLog('E', 8, valTemp[0]/10,  valHum[0]/10, "Esp_now");
        }
        cpt_nb_val=0;
        envoi_6s_prec = Tick_6s;  // mettre à jour le temps du dernier envoi
        return 1;
    }
    return 0;*/
  }
  return 0;
}

uint8_t envoi_valeur_instant(float Tint, float Humid, float HA, float vbatt)
{
  if (!esp_now_actif) return 0;

  /*Message_Struct message;

  message.destinataire = SERVER_ADD | 0x80;  // 0x80 = message hexa
  message.emetteur = My_Address;
  message.statut = 0b01;  // mode veille
  if (My_statut == 3)  message.statut = 0b11; // mode actif
  num_sequentiel++;
  message.num_seq = num_sequentiel;
  message.code = 'C';
  message.code2 = 'I';

  uint8_t pos = 0;
  payloadWrite(message.payload, pos, (uint16_t)((Tint+40) * 100));
  payloadWrite(message.payload, pos, (uint16_t)(Humid * 100));
  payloadWrite(message.payload, pos, (uint16_t)(HA * 100));
  payloadWrite(message.payload, pos, (uint16_t)(vbatt * 100));

  // Taille réelle du message envoyé
  message.longueur = 4 + pos;

  if (log_detail>=4) Serial.printf("Message statut avant envoi: %u\n\r", message.statut);

  uint8_t result = envoi_data(message, 0);   // envoi valeurs instantanées à la gateway*/
  return 0;
}


void envoi_temp_hygro()
{
  #ifdef ENVOI_TEMP_HYGRO
      lecture_Tint(&Tint, &Humid);
    if (log_detail>=2) Serial.printf("milli H2: %lu\n\r", millis());

    float HA = absoluteHumidity(Tint, Humid);
    float vbatt = readBatteryVoltage();
    if (log_detail>=2) Serial.printf("Temp int:%.2f Humid:%.2f HA:%.2f VBatt:%.2f\n\r", Tint, Humid, HA, vbatt);
    envoi_valeur_instant(Tint, Humid, HA, vbatt);
  #endif
}

// Lit /capteurs/ sur la SD et remplit Capt[] avec les fichiers Capteur_X trouvés.
// Les entrées sont triées par date de dernière modification décroissante (plus récent en premier),
// puis numérotées avec ordre=100, 101, ...
void init_capt_from_sd()
{
  #if defined(SDCARD) && !defined(END_NODE)
    charger_carte_capteurs();
  #endif

  // init tableau
   for (uint8_t i = 0; i < NB_NODES; i++) {
    Node[i].actif  = 1;  // inactif
   }
  // Structures temporaires pour trier par date (date desc = plus récent d'abord)
  struct CaptEntry {
    uint8_t adresse;
    time_t  last_write;
  };
  CaptEntry entries[NB_NODES];
  uint8_t count = 0;

  memset(Node, 0, sizeof(Node));

  File dir = SD_MMC.open("/capteurs");
  if (!dir || !dir.isDirectory()) {
    Serial.println("init_capt_from_sd: répertoire /capteurs introuvable");
    return;
  }

  File entry = dir.openNextFile();
  while (entry && count < NB_NODES) {
    if (!entry.isDirectory()) {
      const char *name = entry.name();
      // Cherche le pattern "Capteur_X" (X = 1 caractère alphanumérique)
      const char *prefix = "Capteur_";
      const char *p = strstr(name, prefix);
      if (p) {
        char addrChar = p[strlen(prefix)];
        // Le nom de fichier peut avoir une extension — on vérifie que c'est bien le bon motif
        char next = p[strlen(prefix) + 1];
        if (addrChar != '\0' && (next == '\0' || next == '.')) {
          entries[count].adresse    = (uint8_t)addrChar;
          entries[count].last_write = (time_t)entry.getLastWrite();
          count++;
        }
      }
    }
    entry.close();
    entry = dir.openNextFile();
  }
  dir.close();
  if (log_detail>=2)Serial.printf("init_capt_from_sd: %d capteurs trouves sur la SD\n\r", count);

  // Tri à bulles décroissant sur last_write (plus récent = ordre le plus bas)
  for (uint8_t i = 0; i < count; i++) {
    for (uint8_t j = i + 1; j < count; j++) {
      if (entries[j].last_write > entries[i].last_write) {
        CaptEntry tmp = entries[i];
        entries[i]    = entries[j];
        entries[j]    = tmp;
      }
    }
  }

  // Remplissage de Capt[]
  for (uint8_t i = 0; i < count; i++) {
    Node[i].Add_node   = entries[i].adresse;
    Node[i].type_node = 1; // 1=camera
    Node[i].actif     = 2; // actif
    Node[i].ordre     = 100 + i;

    // Lecture du nom en NVS : clé "nc_X" (X = adresse du capteur)
    char nvs_key[5];
    snprintf(nvs_key, sizeof(nvs_key), "nc_%c", (char)entries[i].adresse);
    String nom = preferences_nvs.getString(nvs_key, "");
    if (nom.length() > 0) {
      strncpy((char*)Node[i].nom_capt, nom.c_str(), sizeof(Node[i].nom_capt) - 1);
      Node[i].nom_capt[sizeof(Node[i].nom_capt) - 1] = '\0';
    } else {
      // Nom par défaut si absent du NVS
      snprintf((char*)Node[i].nom_capt, sizeof(Node[i].nom_capt), "Capt_%c", (char)entries[i].adresse);
    }
  }

  if (log_detail>=1) Serial.printf("init_capt_from_sd: %d capteurs charges\n\r", count);
}
