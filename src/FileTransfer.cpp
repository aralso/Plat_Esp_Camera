#include <Arduino.h>
#include <ctype.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include <esp_crt_bundle.h>
#include <esp_http_client.h>

#include "variables.h"
#include "SDMMC.h"

char tel_token1[11];
char tel_token2[36];
char chat_id[21];

// en SF12 : Transfert d'un fichier de 1060octets en 72 secondes (12 chunks) = 15 oct/sec
// en SF7 : 470 oct/s

namespace {

// Les paquets de donnees transportent un sequenceur 16 bits et au plus
// kChunkSize octets utiles; la fenetre limite les chunks gardes en RAM.
static const uint8_t kChunkSize = 100;
static const uint8_t kWindowSize = 3;
static const uint8_t kTxWindowSize = 2;
static const uint8_t kMaxAttempts = 2;
static const uint32_t kAckTimeoutMs = 25000;
static const uint32_t kFinalCommitPollIntervalMs = 1000;
static const uint32_t kStartAckTimeoutMs = 10000;
static const uint32_t kHeaderAppAckTimeoutMs = 20000;
static const uint32_t kRxChunkInactivityTimeoutMs = 30000;
static const uint32_t kMinimumSendGapMs = 20;
#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
static const uint32_t kLocalAckTimeoutMs = 1000;
#endif
static const uint32_t kMaxFileSize = 65535UL * kChunkSize;
static const uint8_t kMaxBasename = 63;
static const char kDestination = 'B';

// ACK applicatif renvoye par le correspondant, avec le numero de sequence.
struct TransferAck {
  uint16_t sequence;
  uint8_t code;
};

#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
// ACK local du STM32: R confirme la radio, K/N concernent le routage UART.
struct LocalTransferAck {
  uint16_t sequence;
  uint8_t packetCode;
  uint8_t status;
};
#endif

// Etat d'un chunk emis, conserve jusqu'a son ACK applicatif ou son echec.
struct TxChunk {
  bool used;
  bool sent;
  uint8_t status;
  uint8_t attempts;
  uint8_t code;
  uint16_t sequence;
  uint8_t length;
  uint32_t lastSent;
  uint8_t data[kChunkSize];
};

// Slot de reception; l'indice du tableau est sequence modulo la fenetre.
struct RxChunk {
  bool used;
  uint16_t sequence;
  uint8_t code;
  uint8_t length;
  uint8_t data[kChunkSize];
};

static QueueHandle_t txAckQueue = NULL;
#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
static QueueHandle_t txLocalAckQueue = NULL;
#endif
static QueueHandle_t rxWakeQueue = NULL;
static SemaphoreHandle_t rxMutex = NULL;
static TaskHandle_t rxWriterTask = NULL;
static bool txRunning = false;
static bool txCancelRequested = false;
static char txRequestedPath[80] = {};
static portMUX_TYPE txCommitMux = portMUX_INITIALIZER_UNLOCKED;
static uint16_t txFinalSequence = 0;
static bool txCommitReceived = false;

static bool txCancellationRequested()
{
  portENTER_CRITICAL(&txCommitMux);
  const bool requested = txCancelRequested;
  portEXIT_CRITICAL(&txCommitMux);
  return requested;
}

static bool requestTxCancellation()
{
  portENTER_CRITICAL(&txCommitMux);
  const bool active = txRunning;
  if (active)
    txCancelRequested = true;
  portEXIT_CRITICAL(&txCommitMux);
  return active;
}

// L'ecriture SD peut etre asynchrone; ces champs protegent son cycle de vie.
static bool rxActive = false;
static bool rxFinalizing = false;
static bool rxAbortRequested = false;
static bool rxWriterBusy = false;
static uint8_t rxSource = 0;
static uint16_t rxExpectedSequence = 1;
static uint16_t rxFinalSequence = 0;
static uint32_t rxExpectedSize = 0;
static uint32_t rxWrittenSize = 0;
static uint32_t rxLastHeaderAt = 0;
static uint32_t rxLastChunkAt = 0;
static uint32_t rxSequenceRetransmissions = 0;
static char rxBasename[kMaxBasename + 1] = {};
static char rxTargetPath[80] = {};
static char rxTemporaryPath[96] = {};
static File rxFile;
static RxChunk rxChunks[kWindowSize] = {};
static bool rxCompleted = false;
static uint8_t rxCompletedSource = 0;
static uint16_t rxCompletedFinalSequence = 0;

enum RxAbortResult : uint8_t
{
  RX_ABORT_NOT_NEEDED,
  RX_ABORT_COMPLETED,
  RX_ABORT_FAILED
};

static RxAbortResult abandonRxTransfer(bool onlyIfInactive,
                                       int16_t expectedSource = -1)
{
  for (;;)
  {
    if (rxMutex == NULL ||
        xSemaphoreTake(rxMutex, portMAX_DELAY) != pdTRUE)
      return RX_ABORT_FAILED;

    if (!rxActive)
    {
      xSemaphoreGive(rxMutex);
      return RX_ABORT_NOT_NEEDED;
    }
    if (expectedSource >= 0 &&
        rxSource != static_cast<uint8_t>(expectedSource))
    {
      xSemaphoreGive(rxMutex);
      return RX_ABORT_NOT_NEEDED;
    }

    if (onlyIfInactive &&
        (rxFinalizing || rxAbortRequested ||
         (uint32_t)(millis() - rxLastChunkAt) <
             kRxChunkInactivityTimeoutMs))
    {
      xSemaphoreGive(rxMutex);
      return RX_ABORT_NOT_NEEDED;
    }

    if (rxFinalizing)
    {
      xSemaphoreGive(rxMutex);
      if (onlyIfInactive)
        return RX_ABORT_NOT_NEEDED;
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    rxAbortRequested = true;
    if (rxWriterBusy)
    {
      xSemaphoreGive(rxMutex);
      vTaskDelay(pdMS_TO_TICKS(1));
      continue;
    }

    rxFinalizing = true;
    char temporaryPath[sizeof(rxTemporaryPath)] = {};
    strncpy(temporaryPath, rxTemporaryPath, sizeof(temporaryPath) - 1);
    xSemaphoreGive(rxMutex);

    rxFile.close();
    bool temporaryRemoved = true;
    if (temporaryPath[0] != '\0' && SD_MMC.exists(temporaryPath) &&
        !SD_MMC.remove(temporaryPath))
    {
      Serial.printf("[LORA FILE] Suppression du transfert incomplet impossible: %s\n\r",
                    temporaryPath);
      temporaryRemoved = false;
    }

    if (xSemaphoreTake(rxMutex, portMAX_DELAY) != pdTRUE)
      return RX_ABORT_FAILED;

    if (!temporaryRemoved)
    {
      rxFinalizing = false;
      xSemaphoreGive(rxMutex);
      return RX_ABORT_FAILED;
    }

    rxActive = false;
    rxFinalizing = false;
    rxAbortRequested = false;
    rxWriterBusy = false;
    rxSource = 0;
    rxExpectedSequence = 1;
    rxFinalSequence = 0;
    rxExpectedSize = 0;
    rxWrittenSize = 0;
    rxLastHeaderAt = 0;
    rxLastChunkAt = 0;
    rxSequenceRetransmissions = 0;
    rxBasename[0] = '\0';
    rxTargetPath[0] = '\0';
    rxTemporaryPath[0] = '\0';
    rxCompleted = false;
    rxCompletedSource = 0;
    rxCompletedFinalSequence = 0;
    for (uint8_t i = 0; i < kWindowSize; ++i)
      rxChunks[i].used = false;
    xSemaphoreGive(rxMutex);

    Serial.printf("[LORA FILE] Transfert precedent abandonne, temporaire supprime: %s\n\r",
                  temporaryPath);
    return RX_ABORT_COMPLETED;
  }
}

static bool safeBasename(const char *name, size_t length)
{
  if ((name == NULL) || (length == 0) || (length > kMaxBasename))
    return false;
  // Le nom reste un simple composant de chemin, jamais un chemin fourni par l'emetteur.
  if ((length == 1 && name[0] == '.') ||
      (length == 2 && name[0] == '.' && name[1] == '.'))
    return false;

  for (size_t i = 0; i < length; ++i)
  {
    const unsigned char c = static_cast<unsigned char>(name[i]);
    if (!(isalnum(c) || c == '.' || c == '_' || c == '-'))
      return false;
  }
  return true;
}

static bool captureDateDirectories(const char *basename, char *yearPath,
                                   size_t yearPathSize, char *monthPath,
                                   size_t monthPathSize)
{
  // Les dossiers sont derives du nom horodate (C?YYMMDD-...), pas du chemin radio.
  if ((basename == NULL) || (strlen(basename) < 10) ||
      basename[0] != 'C' || basename[2] != '-' || basename[9] != '-' ||
      !isalnum(static_cast<unsigned char>(basename[1])))
    return false;

  for (uint8_t i = 3; i <= 8; ++i)
    if (!isdigit(static_cast<unsigned char>(basename[i])))
      return false;

  // Les positions 3-4 donnent l'annee et 5-6 le mois du nom capture.
  const uint8_t month =
      static_cast<uint8_t>((basename[5] - '0') * 10 + basename[6] - '0');
  if (month < 1 || month > 12)
    return false;

  const int yearLength =
      snprintf(yearPath, yearPathSize, "/20%c%c", basename[3], basename[4]);
  const int monthLength =
      snprintf(monthPath, monthPathSize, "%s/%c%c",
               yearPath, basename[5], basename[6]);
  return yearLength > 0 && static_cast<size_t>(yearLength) < yearPathSize &&
         monthLength > 0 && static_cast<size_t>(monthLength) < monthPathSize;
}

static uint32_t transferSegmentCount(uint32_t size)
{
  // Division arrondie vers le haut: le dernier segment peut etre incomplet.
  return size / kChunkSize + (size % kChunkSize != 0);
}

static uint8_t transferAckEmitter()
{
  // Le destinataire identifie l'emetteur logique, qui depend du routage choisi.
#ifndef END_NODE
  return static_cast<uint8_t>(My_Address | 0x80);
#elif defined(ESP32_ATTACHED_TO_STM32)
  return UART_ADDRESS_ESP;
#else
  return My_Address & 0x7F;
#endif
}

static uint8_t sendTransferReply(uint8_t destination, uint8_t code,
                                 uint16_t sequence)
{
  // Une reponse applicative est une trame Y avec code et sequence, pas l'ACK radio.
  uint8_t message[MSG_SIZE] = {};
  message[0] = static_cast<char>(destination & 0x7F);
  message[1] = 4;
  message[2] = 'Y';
  message[3] = static_cast<char>(code);
  message[4] = static_cast<char>(sequence >> 8);
  message[5] = static_cast<char>(sequence & 0xFF);

  const uint8_t emitter = transferAckEmitter();
  const uint8_t result = envoie_mess_bin_source(message, emitter);
  if (result != 0)
    Serial.printf("[LORA FILE] Echec envoi %c seq=%u vers %c\n\r",
                  code, sequence, destination);
  else if (log_detail >= 4)
    Serial.printf("[LORA FILE] Reponse %c seq=%u envoyee vers %c (emetteur 0x%02X)\n\r",
                  code, sequence, destination, emitter);
  return result;
}

static uint8_t sendTransferPacket(uint8_t destination, uint8_t code,
                                 uint16_t sequence, const uint8_t *body,
                                 uint8_t bodyLength)
{
  // Deux octets d'enveloppe precedes du type Y, du code et de la sequence.
  // Le retour 0 signifie accepte localement; l'ACK LoRa/applicatif arrive ensuite.
  const uint8_t payloadLength = static_cast<uint8_t>(4 + bodyLength);
  if ((bodyLength != 0 && body == NULL) ||
      (payloadLength + 2 > MSG_SIZE))
    return 1;

  uint8_t message[MSG_SIZE];
  message[0] = static_cast<char>(destination & 0x7F);
  message[1] = static_cast<char>(payloadLength);
  message[2] = 'Y';
  message[3] = static_cast<char>(code);
  message[4] = static_cast<char>(sequence >> 8);
  message[5] = static_cast<char>(sequence & 0xFF);
  if (bodyLength != 0)
    memcpy(&message[6], body, bodyLength);

#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
  // L'ESP attend d'abord l'acceptation UART du STM32; R ne vaut pas ACK applicatif.
  const uint8_t sendResult = envoie_mess_bin(message);
  if (sendResult != 0)
    return sendResult;

  const uint32_t started = millis();
  while ((uint32_t)(millis() - started) < kLocalAckTimeoutMs)
  {
    LocalTransferAck ack;
    if (xQueueReceive(txLocalAckQueue, &ack, pdMS_TO_TICKS(100)) != pdTRUE)
      continue;
    if (ack.sequence != sequence || ack.packetCode != code)
      continue;
    if (ack.status == 'R')
      continue;
    return ack.status == 'K' ? 0 : 1;
  }
  return 1;
#else
  return envoie_mess_bin(message);
#endif
}

static bool ensureTxAckQueue()
{
  // Les deux files separent les retours du STM32 de ceux du correspondant LoRa.
  if (txAckQueue == NULL)
    txAckQueue = xQueueCreate(12, sizeof(TransferAck));
#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
  if (txLocalAckQueue == NULL)
    txLocalAckQueue = xQueueCreate(12, sizeof(LocalTransferAck));
  return txAckQueue != NULL && txLocalAckQueue != NULL;
#else
  return txAckQueue != NULL;
#endif
}

#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
static bool waitForHeaderRadioAck()
{
  const uint32_t started = millis();
  while ((uint32_t)(millis() - started) < kStartAckTimeoutMs)
  {
    if (txCancellationRequested())
      return false;
    LocalTransferAck ack;
    if (xQueueReceive(txLocalAckQueue, &ack, pdMS_TO_TICKS(100)) != pdTRUE)
      continue;
    if (ack.packetCode != 'A' || ack.sequence != 0)
      continue;
    if (ack.status == 'R')
      return true;
    if (ack.status == 'N')
      return false;
  }
  return false;
}

static uint8_t waitForHeaderAppAck()
{
  const uint32_t started = millis();
  while ((uint32_t)(millis() - started) < kHeaderAppAckTimeoutMs)
  {
    if (txCancellationRequested())
      return 'X';
    TransferAck ack;
    if (xQueueReceive(txAckQueue, &ack, pdMS_TO_TICKS(100)) != pdTRUE ||
        ack.sequence != 0)
      continue;
    if (ack.code == 'K' || ack.code == 'N' || ack.code == 'E')
      return ack.code;
  }
  return 0;
}
#endif

static bool ensureRxWriter()
{
  // Une seule tache consomme les chunks dans l'ordre et effectue les acces SD.
  if (rxMutex == NULL)
    rxMutex = xSemaphoreCreateMutex();
  if (rxWakeQueue == NULL)
    rxWakeQueue = xQueueCreate(1, sizeof(uint8_t));
  if ((rxMutex == NULL) || (rxWakeQueue == NULL))
    return false;

  if (rxWriterTask == NULL &&
      xTaskCreate([](void *parameter) {
        (void)parameter;
        uint8_t wake = 0;
        for (;;)
        {
          // Un reveil peut couvrir plusieurs chunks: vider les slots consecutifs.
          if (xQueueReceive(rxWakeQueue, &wake,
                            pdMS_TO_TICKS(1000)) != pdTRUE)
          {
            bool timedOut = false;
            if (xSemaphoreTake(rxMutex, portMAX_DELAY) == pdTRUE)
            {
              timedOut = rxActive && !rxFinalizing && !rxAbortRequested &&
                  (uint32_t)(millis() - rxLastChunkAt) >=
                      kRxChunkInactivityTimeoutMs;
              xSemaphoreGive(rxMutex);
            }
            if (timedOut)
            {
              Serial.println("[LORA FILE] Timeout: aucun paquet du transfert recu depuis 30 s");
              if (abandonRxTransfer(true) == RX_ABORT_FAILED)
                Serial.println("[LORA FILE] Echec abandon du transfert apres timeout");
            }
            continue;
          }
          for (;;)
          {
            RxChunk chunk = {};
            bool haveChunk = false;
            bool finalChunk = false;
            uint8_t source = 0;
            uint16_t sequence = 0;

            if (xSemaphoreTake(rxMutex, portMAX_DELAY) != pdTRUE)
              break;
            // La lecture du slot est protegee; l'ecriture SD se fait hors mutex.
            if (rxActive && !rxFinalizing && !rxAbortRequested)
            {
              // Le writer ne saute jamais un trou: seul le prochain numero est consommable.
              RxChunk &slot = rxChunks[rxExpectedSequence % kWindowSize];
              if (slot.used && slot.sequence == rxExpectedSequence)
              {
                // Copie locale avant de liberer le mutex, pour ne pas bloquer les receptions SD.
                chunk = slot;
                haveChunk = true;
                source = rxSource;
                sequence = slot.sequence;
                rxWriterBusy = true;
              }
            }
            xSemaphoreGive(rxMutex);
            if (!haveChunk)
              break;

            const size_t written = rxFile.write(chunk.data, chunk.length);
            if (written != chunk.length)
            {
              // Une ecriture partielle invalide le temporaire: ne pas publier un fichier tronque.
              bool aborting = false;
              if (xSemaphoreTake(rxMutex, portMAX_DELAY) == pdTRUE)
              {
                rxWriterBusy = false;
                aborting = rxAbortRequested;
                if (!aborting)
                  rxFinalizing = true;
                source = rxSource;
                xSemaphoreGive(rxMutex);
              }
              if (aborting)
                break;
              rxFile.close();
              if (SD_MMC.exists(rxTemporaryPath) &&
                  !SD_MMC.remove(rxTemporaryPath))
                Serial.printf("[LORA FILE] Suppression du temporaire impossible: %s\n\r",
                              rxTemporaryPath);
              if (xSemaphoreTake(rxMutex, portMAX_DELAY) == pdTRUE)
              {
                rxActive = false;
                rxFinalizing = false;
                rxAbortRequested = false;
                rxWriterBusy = false;
                rxLastChunkAt = 0;
                for (uint8_t i = 0; i < kWindowSize; ++i)
                  rxChunks[i].used = false;
                xSemaphoreGive(rxMutex);
              }
              sendTransferReply(source, 'E', sequence);
              Serial.printf("[LORA FILE] Erreur ecriture SD seq=%u\n\r", sequence);
              break;
            }

            if (xSemaphoreTake(rxMutex, portMAX_DELAY) != pdTRUE)
              break;
            rxWriterBusy = false;
            if (rxAbortRequested)
            {
              xSemaphoreGive(rxMutex);
              break;
            }
            RxChunk &slot = rxChunks[sequence % kWindowSize];
            slot.used = false;
            rxWrittenSize += chunk.length;
            // L'avancement n'est confirme qu'apres l'ecriture effective sur SD.
            ++rxExpectedSequence;
            finalChunk = chunk.code == 'C';
            if (finalChunk)
              rxFinalizing = true;
            xSemaphoreGive(rxMutex);

            if (finalChunk)
            {
              // Fermer puis renommer rend le fichier visible seulement s'il est complet.
              rxFile.flush();
              rxFile.close();
              bool finalized = (rxWrittenSize == rxExpectedSize);
              if (finalized && SD_MMC.exists(rxTargetPath) &&
                  !SD_MMC.remove(rxTargetPath))
              {
                Serial.printf("[LORA FILE] Suppression impossible: %s\n\r",
                              rxTargetPath);
                finalized = false;
              }
              if (finalized && !SD_MMC.rename(rxTemporaryPath, rxTargetPath))
              {
                Serial.printf("[LORA FILE] Renommage impossible: %s -> %s\n\r",
                              rxTemporaryPath, rxTargetPath);
                finalized = false;
              }
              if (!finalized)
              {
                if (SD_MMC.exists(rxTemporaryPath) &&
                    !SD_MMC.remove(rxTemporaryPath))
                  Serial.printf("[LORA FILE] Suppression du temporaire impossible: %s\n\r",
                                rxTemporaryPath);
              }

              char completedPath[sizeof(rxTargetPath)] = {};
              uint32_t completedSize = 0;
              uint32_t transferDurationMs = 0;
              uint32_t sequenceRetransmissions = 0;
              if (xSemaphoreTake(rxMutex, portMAX_DELAY) == pdTRUE)
              {
                // Reinitialiser l'etat sous verrou avant d'emettre le commit applicatif.
                source = rxSource;
                sequence = rxFinalSequence;
                completedSize = rxWrittenSize;
                transferDurationMs = millis() - rxLastHeaderAt;
                sequenceRetransmissions = rxSequenceRetransmissions;
                strncpy(completedPath, rxTargetPath,
                        sizeof(completedPath) - 1);
                rxCompleted = finalized;
                rxCompletedSource = rxSource;
                rxCompletedFinalSequence = rxFinalSequence;
                if (finalized)
                  rxSequenceRetransmissions = 0;
                rxActive = false;
                rxFinalizing = false;
                rxAbortRequested = false;
                rxWriterBusy = false;
                rxLastChunkAt = 0;
                for (uint8_t i = 0; i < kWindowSize; ++i)
                  rxChunks[i].used = false;
                xSemaphoreGive(rxMutex);
              }

              if (!finalized)
              {
                // E informe l'emetteur que la finalisation locale a echoue.
                sendTransferReply(source, 'E', sequence);
                Serial.printf("[LORA FILE] Finalisation SD/rename echouee apres %lu ms (%lu retransmissions seq)\n\r",
                              (unsigned long)transferDurationMs,
                              (unsigned long)sequenceRetransmissions);
                break;
              }

              // F est le commit final; il n'est pas equivalent au K d'un chunk.
              sendTransferReply(source, 'F', sequence);
              systeme_eve_t event = {};
              event.type = EVENT_RECEPTION_FICHIER;
              event.data = completedSize;
              strncpy(event.path, completedPath, sizeof(event.path) - 1);
              if (eventQueue == NULL ||  xQueueSend(eventQueue, &event, portMAX_DELAY) != pdTRUE)
                  Serial.println("[LORA FILE] Evenement de reception non emis");
              Serial.printf("[LORA FILE] Recu: %s (%lu octets), duree=%lu ms, retransmissions=%lu\n\r",
                            completedPath, (unsigned long)completedSize,
                            (unsigned long)transferDurationMs,
                            (unsigned long)sequenceRetransmissions);
              break;
            }
          }
        }
      }, "FileRx", 4096, NULL, 1, &rxWriterTask) != pdPASS)
  {
    rxWriterTask = NULL;
    return false;
  }
  return true;
}

static void processTxAcks(TxChunk *chunks, uint8_t &activeCount,
                          uint8_t &acknowledged, bool &failed)
{
  // Les ACK peuvent arriver dans n'importe quel ordre: ils sont associes par sequence.
  TransferAck ack;
  while (txAckQueue != NULL &&
         xQueueReceive(txAckQueue, &ack, 0) == pdTRUE)
  {
    if (ack.code == 'E')
    {
      // E est une erreur terminale du recepteur, independante du chunk acquitte.
      failed = true;
      continue;
    }
    for (uint8_t i = 0; i < kTxWindowSize; ++i)
    {
      TxChunk &chunk = chunks[i];
      if (!chunk.used || chunk.sequence != ack.sequence)
        continue;
      if (ack.code == 'K')
        chunk.status = 1;
      else if (ack.code == 'N' && chunk.status != 1)
      {
        chunk.status = 2;
        if (ack.sequence < 0xFFFF)
        {
          const uint16_t triggerSequence =
              static_cast<uint16_t>(ack.sequence + 1);
          for (uint8_t j = 0; j < kTxWindowSize; ++j)
          {
            TxChunk &trigger = chunks[j];
            if (trigger.used && trigger.sequence == triggerSequence &&
                trigger.status != 1)
              trigger.status = 2;
          }
        }
      }
      break;
    }
  }

  for (uint8_t i = 0; i < kTxWindowSize; ++i)
  {
    TxChunk &chunk = chunks[i];
    if (!chunk.used)
      continue;
    if (chunk.status == 3)
      failed = true;
    else if (chunk.status == 1)
    {
      // K libere le slot de fenetre et permet de planifier un nouveau chunk.
      chunk.used = false;
      --activeCount;
      ++acknowledged;
    }
    // N laisse le chunk actif avec status=2; la boucle le rendra eligible au retry.
  }
}

static bool hasFinalCommit(uint16_t sequence)
{
  // txCommitReceived est partage avec le decodeur UART et doit etre lu atomiquement.
  portENTER_CRITICAL(&txCommitMux);
  const bool committed =
      txCommitReceived && txFinalSequence == sequence;
  portEXIT_CRITICAL(&txCommitMux);
  return committed;
}

static bool waitForFinalCommit(TxChunk &finalChunk, uint32_t &lastDataSend)
{
  // Le dernier C n'est valide qu'apres F; un K radio ne confirme pas le renommage SD.
  bool retryRequested = false;
  uint32_t lastPollAt = millis() - kFinalCommitPollIntervalMs;
  for (;;)
  {
    if (txCancellationRequested())
      return false;
    if (hasFinalCommit(finalChunk.sequence))
      return true;

    TransferAck ack;
    while (txAckQueue != NULL &&
           xQueueReceive(txAckQueue, &ack, 0) == pdTRUE)
    {
      // E arrete le transfert; N ne relance que le chunk final concerne.
      if (ack.code == 'E')
        return false;
      if (ack.sequence == finalChunk.sequence && ack.code == 'N')
        retryRequested = true;
    }

    if (hasFinalCommit(finalChunk.sequence))
      return true;

    const uint32_t now = millis();
    const uint32_t elapsed = now - finalChunk.lastSent;
    if (retryRequested || elapsed >= kAckTimeoutMs)
    {
      // En cas de N ou de silence, retransmettre le dernier C dans la limite globale.
      if (finalChunk.attempts >= kMaxAttempts)
        return hasFinalCommit(finalChunk.sequence);

      const uint32_t gap = now - lastDataSend;
      if (gap < kMinimumSendGapMs)
        vTaskDelay(pdMS_TO_TICKS(kMinimumSendGapMs - gap));

      const uint32_t chunkSendStartedAt = millis();
      Serial.printf("Last seq:%i code:%i lg:%i\n\r", finalChunk.sequence, finalChunk.code, finalChunk.length);
      if (log_detail >= 4)
        Serial.printf("[LORA FILE] t=%lu ms Debut envoi seq=%u code=%c tentative=%u\n\r",
                      (unsigned long)chunkSendStartedAt,
                      finalChunk.sequence, finalChunk.code,
                      (unsigned)(finalChunk.attempts + 1));
      const uint8_t sendResult =
          sendTransferPacket(kDestination, finalChunk.code,
                             finalChunk.sequence, finalChunk.data,
                             finalChunk.length);
      const uint32_t chunkSendFinishedAt = millis();
      if (log_detail >= 4)
        Serial.printf("[LORA FILE] t=%lu ms Fin envoi seq=%u code=%c resultat_local=%u duree=%lu ms\n\r",
                      (unsigned long)chunkSendFinishedAt,
                      finalChunk.sequence, finalChunk.code,
                      (unsigned)sendResult,
                      (unsigned long)(chunkSendFinishedAt - chunkSendStartedAt));
      ++finalChunk.attempts;
      finalChunk.lastSent = chunkSendFinishedAt;
      lastDataSend = finalChunk.lastSent;
      retryRequested = false;
      continue;
    }

    if ((uint32_t)(now - lastPollAt) >= kFinalCommitPollIntervalMs)
    {
      const uint8_t pollResult =
          sendTransferPacket(kDestination, 'P', finalChunk.sequence, NULL, 0);
      if (pollResult != 0)
        Serial.printf("[LORA FILE] Echec poll F seq=%u, nouvel essai prevu\n\r",
                      finalChunk.sequence);
      else if (log_detail >= 3)
        Serial.printf("[LORA FILE] Poll F seq=%u\n\r", finalChunk.sequence);
      lastPollAt = millis();
      continue;
    }

    const uint32_t remaining = kAckTimeoutMs - elapsed;
    // Attente bornee pour relire regulierement le flag F protege par txCommitMux.
    const uint32_t waitMs = remaining > 250 ? 250 : remaining;
    if (txAckQueue != NULL &&
        xQueueReceive(txAckQueue, &ack, pdMS_TO_TICKS(waitMs)) == pdTRUE)
    {
      if (ack.code == 'E')
        return false;
      if (ack.sequence == finalChunk.sequence && ack.code == 'N')
        retryRequested = true;
    }
  }
}

static bool sendFile(const char *sourcePath)
{
  // Le transfert part d'un chemin absolu du stockage local.
  if ((sourcePath == NULL) || (sourcePath[0] != '/'))
  {
    Serial.println("[LORA FILE] Chemin source invalide");
    return false;
  }

  // Seul le nom de base est transmis: le correspondant reconstruit son arborescence.
  const char *basename = strrchr(sourcePath, '/');
  basename = (basename == NULL) ? sourcePath : basename + 1;
  const size_t basenameLength = strlen(basename);
  if (!safeBasename(basename, basenameLength))
  {
    Serial.println("[LORA FILE] Nom de fichier invalide");
    return false;
  }
  // Filtrer les formats avant d'allouer les buffers ou d'emettre l'entete.
  const char *extension = strrchr(basename, '.');
  if (extension == NULL ||
      (strcasecmp(extension, ".jpg") != 0 && strcasecmp(extension, ".jpeg") != 0
    && strcasecmp(extension, ".lpc") != 0 && strcasecmp(extension, ".avi") != 0))
  {
    Serial.println("[LORA FILE] Le fichier courant n'est pas un JPEG/LPC/AVI");
    return false;
  }

  File source = SD_MMC.open(sourcePath, FILE_READ);
  if (!source)
  {
    Serial.printf("[LORA FILE] Ouverture impossible: %s\n\r", sourcePath);
    return false;
  }
  const uint32_t fileSize = static_cast<uint32_t>(source.size());
  const uint32_t segmentCount = transferSegmentCount(fileSize);
  // Le numero est sur 16 bits; la taille doit donc rester representable en chunks.
  if ((fileSize == 0) || (fileSize > kMaxFileSize) ||
      (segmentCount > 0xFFFFUL))
  {
    source.close();
    Serial.printf("[LORA FILE] Taille/sequence non supportee: %lu octets, %lu segments\n\r",
                  (unsigned long)fileSize, (unsigned long)segmentCount);
    return false;
  }

  // Reinitialiser le commit final avant que le recepteur puisse repondre.
  portENTER_CRITICAL(&txCommitMux);
  txFinalSequence = static_cast<uint16_t>(segmentCount);
  txCommitReceived = false;
  portEXIT_CRITICAL(&txCommitMux);

  // A seq=0 annonce le nom et la taille; les donnees commencent a seq=1.
  uint8_t startBody[5 + kMaxBasename] = {};
  // Taille encodee en big-endian pour rester identique sur les deux architectures.
  startBody[0] = static_cast<uint8_t>(basenameLength);
  startBody[1] = static_cast<uint8_t>(fileSize >> 24);
  startBody[2] = static_cast<uint8_t>(fileSize >> 16);
  startBody[3] = static_cast<uint8_t>(fileSize >> 8);
  startBody[4] = static_cast<uint8_t>(fileSize);
  memcpy(&startBody[5], basename, basenameLength);
  const uint8_t startBodyLength = static_cast<uint8_t>(5 + basenameLength);

  // Les ACK d'un transfert precedent ne doivent pas valider celui-ci.
  if (xQueueReset(txAckQueue) != pdPASS)
  {
    source.close();
    Serial.println("[LORA FILE] Impossible de vider la file d'ACK");
    return false;
  }
#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
  if (xQueueReset(txLocalAckQueue) != pdPASS)
  {
    source.close();
    Serial.println("[LORA FILE] Impossible de vider la file d'ACK UART");
    return false;
  }
#endif
  const uint32_t startTxTick = millis();
  bool startAcknowledged = false;
  uint8_t startAttempts = 0;
  TxChunk chunks[kTxWindowSize] = {};
  uint8_t activeCount = 0;
  uint8_t acknowledged = 0;
  uint32_t scheduledBytes = 0;
  uint32_t lastDataSend = 0;
  TxChunk finalChunk = {};
  bool haveFinalChunk = false;
  bool hasDataSend = false;
  bool failed = false;
  uint32_t nextSequence = 1;

#if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
  const uint8_t firstChunkLength = static_cast<uint8_t>(
      (fileSize > kChunkSize) ? kChunkSize : fileSize);
  const uint8_t firstChunkCode = (fileSize <= kChunkSize) ? 'C' : 'B';
  if (source.read(chunks[0].data, firstChunkLength) != firstChunkLength)
  {
    source.close();
    Serial.println("[LORA FILE] Lecture impossible du chunk seq=1");
    return false;
  }

  Serial.printf("[LORA FILE] Envoi fichier a %lu,%lus: %s\n\r",
                (unsigned long)(startTxTick / 1000U),
                (unsigned long)((startTxTick % 1000U) / 100U), basename);
  for (uint8_t attempt = 1;
       attempt <= kMaxAttempts && !txCancellationRequested(); ++attempt)
  {
    startAttempts = attempt;
    if (attempt > 1 &&
        (xQueueReset(txAckQueue) != pdPASS ||
         xQueueReset(txLocalAckQueue) != pdPASS))
    {
      source.close();
      Serial.println("[LORA FILE] Impossible de vider les files d'ACK avant reprise");
      return false;
    }

    Serial.printf("[LORA FILE] %lu,%lus Tentative %u: TX A seq=0\n\r",
                  (unsigned long)(millis() / 1000U),
                  (unsigned long)((millis() % 1000U) / 100U),
                  (unsigned)attempt);
    if (sendTransferPacket(kDestination, 'A', 0, startBody,
                           startBodyLength) != 0)
    {
      Serial.printf("[LORA FILE] Envoi UART A seq=0 refuse, tentative %u\n\r",
                    (unsigned)attempt);
      continue;
    }

    if (!waitForHeaderRadioAck())
    {
      Serial.printf("[LORA FILE] Timeout ACK radio A seq=0 tentative %u\n\r",
                    (unsigned)attempt);
      continue;
    }

    const uint32_t firstChunkSendStartedAt = millis();
    if (log_detail >= 4)
      Serial.printf("[LORA FILE] t=%lu ms Debut envoi seq=1 code=%c tentative=%u\n\r",
                    (unsigned long)firstChunkSendStartedAt, firstChunkCode,
                    (unsigned)attempt);
    const uint8_t firstChunkSendResult =
        sendTransferPacket(kDestination, firstChunkCode, 1,
                           chunks[0].data, firstChunkLength);
    const uint32_t firstChunkSentAt = millis();
    if (log_detail >= 4)
      Serial.printf("[LORA FILE] t=%lu ms Fin envoi seq=1 code=%c resultat_local=%u duree=%lu ms\n\r",
                    (unsigned long)firstChunkSentAt, firstChunkCode,
                    (unsigned)firstChunkSendResult,
                    (unsigned long)(firstChunkSentAt - firstChunkSendStartedAt));
    if (firstChunkSendResult != 0)
    {
      Serial.printf("[LORA FILE] Envoi UART seq=1 refuse, tentative %u\n\r",
                    (unsigned)attempt);
      continue;
    }
    Serial.printf("[LORA FILE] TX %c seq=1 apres ACK radio A\n\r",
                  firstChunkCode);

    const uint8_t appAck = waitForHeaderAppAck();
    if (txCancellationRequested())
      break;
    if (appAck == 'K')
    {
      startAcknowledged = true;
      Serial.printf("[LORA FILE] ACK applicatif YK seq=0 recu apres %lu ms\n\r",
                    (unsigned long)(millis() - startTxTick));

      chunks[0].used = true;
      chunks[0].sent = true;
      chunks[0].status = 0;
      chunks[0].attempts = 1;
      chunks[0].code = firstChunkCode;
      chunks[0].sequence = 1;
      chunks[0].length = firstChunkLength;
      chunks[0].lastSent = firstChunkSentAt;
      activeCount = 1;
      scheduledBytes = firstChunkLength;
      lastDataSend = firstChunkSentAt;
      hasDataSend = true;
      nextSequence = 2;
      if (firstChunkCode == 'C')
      {
        finalChunk = chunks[0];
        haveFinalChunk = true;
      }
      break;
    }
    if (appAck == 'E')
    {
      Serial.printf("[LORA FILE] ACK applicatif YE seq=0 apres %lu ms\n\r",
                    (unsigned long)(millis() - startTxTick));
      source.close();
      Serial.println("[LORA FILE] Rejet terminal distant, aucune nouvelle tentative");
      return false;
    }
    if (appAck == 'N')
      Serial.printf("[LORA FILE] ACK applicatif YN seq=0; reprise A seq=0\n\r");
    else
      Serial.printf("[LORA FILE] Timeout ACK applicatif YK seq=0; reprise A seq=0\n\r");
  }
#else
  // Sur une liaison directe, l'ACK applicatif de l'entete arrive avant les donnees.
  if (log_detail >= 3)
    Serial.printf("Entete long:%i\n\r", startBodyLength);
  Serial.printf("[LORA FILE] TX A seq=0 debut t=%lu ms\n\r",
                (unsigned long)startTxTick);
  uint8_t startSendResult =
      sendTransferPacket(kDestination, 'A', 0, startBody, startBodyLength);
  startAttempts = 1;
  uint32_t lastSend = millis();

  // N demande une nouvelle tentative; E signale une erreur distante terminale.
  while (!startAcknowledged && startAttempts <= kMaxAttempts &&
         !txCancellationRequested())
  {
    const uint32_t started = millis();
    bool retry = startSendResult != 0;
    while (!retry && !txCancellationRequested() &&
           (uint32_t)(millis() - started) < kStartAckTimeoutMs)
    {
      TransferAck ack;
      if (xQueueReceive(txAckQueue, &ack, pdMS_TO_TICKS(100)) != pdTRUE ||
          ack.sequence != 0)
        continue;
      if (ack.code == 'K')
      {
        startAcknowledged = true;
        Serial.printf("[LORA FILE] ACK YK seq=0 apres %lu ms (%u tentative(s))\n\r",
                      (unsigned long)(millis() - startTxTick),
                      (unsigned)startAttempts);
        break;
      }
      if (ack.code == 'E')
      {
        Serial.printf("[LORA FILE] ACK YE seq=0 apres %lu ms\n\r",
                      (unsigned long)(millis() - startTxTick));
        source.close();
        Serial.println("[LORA FILE] Rejet terminal distant, aucune nouvelle tentative");
        return false;
      }
      if (ack.code == 'N')
      {
        Serial.printf("[LORA FILE] ACK YN seq=0 apres %lu ms\n\r",
                      (unsigned long)(millis() - startTxTick));
        retry = true;
        break;
      }
    }
    if (startAcknowledged)
      break;
    if (startAttempts == kMaxAttempts)
      break;
    if (retry || (uint32_t)(millis() - started) >= kStartAckTimeoutMs)
    {
      const uint32_t elapsed = millis() - lastSend;
      if (elapsed < kMinimumSendGapMs)
        vTaskDelay(pdMS_TO_TICKS(kMinimumSendGapMs - elapsed));
      if (log_detail >= 3)
        Serial.printf("Ré-Essai Entete N°%i\n\r", startAttempts);
      Serial.printf("[LORA FILE] Nouveau TX A seq=0 tentative %u apres %lu ms\n\r",
                    (unsigned)(startAttempts + 1),
                    (unsigned long)(millis() - startTxTick));
      startSendResult =
          sendTransferPacket(kDestination, 'A', 0, startBody, startBodyLength);
      ++startAttempts;
      lastSend = millis();
    }
  }
#endif

  if (!startAcknowledged)
  {
    if (txCancellationRequested())
    {
      source.close();
      Serial.println("[LORA FILE] Transfert annule avant le debut des donnees");
      return false;
    }
    Serial.printf("[LORA FILE] Echec ACK applicatif A seq=0 apres %lu ms (%u tentative(s))\n\r",
                  (unsigned long)(millis() - startTxTick),
                  (unsigned)startAttempts);
    source.close();
    return false;
  }

  // Deux slots permettent d'envoyer le prochain paquet qui transporte l'ACK precedent.
  while (!failed && !txCancellationRequested() &&
         (scheduledBytes < fileSize || activeCount != 0))
  {
    // Traiter d'abord les retours accumules avant de choisir le prochain envoi.
    processTxAcks(chunks, activeCount, acknowledged, failed);
    if (failed)
      break;

    bool finalChunkOnly = false;
    if ((scheduledBytes >= fileSize) && (activeCount == 1))
    {
      for (uint8_t i = 0; i < kTxWindowSize; ++i)
      {
        const TxChunk &chunk = chunks[i];
        if (chunk.used && chunk.code == 'C' &&
            chunk.sequence == finalChunk.sequence && chunk.status != 2)
          finalChunkOnly = true;
      }
    }
    if (finalChunkOnly)
      break;

    // Garder au plus deux chunks actifs: le second declenche l'ACK du premier.
    if (activeCount < kTxWindowSize)
    {
      for (uint8_t i = 0;
           i < kTxWindowSize && activeCount < kTxWindowSize &&
           scheduledBytes < fileSize;
           ++i)
      {
        if (chunks[i].used)
          continue;
        if (nextSequence > 65535UL)
        {
          failed = true;
          break;
        }

        // Le dernier segment peut etre plus court et prend le code C.
        const uint8_t length = static_cast<uint8_t>(
            ((fileSize - scheduledBytes) > kChunkSize)
                ? kChunkSize
                : (fileSize - scheduledBytes));
        const size_t read = source.read(chunks[i].data, length);
        if (read != length)
        {
          failed = true;
          break;
        }
        chunks[i].used = true;
        chunks[i].sent = false;
        chunks[i].status = 0;
        chunks[i].attempts = 0;
        chunks[i].code = (scheduledBytes + length == fileSize) ? 'C' : 'B';
        chunks[i].sequence = static_cast<uint16_t>(nextSequence++);
        chunks[i].length = length;
        chunks[i].lastSent = 0;
        if (chunks[i].code == 'C')
        {
          // Garder une copie independante du dernier chunk pour les retransmissions de commit.
          finalChunk = chunks[i];
          haveFinalChunk = true;
        }
        scheduledBytes += length;
        ++activeCount;
      }
    }
    if (failed)
      break;

    processTxAcks(chunks, activeCount, acknowledged, failed);
    if (failed)
      break;

    // Choisir le premier chunk non acquitte dont l'envoi ou le retry est du.
    const uint32_t now = millis();
    int8_t dueIndex = -1;
    uint32_t waitMs = kAckTimeoutMs;
    for (uint8_t i = 0; i < kTxWindowSize; ++i)
    {
      TxChunk &chunk = chunks[i];
      if (!chunk.used || chunk.status == 1 || chunk.status == 3)
        continue;

      const bool retryReady = !chunk.sent || chunk.status == 2 ||
          (uint32_t)(now - chunk.lastSent) >= kAckTimeoutMs;
      if (retryReady)
      {
        dueIndex = static_cast<int8_t>(i);
        break;
      }
      const uint32_t remaining =
          kAckTimeoutMs - (uint32_t)(now - chunk.lastSent);
      if (remaining < waitMs)
        waitMs = remaining;
    }

    if (dueIndex >= 0)
    {
      TxChunk &chunk = chunks[static_cast<uint8_t>(dueIndex)];
      // Le compteur couvre l'envoi initial et les retransmissions.
      if (chunk.attempts >= kMaxAttempts)
      {
        failed = true;
        break;
      }
      // Espacer les paquets pour eviter des envois LoRa consecutifs trop rapproches.
      if (hasDataSend)
      {
        const uint32_t elapsed = now - lastDataSend;
        if (elapsed < kMinimumSendGapMs)
        {
          TransferAck ack;
          if (xQueueReceive(txAckQueue, &ack,
                            pdMS_TO_TICKS(kMinimumSendGapMs - elapsed)) == pdTRUE)
          {
            if (ack.code == 'E')
            {
              failed = true;
              continue;
            }
            for (uint8_t i = 0; i < kTxWindowSize; ++i)
              if (chunks[i].used && chunks[i].sequence == ack.sequence)
              {
                // Un ACK hors fenetre n'affecte aucun chunk actif.
                chunks[i].status = ack.code == 'K' ? 1 :
                                   ack.code == 'N' && chunks[i].status != 1 ? 2 :
                                   chunks[i].status;
                break;
              }
          }
          continue;
        }
      }

      const uint32_t chunkSendStartedAt = millis();
      if (log_detail >= 4)
        Serial.printf("[LORA FILE] t=%lu ms Debut envoi seq=%u code=%c tentative=%u lg=%u\n\r",
                      (unsigned long)chunkSendStartedAt, chunk.sequence,
                      chunk.code, (unsigned)(chunk.attempts + 1),
                      (unsigned)chunk.length);
      // Un echec local marque le chunk a retenter; seul K l'acquitte.
      const uint8_t sendResult =
          sendTransferPacket(kDestination, chunk.code, chunk.sequence,
                             chunk.data, chunk.length);
      const uint32_t chunkSendFinishedAt = millis();
      if (log_detail >= 4)
        Serial.printf("[LORA FILE] t=%lu ms Fin envoi seq=%u code=%c resultat_local=%u duree=%lu ms\n\r",
                      (unsigned long)chunkSendFinishedAt, chunk.sequence,
                      chunk.code, (unsigned)sendResult,
                      (unsigned long)(chunkSendFinishedAt - chunkSendStartedAt));
      ++chunk.attempts;
      chunk.sent = true;
      chunk.status = sendResult == 0 ? 0 : 2;
      chunk.lastSent = chunkSendFinishedAt;
      lastDataSend = chunk.lastSent;
      hasDataSend = true;
      if (chunk.code == 'C')
        finalChunk = chunk;
      if ((sendResult != 0) && (log_detail>=3))
        Serial.printf("[LORA FILE] Envoi seq=%u en erreur, retry prevu\n\r",
                      chunk.sequence);
      continue;
    }

    if (activeCount != 0)
    {
      TransferAck ack;
      const uint32_t boundedWait = (waitMs > 250) ? 250 : waitMs;
      if (xQueueReceive(txAckQueue, &ack,
                        pdMS_TO_TICKS(boundedWait)) == pdTRUE)
      {
        // Ignorer ici les sequences deja sorties de la fenetre.
        if (ack.code == 'E')
          failed = true;
        for (uint8_t i = 0; i < kTxWindowSize; ++i)
        {
          if (chunks[i].used && chunks[i].sequence == ack.sequence)
          {
            if (ack.code == 'K')
              chunks[i].status = 1;
            else if (ack.code == 'E')
              chunks[i].status = 3;
            else if (ack.code == 'N' && chunks[i].status != 1)
              chunks[i].status = 2;
            break;
          }
        }
      }
    }
  }

  // Meme apres ACK de tous les chunks, attendre le commit final du recepteur.
  if (!failed)
  {
    if (!haveFinalChunk)
      failed = true;
    else
    {
      finalChunk.lastSent = millis();
      if (!waitForFinalCommit(finalChunk, lastDataSend))
        failed = true;
    }
  }

  const uint32_t totalTransferMs = millis() - startTxTick;
  source.close();
  if (txCancellationRequested())
  {
    Serial.printf("[LORA FILE] Transfert annule (%u segments ACK), duree totale=%lu ms\n\r",
                  acknowledged, (unsigned long)totalTransferMs);
    return false;
  }
  if (failed)
    Serial.printf("[LORA FILE] Transfert incomplet (%u segments ACK), duree totale=%lu ms\n\r",
                  acknowledged, (unsigned long)totalTransferMs);
  else
    Serial.printf("[LORA FILE] Transfert termine: %s (%lu octets), duree totale=%lu ms\n\r",
                  basename, (unsigned long)fileSize,
                  (unsigned long)totalTransferMs);
  return !failed;
}

static void fileSenderTask(void *parameter)
{
  (void)parameter;
  // Copier la requete: le buffer global peut etre modifie apres le lancement.
  char sourcePath[sizeof(txRequestedPath)];
  memcpy(sourcePath, txRequestedPath, sizeof(sourcePath));
  sourcePath[sizeof(sourcePath) - 1] = '\0';
  if (ensureTxAckQueue())
    sendFile(sourcePath);
  else
    Serial.println("[LORA FILE] File d'ACK indisponible");

  // Liberer le verrou de lancement meme si l'ouverture ou l'envoi a echoue.
  portENTER_CRITICAL(&txCommitMux);
  txRunning = false;
  portEXIT_CRITICAL(&txCommitMux);
  vTaskDelete(NULL);
}

} // namespace

uint8_t annuler_reception_fichier_lora(uint8_t source)
{
  source &= 0x7F;
  if (rxMutex == NULL ||
      xSemaphoreTake(rxMutex, portMAX_DELAY) != pdTRUE)
    return 1;
  const bool activeForSource =
      rxActive && !rxFinalizing && !rxAbortRequested &&
      rxSource == source;
  xSemaphoreGive(rxMutex);
  if (!activeForSource)
    return 1;

  const RxAbortResult abortResult = abandonRxTransfer(false, source);
  if (abortResult == RX_ABORT_NOT_NEEDED)
    return 1;

  // X is deferred by the STM32 and inserted in this node's next radio ACK.
  const uint8_t sendResult = sendTransferReply(source, 'X', 0);
  if (sendResult != 0)
    return 2;
  return abortResult == RX_ABORT_COMPLETED ? 0 : 3;
}

uint8_t obtenir_infos_transfert_fichier_lora(uint8_t *source,
                                              uint32_t *taille_totale,
                                              uint32_t *taille_recue)
{
  if (source == NULL || taille_totale == NULL || taille_recue == NULL)
    return 2;
  if (rxMutex == NULL)
    return 1;
  if (xSemaphoreTake(rxMutex, portMAX_DELAY) != pdTRUE)
    return 2;

  if (!rxActive || rxAbortRequested)
  {
    xSemaphoreGive(rxMutex);
    return 1;
  }

  *source = rxSource;
  *taille_totale = rxExpectedSize;
  *taille_recue = rxWrittenSize;
  xSemaphoreGive(rxMutex);
  return 0;
}

void demarrer_envoi_fichier_lora()
{
  // Un seul transfert sortant a la fois: txRequestedPath et les files sont partagees.
  portENTER_CRITICAL(&txCommitMux);
  const bool alreadyRunning = txRunning;
  if (!alreadyRunning)
  {
    txRunning = true;
    txCancelRequested = false;
  }
  portEXIT_CRITICAL(&txCommitMux);
  if (alreadyRunning)
  {
    Serial.println("[LORA FILE] Un transfert est deja en cours");
    return;
  }

  // Le chemin est renseigne par le traitement de capture avant cet appel.
  if (!path_c[0])
  {
    portENTER_CRITICAL(&txCommitMux);
    txRunning = false;
    portEXIT_CRITICAL(&txCommitMux);
    Serial.println("[LORA FILE] Aucun chemin JPEG courant");
    return;
  }
  if (!ensureTxAckQueue())
  {
    portENTER_CRITICAL(&txCommitMux);
    txRunning = false;
    portEXIT_CRITICAL(&txCommitMux);
    Serial.println("[LORA FILE] Impossible de creer la file d'ACK");
    return;
  }

  if (log_detail>=3) Serial.printf ("Envoi fichier %s\n\r", path_c);

  // Conserver une copie bornee pour que la tache ne depend pas de path_c mutable.
  strncpy(txRequestedPath, path_c, sizeof(txRequestedPath) - 1);
  txRequestedPath[sizeof(txRequestedPath) - 1] = '\0';
  if (xTaskCreate(fileSenderTask, "FileTx", 6144, NULL, 2, NULL) != pdPASS)
  {
    portENTER_CRITICAL(&txCommitMux);
    txRunning = false;
    portEXIT_CRITICAL(&txCommitMux);
    Serial.println("[LORA FILE] Impossible de demarrer la tache d'envoi");
  }
}

bool traitement_fichier_lora(St_Message_t *message)
{
  // Ne pas interpreter comme protocole fichier un message incomplet ou non binaire.
  if (message == NULL || message->longueur < 4)
    return false;

  uint8_t *bytes = reinterpret_cast<uint8_t *>(message->msg);
  const uint16_t wireLength = message->longueur - 1;
  if ((bytes[0] & 0x80) == 0 || wireLength < 4)
    return false;

  if ((bytes[2] == 'A') && (wireLength == 8) &&
      (bytes[3] == 'C') &&
      ((bytes[4] == 'A') || (bytes[4] == 'B') || (bytes[4] == 'C') ||
       (bytes[4] == 'P')))
  {
    #if defined(END_NODE) && defined(ESP32_ATTACHED_TO_STM32)
      // ACK radio relaie par le STM32: le distinguer des ACK applicatifs YK/YN.
      if ((bytes[7] == 'K' || bytes[7] == 'N' || bytes[7] == 'R') &&
          txLocalAckQueue != NULL)
      {
        LocalTransferAck ack = {
            static_cast<uint16_t>((bytes[5] << 8) | bytes[6]),
            bytes[4],
            bytes[7]};
        xQueueSend(txLocalAckQueue, &ack, 0);
      }
    #endif
    return true;
  }

  // Seul le type Y appartient au protocole de transfert de fichiers.
  if (bytes[2] != 'Y')
    return false;

  const uint8_t code = bytes[3];
  // A ouvre le transfert, B porte un chunk, C marque le dernier chunk;
  // K/N/E/F sont les reponses applicatives; X annule l'emission distante.
  if (code != 'A' && code != 'B' && code != 'C' && code != 'P' &&
      code != 'K' && code != 'N' && code != 'E' && code != 'F' &&
      code != 'X')
    return false;

  // Le bit haut de l'emetteur est un indicateur de routage, pas son adresse.
  const uint8_t source = bytes[1] & 0x7F;
  const uint8_t payloadLength = static_cast<uint8_t>(wireLength - 2);
  // Un paquet fichier doit au minimum contenir code et sequence.
  if (payloadLength < 4)
  {
    sendTransferReply(source, 'N', 0);
    return true;
  }
  // Le numero est transmis en ordre reseau (octet fort puis octet faible).
  const uint16_t sequence =
      (static_cast<uint16_t>(bytes[4]) << 8) | bytes[5];

  if (code == 'F')
  {
    // F confirme la finalisation SD; il clot le transfert sortant en cours.
    #if defined(END_NODE)
      if (log_detail >= 4)
        Serial.printf("[LORA FILE] t=%lu ms Reception ACK applicatif YF seq=%u\n\r",
                      (unsigned long)millis(), sequence);
    #endif
    portENTER_CRITICAL(&txCommitMux);
    if (txRunning && sequence == txFinalSequence)
      txCommitReceived = true;
    portEXIT_CRITICAL(&txCommitMux);
    return true;
  }

  if (code == 'X')
  {
#ifdef END_NODE
    if (requestTxCancellation())
      Serial.println("[LORA FILE] Annulation distante du transfert demandee");
    else
      Serial.println("[LORA FILE] Annulation distante ignoree: aucun transfert actif");
#endif
    return true;
  }

  if (code == 'K' || code == 'N' || code == 'E')
  {
    // Les ACK de chunks sont consommes par la tache d'envoi via txAckQueue.
    #if defined(END_NODE)
      if (log_detail >= 4)
        Serial.printf("[LORA FILE] t=%lu ms Reception ACK applicatif Y%c seq=%u\n\r",
                      (unsigned long)millis(), code, sequence);
    #endif
    if (txAckQueue != NULL)
    {
      TransferAck ack = { sequence, code };
      xQueueSend(txAckQueue, &ack, 0);
    }
    return true;
  }

  // P interroge le STM32 sur le commit final; il ne transporte aucune donnee.
  if (code == 'P')
    return true;

  if (code == 'A')
  {
    const uint32_t headerReceivedAt = millis();
    // Un nouvel en-tete ne doit pas reutiliser des ACK d'un transfert precedent.
    if (sequence == 0 && txAckQueue != NULL)
    {
      if (xQueueReset(txAckQueue) != pdPASS)
      {
        Serial.println("[LORA FILE] Impossible de vider la file d'ACK a seq=0");
        sendTransferReply(source, 'N', sequence);
        return true;
      }
      Serial.println("[LORA FILE] File d'ACK videe a la reception de A seq=0");
    }

    // L'entete est toujours seq=0 et doit contenir au moins les metadonnees fixes.
    if (sequence != 0 || payloadLength < 9)
    {
      sendTransferReply(source, 'N', sequence);
      return true;
    }

    if (rxMutex != NULL)
    {
      if (xSemaphoreTake(rxMutex, portMAX_DELAY) != pdTRUE)
      {
        sendTransferReply(source, 'N', sequence);
        return true;
      }
      const bool anotherNodeActive = rxActive && rxSource != source;
      const uint8_t activeSource = rxSource;
      xSemaphoreGive(rxMutex);
      if (anotherNodeActive)
      {
        Serial.printf("[LORA FILE] Entete seq=0 du node %c refusee: transfert du node %c deja actif\n\r",
                      source, activeSource);
        sendTransferReply(source, 'E', sequence);
        return true;
      }
    }

    // Format du corps A: longueur du nom, taille 32 bits big-endian, puis nom.
    const uint8_t nameLength = bytes[6];
    const uint32_t fileSize =
        (static_cast<uint32_t>(bytes[7]) << 24) |
        (static_cast<uint32_t>(bytes[8]) << 16) |
        (static_cast<uint32_t>(bytes[9]) << 8) |
        static_cast<uint32_t>(bytes[10]);
    const uint32_t segmentCount = transferSegmentCount(fileSize);
    const uint8_t expectedPayloadLength =
        static_cast<uint8_t>(9 + nameLength);
    // Verifier la coherence des longueurs avant de lire le nom ou ouvrir un fichier.
    if ((payloadLength != expectedPayloadLength) ||
        (wireLength != static_cast<uint16_t>(2 + expectedPayloadLength)) ||
        !safeBasename(reinterpret_cast<const char *>(&bytes[11]), nameLength) ||
        fileSize == 0 || fileSize > kMaxFileSize ||
        segmentCount > 0xFFFFUL)
    {
      sendTransferReply(source, 'N', sequence);
      return true;
    }

    char basename[kMaxBasename + 1] = {};
    memcpy(basename, &bytes[11], nameLength);
    if (log_detail >= 4)
      Serial.printf("[LORA FILE] Entete recue: fichier=%s taille=%lu\n\r",
                    basename, static_cast<unsigned long>(fileSize));
    // Le nom horodate determine les repertoires de reception.
    char yearPath[8] = {};
    char monthPath[16] = {};
    if (!captureDateDirectories(basename, yearPath, sizeof(yearPath),
                                monthPath, sizeof(monthPath)))
    {
      sendTransferReply(source, 'N', sequence);
      return true;
    }
    // Le writer est partage entre les receptions; ne pas accepter sans ses ressources.
    if (!ensureRxWriter())
    {
      sendTransferReply(source, 'N', sequence);
      return true;
    }

    for (;;)
    {
      if (xSemaphoreTake(rxMutex, portMAX_DELAY) != pdTRUE)
      {
        sendTransferReply(source, 'N', sequence);
        return true;
      }

      // Une reprise du meme node remplace son transfert; un autre node est refuse.
      if (!rxActive)
        break;

      if (rxSource != source)
      {
        const uint8_t activeSource = rxSource;
        xSemaphoreGive(rxMutex);
        Serial.printf("[LORA FILE] Entete seq=0 du node %c refusee: transfert du node %c deja actif\n\r",
                      source, activeSource);
        sendTransferReply(source, 'E', sequence);
        return true;
      }

      xSemaphoreGive(rxMutex);
      if (abandonRxTransfer(false, source) == RX_ABORT_FAILED)
      {
        sendTransferReply(source, 'E', sequence);
        return true;
      }
    }

    // Creer l'arborescence avant le fichier temporaire, sans ecraser la cible.
    if (!SD_MMC.exists(yearPath) && !SD_MMC.mkdir(yearPath))
    {
      Serial.printf("[LORA FILE] Creation du repertoire impossible: %s\n\r",
                    yearPath);
      xSemaphoreGive(rxMutex);
      sendTransferReply(source, 'E', sequence);
      return true;
    }
    if (!SD_MMC.exists(monthPath) && !SD_MMC.mkdir(monthPath))
    {
      Serial.printf("[LORA FILE] Creation du repertoire impossible: %s\n\r",
                    monthPath);
      xSemaphoreGive(rxMutex);
      sendTransferReply(source, 'E', sequence);
      return true;
    }
    const int targetLength =
        snprintf(rxTargetPath, sizeof(rxTargetPath), "%s/%s",
                 monthPath, basename);
    const int temporaryLength =
        snprintf(rxTemporaryPath, sizeof(rxTemporaryPath), "%s/.%s.part",
                 monthPath, basename);
    if (targetLength <= 0 ||
        static_cast<size_t>(targetLength) >= sizeof(rxTargetPath) ||
        temporaryLength <= 0 ||
        static_cast<size_t>(temporaryLength) >= sizeof(rxTemporaryPath))
    {
      xSemaphoreGive(rxMutex);
      sendTransferReply(source, 'N', sequence);
      return true;
    }
    // Un ancien .part residuel est retire avant d'ouvrir le nouveau transfert.
    if (SD_MMC.exists(rxTemporaryPath) && !SD_MMC.remove(rxTemporaryPath))
    {
      Serial.printf("[LORA FILE] Suppression du temporaire impossible: %s\n\r",
                    rxTemporaryPath);
      xSemaphoreGive(rxMutex);
      sendTransferReply(source, 'E', sequence);
      return true;
    }
    rxFile = SD_MMC.open(rxTemporaryPath, FILE_WRITE);
    if (!rxFile)
    {
      Serial.printf("[LORA FILE] Ouverture impossible: %s\n\r",
                    rxTemporaryPath);
      xSemaphoreGive(rxMutex);
      sendTransferReply(source, 'E', sequence);
      return true;
    }

    // Initialiser l'etat avant K: le premier chunk attendu porte le numero 1.
    rxSource = source;
    rxExpectedSequence = 1;
    rxExpectedSize = fileSize;
    rxWrittenSize = 0;
    rxLastHeaderAt = headerReceivedAt;
    rxLastChunkAt = headerReceivedAt;
    rxSequenceRetransmissions = 0;
    rxFinalSequence = 0;
    rxFinalizing = false;
    rxAbortRequested = false;
    rxWriterBusy = false;
    rxActive = true;
    rxCompleted = false;
    memcpy(rxBasename, basename, sizeof(rxBasename));
    for (uint8_t i = 0; i < kWindowSize; ++i)
      rxChunks[i].used = false;
    xSemaphoreGive(rxMutex);
    sendTransferReply(source, 'K', sequence);
    return true;
  }

  // B/C ne sont valides qu'apres l'initialisation reussie par A.
  if (!ensureRxWriter())
  {
    sendTransferReply(source, 'N', sequence);
    return true;
  }
  if (xSemaphoreTake(rxMutex, portMAX_DELAY) != pdTRUE)
  {
    sendTransferReply(source, 'N', sequence);
    return true;
  }

  if (!rxActive)
  {
    // Accepter F sur un C final retransmis si la reponse de commit a ete perdue.
    const bool duplicateFinal = rxCompleted &&
        source == rxCompletedSource && sequence == rxCompletedFinalSequence &&
        code == 'C';
    xSemaphoreGive(rxMutex);
    sendTransferReply(source, duplicateFinal ? 'F' : 'N', sequence);
    return true;
  }
  if (rxFinalizing || rxAbortRequested)
  {
    xSemaphoreGive(rxMutex);
    sendTransferReply(source, 'N', sequence);
    return true;
  }
  if (source != rxSource || sequence == 0 ||
      payloadLength <= 4 || payloadLength > 4 + kChunkSize)
  {
    xSemaphoreGive(rxMutex);
    sendTransferReply(source, 'N', sequence);
    return true;
  }

  if ((uint32_t)(millis() - rxLastChunkAt) >=
      kRxChunkInactivityTimeoutMs)
  {
    xSemaphoreGive(rxMutex);
    Serial.println("[LORA FILE] Timeout: chunk recu apres 30 s d'inactivite; abandon");
    if (abandonRxTransfer(true) == RX_ABORT_FAILED)
      Serial.println("[LORA FILE] Echec abandon du transfert expire");
    sendTransferReply(source, 'N', sequence);
    return true;
  }

  // L'offset se calcule depuis seq=1; les quatre premiers octets sont l'entete Y.
  const uint8_t dataLength = static_cast<uint8_t>(payloadLength - 4);
  const uint32_t expectedOffset =
      static_cast<uint32_t>(sequence - 1) * kChunkSize;
  const uint32_t segmentCount = transferSegmentCount(rxExpectedSize);
  const bool lastChunk = code == 'C';
  if (sequence > segmentCount ||
      (!lastChunk && (dataLength != kChunkSize ||
                      expectedOffset + dataLength >= rxExpectedSize)) ||
      expectedOffset + dataLength > rxExpectedSize ||
      (lastChunk && expectedOffset + dataLength != rxExpectedSize) ||
      (rxFinalSequence != 0 && sequence > rxFinalSequence) ||
      (lastChunk && rxFinalSequence != 0 && sequence != rxFinalSequence))
  {
    xSemaphoreGive(rxMutex);
    sendTransferReply(source, 'N', sequence);
    return true;
  }

  // Un chunk deja ecrit est acquitte sans le re-ecrire.
  if (sequence < rxExpectedSequence)
  {
    ++rxSequenceRetransmissions;
    rxLastChunkAt = millis();
    xSemaphoreGive(rxMutex);
    sendTransferReply(source, 'K', sequence);
    return true;
  }
  // Refuser les trous trop grands: la fenetre RAM ne peut pas les conserver.
  if (sequence >= static_cast<uint32_t>(rxExpectedSequence) + kWindowSize)
  {
    xSemaphoreGive(rxMutex);
    sendTransferReply(source, 'N', sequence);
    return true;
  }

  RxChunk &slot = rxChunks[sequence % kWindowSize];
  // Un meme slot modulo fenetre peut contenir un doublon ou un autre chunk.
  if (slot.used)
  {
    const bool repeatedSequence = slot.sequence == sequence;
    const bool duplicate = slot.sequence == sequence &&
        slot.code == code && slot.length == dataLength &&
        memcmp(slot.data, &bytes[6], dataLength) == 0;
    if (repeatedSequence)
      ++rxSequenceRetransmissions;
    if (duplicate)
      rxLastChunkAt = millis();
    xSemaphoreGive(rxMutex);
    sendTransferReply(source, duplicate ? 'K' : 'N', sequence);
    return true;
  }
  // Marquer le dernier numero avant de reveiller le writer qui va le finaliser.
  if (lastChunk)
    rxFinalSequence = sequence;
  slot.used = true;
  slot.sequence = sequence;
  slot.code = code;
  slot.length = dataLength;
  memcpy(slot.data, &bytes[6], dataLength);
  rxLastChunkAt = millis();
  xSemaphoreGive(rxMutex);

#ifndef END_NODE
  if ((log_detail >= 4) && ((sequence % 3U) == 0))
    Serial.printf("[LORA FILE] t=%lu ms Chunk seq=%u accepte (%u octets)\n\r",
                  (unsigned long)millis(), sequence, (unsigned)dataLength);
#endif

  // Le writer drainera les chunks dans l'ordre, meme s'ils arrivent en avance.
  uint8_t wake = 1;
  xQueueSend(rxWakeQueue, &wake, 0);
  sendTransferReply(source, 'K', sequence);
  return true;
}

static bool telegramWriteAll(esp_http_client_handle_t client,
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

static bool validTelegramChatId(const char *value)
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

static bool validTelegramTokenParts()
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

static bool sendMsgToTelegram(const char *message)
{
  if (message == nullptr || message[0] == '\0')
  {
    Serial.println("[TELEGRAM] Invalid message");
    return false;
  }

  const size_t messageLength = strlen(message);
  if (messageLength > 4096)
  {
    Serial.println("[TELEGRAM] Message exceeds Telegram limit");
    return false;
  }

  if (!validTelegramTokenParts() || !validTelegramChatId(chat_id))
  {
    Serial.println("[TELEGRAM] Configuration incomplete or invalid");
    return false;
  }

  char botToken[48];
  const int tokenLength = snprintf(botToken, sizeof(botToken), "%s:%s",
                                  tel_token1, tel_token2);
  if (tokenLength <= 0 ||
      static_cast<size_t>(tokenLength) >= sizeof(botToken))
  {
    Serial.println("[TELEGRAM] Bot token length invalid");
    return false;
  }
  String body;
  if (!body.reserve(16 + strlen(chat_id) + 3 * messageLength))
  {
    Serial.println("[TELEGRAM] Cannot allocate message request");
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
    Serial.println("[TELEGRAM] Message request is too large");
    return false;
  }

  String url = "https://api.telegram.org/bot";
  url += botToken;
  url += "/sendMessage";
  Serial.printf("[TELEGRAM] Request URL: %s\n\r", url.c_str());
  Serial.printf("[TELEGRAM] Request method: POST\n\r");
  Serial.printf(
      "[TELEGRAM] Request header: Content-Type: "
      "application/x-www-form-urlencoded\n\r");
  Serial.printf("[TELEGRAM] Request header: Content-Length: %lu\n\r",
                static_cast<unsigned long>(body.length()));
  Serial.printf("[TELEGRAM] Request body: %s\n\r", body.c_str());

  esp_http_client_config_t config = {};
  config.url = url.c_str();
  config.timeout_ms = 30000;
  config.crt_bundle_attach = esp_crt_bundle_attach;

  esp_http_client_handle_t client = esp_http_client_init(&config);
  if (client == nullptr)
  {
    Serial.println("[TELEGRAM] HTTP client initialization failed");
    return false;
  }

  const char *failureStage = "setting POST method";
  esp_err_t clientError = esp_http_client_set_method(client, HTTP_METHOD_POST);
  if (clientError == ESP_OK)
  {
    failureStage = "setting Content-Type";
    clientError = esp_http_client_set_header(
        client, "Content-Type", "application/x-www-form-urlencoded");
  }
  if (clientError == ESP_OK)
  {
    failureStage = "opening HTTP request";
    clientError = esp_http_client_open(
        client, static_cast<int>(body.length()));
  }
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
    if (esp_http_client_fetch_headers(client) < 0)
      requestOk = false;
    statusCode = esp_http_client_get_status_code(client);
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

  esp_http_client_close(client);
  esp_http_client_cleanup(client);

  const bool sent = requestOk && statusCode == 200;
  if (sent)
  {
    if (log_detail >= 3) Serial.println("[TELEGRAM] Message sent");
  }
  else if (!requestOk)
  {
    if (clientError != ESP_OK)
      Serial.printf("[TELEGRAM] Request failed while %s (error %d)\n\r",
                    failureStage, static_cast<int>(clientError));
    else
      Serial.printf("[TELEGRAM] Request failed while %s\n\r", failureStage);
  }
  else
  {
    Serial.printf("[TELEGRAM] Message send failed (HTTP %d)\n\r", statusCode);
    if (responseLength > 0)
      Serial.printf("[TELEGRAM] API response: %s\n\r", responseBody);
    else
      Serial.println("[TELEGRAM] API response body unavailable");
  }
  return sent;
}

static void telegramFilename(const char *path, char *filename, size_t size)
{
  if (filename == nullptr || size == 0)
    return;

  const char *name = strrchr(path, '/');
  name = name ? name + 1 : path;
  size_t index = 0;
  while (name[index] != '\0' && index + 1 < size)
  {
    const unsigned char c = static_cast<unsigned char>(name[index]);
    filename[index] = (isalnum(c) || c == '.' || c == '-' || c == '_')
        ? static_cast<char>(c)
        : '_';
    ++index;
  }
  if (index == 0)
  {
    strncpy(filename, "file", size - 1);
    index = (size - 1 < 4) ? size - 1 : 4;
  }
  filename[index] = '\0';
}

static bool sendFileToTelegram(const char *path, const char *message)
{
  if (path == nullptr || path[0] == '\0')
  {
    Serial.println("[TELEGRAM] Invalid file path");
    return false;
  }
  if (message == nullptr)
  {
    Serial.println("[TELEGRAM] Invalid caption");
    return false;
  }

  const char *extension = strrchr(path, '.');
  const bool isJpeg = extension != nullptr &&
      (strcasecmp(extension, ".jpg") == 0 ||
       strcasecmp(extension, ".jpeg") == 0);
  if (!isJpeg)
  {
    Serial.println("[TELEGRAM] Non-JPEG file skipped");
    return false;
  }

  if (!validTelegramTokenParts() || !validTelegramChatId(chat_id))
  {
    Serial.println("[TELEGRAM] Configuration incomplete or invalid");
    return false;
  }

  char botToken[48];
  const int tokenLength = snprintf(botToken, sizeof(botToken), "%s:%s",
                                  tel_token1, tel_token2);
  if (tokenLength <= 0 ||
      static_cast<size_t>(tokenLength) >= sizeof(botToken))
  {
    Serial.println("[TELEGRAM] Bot token length invalid");
    return false;
  }

  File file = SD_MMC.open(path, FILE_READ);
  if (!file)
  {
    Serial.printf("[TELEGRAM] Cannot open received file: %s\n\r", path);
    return false;
  }

  const size_t fileSize = file.size();
  if (fileSize == 0)
  {
    file.close();
    Serial.println("[TELEGRAM] Received file is empty");
    return false;
  }

  char filename[64];
  telegramFilename(path, filename, sizeof(filename));
  const String boundary = "----ESP32LoraFileBoundary";
  String prefix;
  prefix.reserve(256 + strlen(chat_id) + strlen(filename) + strlen(message));
  prefix += "--";
  prefix += boundary;
  prefix += "\r\nContent-Disposition: form-data; name=\"chat_id\"\r\n\r\n";
  prefix += chat_id;
  prefix += "\r\n--";
  prefix += boundary;
  prefix += "\r\nContent-Disposition: form-data; name=\"caption\"\r\n\r\n";
  prefix += message;
  prefix += "\r\n--";
  prefix += boundary;
  prefix += "\r\nContent-Disposition: form-data; name=\"photo";
  prefix += "\"; filename=\"";
  prefix += filename;
  prefix += "\"\r\nContent-Type: image/jpeg\r\n\r\n";
  String suffix = "\r\n--";
  suffix += boundary;
  suffix += "--\r\n";
  const uint64_t contentLength =
      static_cast<uint64_t>(prefix.length()) + fileSize + suffix.length();
  if (contentLength > INT_MAX)
  {
    file.close();
    Serial.println("[TELEGRAM] Multipart request is too large");
    return false;
  }

  char contentType[96];
  snprintf(contentType, sizeof(contentType),
           "multipart/form-data; boundary=%s", boundary.c_str());
  String url = "https://api.telegram.org/bot";
  url += botToken;
  url += "/";
  url += "sendPhoto";
  esp_http_client_config_t config = {};
  config.url = url.c_str();
  config.timeout_ms = 30000;
  config.crt_bundle_attach = esp_crt_bundle_attach;

  esp_http_client_handle_t client = esp_http_client_init(&config);
  if (client == nullptr)
  {
    file.close();
    Serial.println("[TELEGRAM] HTTP client initialization failed");
    return false;
  }

  bool requestOk =
      esp_http_client_set_method(client, HTTP_METHOD_POST) == ESP_OK &&
      esp_http_client_set_header(client, "Content-Type", contentType) == ESP_OK &&
      esp_http_client_open(client, static_cast<int>(contentLength)) == ESP_OK;

  if (requestOk)
    requestOk = telegramWriteAll(client, prefix.c_str(), prefix.length());

  uint8_t buffer[1024];
  size_t fileSent = 0;
  while (requestOk && fileSent < fileSize)
  {
    const size_t remaining = fileSize - fileSent;
    const size_t toRead = remaining < sizeof(buffer) ? remaining : sizeof(buffer);
    const size_t bytesRead = file.read(buffer, toRead);
    if (bytesRead == 0)
    {
      requestOk = false;
      break;
    }
    requestOk = telegramWriteAll(
        client, reinterpret_cast<const char *>(buffer), bytesRead);
    fileSent += bytesRead;
  }

  if (requestOk)
    requestOk = telegramWriteAll(client, suffix.c_str(), suffix.length());

  int statusCode = 0;
  if (requestOk)
  {
    esp_http_client_fetch_headers(client);
    statusCode = esp_http_client_get_status_code(client);
  }

  esp_http_client_close(client);
  esp_http_client_cleanup(client);
  file.close();

  const bool sent = requestOk && statusCode == 200;
  if (sent)
  {
    if (log_detail >= 2)
      Serial.printf("[TELEGRAM] File sent: %s\n\r", filename);
  }
  else
  {
    Serial.printf("[TELEGRAM] File upload failed (HTTP %d)\n\r", statusCode);
  }
  return sent;
}


void traiter_reception_fichier_lora_event(const char *finalPath)
{
  // Point d'entree applicatif appele apres renommage reussi du fichier final.
  Serial.printf("[LORA FILE] Evenement: fichier recu et finalise: %s\n\r",
                (finalPath != NULL && finalPath[0] != '\0')
                    ? finalPath
                    : "(chemin indisponible)");

    char filename[64];
    telegramFilename(finalPath != nullptr ? finalPath : "", filename,
                     sizeof(filename));
    char message[96];
    snprintf(message, sizeof(message), "Detection Catalane : %s", filename);
    sendFileToTelegram(finalPath, message);
}

void envoi_message_telegram()
{
  sendMsgToTelegram("Test Catalane : ");
}