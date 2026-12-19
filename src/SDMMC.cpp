
#include <Arduino.h>
#include <ctype.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <vector>
#include <algorithm>

#include "variables.h"

#include "FS.h"
#include "SD_MMC.h"
#include <ESPAsyncWebServer.h>

#include "camera_pins.h"
#include "LPC/lpc.h"
#include "camera.h"
#include "SDMMC.h"

#include <HTTPClient.h>
#include <WiFi.h>
#include <esp_wifi.h>

//#include "header.h"
//#include "esp_jpg_decode.h"

uint8_t reduc_image(fs::FS &fs, uint8_t* jpg_buf, size_t fileSize, const char *path1, uint16_t newsize, uint16_t quality);
bool getJpegSize(uint8_t *buf, size_t len, uint16_t &w, uint16_t &h);
uint8_t encode_lpc2(const lpc_settings_t &settings, uint8_t * jpg_bu, size_t jpg_len, const char*path1);
uint8_t encode_lpc3(const char *path_in, const lpc_settings_t &settings);

char path_c[80];
char path_lpc[128] = {0};
uint8_t code_encod = 'H';
uint16_t val_imS=0, val_widS=0, val_compS=0;
extern TimerHandle_t xTimer_Securite;


// HTML page for SD explorer
const char sd_explorer_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="fr">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Explorateur SD</title>
    <style>
        body { font-family: Arial, sans-serif; background: #181818; color: #EFEFEF; margin: 0; padding: 10px; }
        .header { display: flex; gap: 10px; margin-bottom: 10px; }
        .header button { padding: 5px 10px; background: #363636; color: #EFEFEF; border: 1px solid #555; cursor: pointer; }
        .header button:hover { background: #555; }
        table { width: 100%; border-collapse: collapse; }
        th, td { border: 1px solid #555; padding: 5px; text-align: left; }
        th { background: #363636; }
        .icon { width: 20px; height: 20px; display: inline-block; margin-right: 5px; }
        .dir-icon { background: url('data:image/svg+xml,<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path fill="%23FFD700" d="M10 4H4c-1.1 0-1.99.9-1.99 2L2 18c0 1.1.89 2 2 2h16c1.1 0 2-.9 2-2V8c0-1.1-.9-2-2-2h-8l-2-2z"/></svg>') no-repeat center; }
        .file-icon { background: url('data:image/svg+xml,<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path fill="%23FFFFFF" d="M14,2H6A2,2 0 0,0 4,4V20A2,2 0 0,0 6,22H18A2,2 0 0,0 20,20V8L14,2M18,20H6V4H13V9H18V20Z"/></svg>') no-repeat center; }
        .action-icon { width: 16px; height: 16px; cursor: pointer; margin: 0 2px; }
        .open-icon { background: url('data:image/svg+xml,<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path fill="%2300FF00" d="M12 2C6.48 2 2 6.48 2 12s4.48 10 10 10 10-4.48 10-10S17.52 2 12 2zm-2 15l-5-5 1.41-1.41L10 14.17l7.59-7.59L19 8l-9 9z"/></svg>') no-repeat center; }
        .download-icon { background: url('data:image/svg+xml,<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path fill="%2300FF00" d="M19 9h-4V3H9v6H5l7 7 7-7zM5 18v2h14v-2H5z"/></svg>') no-repeat center; }
        .delete-icon { background: url('data:image/svg+xml,<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path fill="%23FF0000" d="M6 19c0 1.1.9 2 2 2h8c1.1 0 2-.9 2-2V7H6v12zM19 4h-3.5l-1-1h-5l-1 1H5v2h14V4z"/></svg>') no-repeat center; }
        .rename-icon { background: url('data:image/svg+xml,<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path fill="%23FFFF00" d="M3 17.25V21h3.75L17.81 9.94l-3.75-3.75L3 17.25zM20.71 7.04c.39-.39.39-1.02 0-1.41l-2.34-2.34c-.39-.39-1.02-.39-1.41 0l-1.83 1.83 3.75 3.75 1.83-1.83z"/></svg>') no-repeat center; }
        .move-icon { background: url('data:image/svg+xml,<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path fill="%2300FFFF" d="M16 17.01V10h-2v7.01h-3L15 21l4-3.99h-3zM9 3L5 6.99h3V14h2V6.99h3L9 3z"/></svg>') no-repeat center; }
        .sd-icon { display: inline-block;    font-weight: bold; }
        .clickable { cursor: pointer; color: #00FFFF; }
    </style>
</head>
<body>
    <div class="header">
        <button title="Accueil" onclick="location.href='/'">&#8962;</button>
        <button title="Actualiser" onclick="location.reload()">&#8635;</button>
        <button title="Vider le répertoire" onclick="clearDir()">&#128465;</button>
        <button title="Caméra" onclick="location.href='/cam'">&#128247;</button>
        <button id="createDir">Créer Répertoire</button>
        <button id="goUp">Niveau Supérieur</button>
    </div>
    <table id="fileTable">
        <thead>
            <tr>
                <th>Type</th>
                <th>Nom</th>
                <th>Date Modification</th>
                <th>Taille</th>
                <th>Actions</th>
            </tr>
        </thead>
        <tbody id="fileList">
        </tbody>
    </table>

    <script>
		let url = new URL(window.location.href)
        let currentPath = url.searchParams.get("path") || '/';

        function loadDirectory(path) {
            currentPath = path;
            fetch(`/getSD?action=1&path=${encodeURIComponent(path)}&fs=SD_MMC`)
                .then(response => response.json())
                .then(data => {
					url.searchParams.set("path", path);
					history.pushState({}, '', url.href)

                    const tbody = document.getElementById('fileList');
                    tbody.innerHTML = '';
                    data.forEach(item => {
                        const row = document.createElement('tr');
                        const iconClass = item.isDir ? 'dir-icon' : 'file-icon';
                        const size = item.isDir ? '-' : formatSize(item.size);
                        const date = new Date(item.mtime * 1000).toLocaleString();
                        row.innerHTML = `
                            <td><div class="icon ${iconClass}"></div></td>
                            <td class="clickable" onclick="openItem('${item.name}', ${item.isDir})">${item.name}</td>
                            <td>${date}</td>
                            <td>${size}</td>
                            <td>
                                <div class="icon open-icon action-icon" onclick="openItem('${item.name}', ${item.isDir})"></div>
                                ${!item.isDir ? '<div class="icon download-icon action-icon" onclick="downloadFile(\'' + item.name + '\')"></div>' : ''}
                                <div class="icon delete-icon action-icon" onclick="deleteItem('${item.name}', ${item.isDir})"></div>
                                <div class="icon rename-icon action-icon" onclick="renameItem('${item.name}')"></div>
                                <div class="icon move-icon action-icon" onclick="moveItem('${item.name}')"></div>
                                <div class="icon sd-icon action-icon" onclick="reducItem('${item.name}')">R</div>
                                <div class="icon sd-icon action-icon" onclick="encodItem('${item.name}')">E</div>
                                <div class="icon sd-icon action-icon" onclick="decodItem('${item.name}')">D</div>
                                <div class="icon sd-icon action-icon" onclick="SendFile('${item.name}')">S</div>
                                <div class="icon sd-icon action-icon" onclick="compressItem('${item.name}')">Co</div>
                            </td>
                        `;
                        tbody.appendChild(row);
                        if (!item.isDir) {
                            const editIcon = document.createElement('div');
                            editIcon.className = 'sd-icon action-icon';
                            editIcon.title = 'Éditer le fichier texte';
                            editIcon.textContent = '📝';
                            editIcon.addEventListener('click', () => editTextFile(item.name));
                            row.lastElementChild.appendChild(editIcon);
                        }
                    });
                })
                .catch(error => console.error('Error loading directory:', error));
        }

        function joinPath(dir, name) {
            const cleanDir = dir.endsWith('/') && dir.length > 1 ? dir.slice(0, -1) : dir;
            const cleanName = name.startsWith('/') ? name.slice(1) : name;
            if (cleanDir === '/') return `/${cleanName}`;
            return `${cleanDir}/${cleanName}`;
        }

        function openItem(name, isDir) {
            const fullPath = joinPath(currentPath, name);
            if (isDir) {
                loadDirectory(fullPath);
            } else {
                window.open(`/getSD?action=2&path=${encodeURIComponent(fullPath)}&fs=SD_MMC`);
            }
        }

        function downloadFile(name) {
            const fullPath = joinPath(currentPath, name);
            window.open(`/getSD?action=3&path=${encodeURIComponent(fullPath)}&fs=SD_MMC`);
        }

        function editTextFile(name) {
            const fullPath = joinPath(currentPath, name);
            window.location.href = `/editText?path=${encodeURIComponent(fullPath)}`;
        }

        function deleteItem(name, isDir) {
            const fullPath = joinPath(currentPath, name);
            if (confirm(`Supprimer ${isDir ? 'le répertoire' : 'le fichier'} ${name} ?`)) {
                fetch(`/setSD?action=2&path=${encodeURIComponent(fullPath)}&fs=SD_MMC&out=`)
                    .then(response => {
                        if (response.ok) {
                            loadDirectory(currentPath);
                        } else {
                            alert('Erreur lors de la suppression');
                        }
                    });
            }
        }

        function clearDir() {
            if (confirm('Supprimer tout le contenu de ce répertoire ?')) {
                fetch(`/setSD?action=8&path=${encodeURIComponent(currentPath)}&fs=SD_MMC&out=`)
                    .then(response => {
                        if (response.ok) loadDirectory(currentPath);
                        else alert('Erreur lors du vidage du répertoire');
                    });
            }
        }

        function renameItem(name) {
            const newName = prompt('Nouveau nom:', name);
            if (newName && newName !== name) {
                const oldPath = joinPath(currentPath, name);
                const newPath = joinPath(currentPath, newName);
                fetch(`/setSD?action=3&path=${encodeURIComponent(oldPath)}&fs=SD_MMC&out=${encodeURIComponent(newPath)}`)
                    .then(response => {
                        if (response.ok) {
                            loadDirectory(currentPath);
                        } else {
                            alert('Erreur lors du renommage');
                        }
                    });
            }
        }

        function moveItem(name) {
            const dest = prompt('Destination (chemin complet):', currentPath);
            if (dest) {
                const srcPath = joinPath(currentPath, name);
                const destPath = joinPath(dest, name);
                fetch(`/setSD?action=4&path=${encodeURIComponent(srcPath)}&fs=SD_MMC&out=${encodeURIComponent(destPath)}`)
                    .then(response => {
                        if (response.ok) {
                            loadDirectory(currentPath);
                        } else {
                            alert('Erreur lors du déplacement');
                        }
                    });
            }
        }

        function reducItem(name) {
            const input = prompt('Format: largeur,qualité (ex: 800,30)', '500,30');
            if (input) {
                const srcPath = joinPath(currentPath, name);
                fetch(`/setSD?action=5&path=${encodeURIComponent(srcPath)}&fs=SD_MMC&out=${encodeURIComponent(input)}`)
                    .then(response => 
                      response.text().then(text => {
                        if (response.ok) {
                            loadDirectory(currentPath);
                        } else {
                            alert("Erreur réduction : code: " + text);
                        }
                      })
                    );
            }
        }

        function encodItem(name) {
            const codeGlobal = prompt('Code:', 'C');
            if (codeGlobal >= 'A' && codeGlobal <= 'Z') {
              const srcPath = joinPath(currentPath, name);
              fetch(`/setSD?action=6&path=${encodeURIComponent(srcPath)}&fs=SD_MMC&out=${encodeURIComponent(codeGlobal)}`)
                  .then(response =>
                    response.text().then(text => {
                      if (response.ok) {
                          loadDirectory(currentPath);
                      } else {
                          alert("Erreur encodage : code: " + text);
                      }
                    })
                  );
            }
        }

        function decodItem(name) {
            const srcPath = joinPath(currentPath, name);
            fetch(`/setSD?action=9&path=${encodeURIComponent(srcPath)}&fs=SD_MMC&out=`)
                .then(response =>
                  response.text().then(text => {
                    if (response.ok) {
                        loadDirectory(currentPath);
                    } else {
                        alert("Erreur décodage : code: " + text);
                    }
                  })
                );
        }

        function SendFile(name) {
            const srcPath = joinPath(currentPath, name);
            fetch(`/setSD?action=10&path=${encodeURIComponent(srcPath)}&fs=SD_MMC&out=`)
                .then(response =>
                  response.text().then(text => {
                    if (response.ok) {
                        loadDirectory(currentPath);
                    } else {
                        alert("Erreur envoi : code: " + text);
                    }
                  })
                );
        }

        function compressItem(name) {
            const input = prompt(
                'Largeur,qualité (ex: 800,30 pour 800 px et une qualité de 30)',
                '800,30'
            );
            if (input === null) {
                return;
            }
            const match = input.trim().match(/^(\d+)[,.](\d{1,2})$/);
            if (!match) {
                alert('Format invalide. Saisissez largeur,qualité, par exemple 800,30.');
                return;
            }
            const width = Number(match[1]);
            const quality = Number(match[2]);
            if (!Number.isInteger(width) || width < 2 || width > 2500 || width % 2 !== 0 ||
                !Number.isInteger(quality) || quality < 1 || quality > 100) {
                alert('La largeur doit être paire, comprise entre 2 et 2500, et la qualité entre 1 et 100.');
                return;
            }
            const out = `${width},${quality}`;
            const srcPath = joinPath(currentPath, name);
            fetch(`/setSD?action=7&path=${encodeURIComponent(srcPath)}&fs=SD_MMC&out=${encodeURIComponent(out)}`)
                .then(response =>
                  response.text().then(text => {
                    if (response.ok) {
                        loadDirectory(currentPath);
                    } else {
                        alert("Erreur compression : code: " + text);
                    }
                  })
                );
        }
        
        document.getElementById('createDir').onclick = () => {
            const dirName = prompt('Nom du nouveau répertoire:');
            if (dirName) {
                const path = joinPath(currentPath, dirName);
                fetch(`/setSD?action=1&path=${encodeURIComponent(path)}&fs=SD_MMC&out=`)
                    .then(response => {
                        if (response.ok) {
                            loadDirectory(currentPath);
                        } else {
                            alert('Erreur lors de la création');
                        }
                    });
            }
        };

        document.getElementById('goUp').onclick = () => {
            if (currentPath !== '/') {
                const parts = currentPath.split('/');
                parts.pop();
                const upPath = parts.length === 1 ? '/' : parts.join('/');
                loadDirectory(upPath);
            }
        };

        function formatSize(bytes) {
            if (bytes === 0) return '0 B';
            const k = 1024;
            const sizes = ['B', 'KB', 'MB', 'GB'];
            const i = Math.floor(Math.log(bytes) / Math.log(k));
            return parseFloat((bytes / Math.pow(k, i)).toFixed(2)) + ' ' + sizes[i];
        }

        loadDirectory(currentPath);
    </script>
</body>
</html>
)rawliteral";

const char sd_text_editor_html[] PROGMEM = R"sdedit(
<!DOCTYPE html>
<html lang="fr">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Éditeur texte SD</title>
  <style>
    body { font-family: Arial, sans-serif; background: #181818; color: #eee;
           margin: auto; padding: 16px; max-width: 900px; }
    a, button { color: #8fc7ff; }
    textarea { box-sizing: border-box; width: 100%; min-height: 65vh; margin: 12px 0;
               padding: 12px; background: #101820; color: #eee;
               border: 1px solid #59636e; font: 14px/1.5 monospace; }
    button { padding: 8px 14px; margin-right: 8px; background: #363636;
             border: 1px solid #777; cursor: pointer; }
    button:focus, textarea:focus { outline: 2px solid #8fc7ff; outline-offset: 2px; }
    #status { min-height: 1.5em; }
  </style>
</head>
<body>
  <p><a id="cancel" href="/sd">Annuler et revenir à l'explorateur SD</a></p>
  <h1 id="file-name">Éditeur texte SD</h1>
  <p>Fichiers texte uniquement, 8192 octets maximum.</p>
  <label for="content">Contenu</label>
  <textarea id="content" spellcheck="false" aria-describedby="status" disabled></textarea>
  <button id="save" type="button" disabled>Enregistrer</button>
  <p id="status" role="status" aria-live="polite"></p>
  <script>
    const path = new URLSearchParams(location.search).get('path');
    const editor = document.getElementById('content');
    const status = document.getElementById('status');
    const saveButton = document.getElementById('save');

    async function loadFile() {
      if (!path) {
        status.textContent = 'Chemin de fichier manquant.';
        return;
      }
      document.getElementById('file-name').textContent = path;
      const lastSlash = path.lastIndexOf('/');
      const parentPath = lastSlash <= 0 ? '/' : path.slice(0, lastSlash);
      document.getElementById('cancel').href =
        `/sd?path=${encodeURIComponent(parentPath)}`;
      status.textContent = 'Lecture du fichier…';
      try {
        const response = await fetch(
          `/readTextFile?path=${encodeURIComponent(path)}`, { cache: 'no-store' }
        );
        const text = await response.text();
        if (!response.ok) {
          status.textContent = `${text || 'Lecture impossible'} (${response.status})`;
          return;
        }
        editor.value = text;
        editor.disabled = false;
        saveButton.disabled = false;
        status.textContent = 'Fichier chargé.';
      } catch (error) {
        status.textContent = `Erreur de lecture : ${error.message}`;
      }
    }

    async function saveFile() {
      if (!path) return;
      status.textContent = 'Enregistrement…';
      const form = new URLSearchParams();
      form.set('path', path);
      form.set('content', editor.value);
      try {
        const response = await fetch('/writeTextFile', {
          method: 'POST',
          headers: { 'Content-Type': 'application/x-www-form-urlencoded;charset=UTF-8' },
          body: form
        });
        const message = await response.text();
        status.textContent = response.ok
          ? message
          : `${message || 'Enregistrement impossible'} (${response.status})`;
      } catch (error) {
        status.textContent = `Erreur d'enregistrement : ${error.message}`;
      }
    }

    saveButton.addEventListener('click', saveFile);
    loadFile();
  </script>
</body>
</html>
)sdedit";

  //#include "io_extension.h"

// Default pins for ESP-S3
// Warning: ESP32-S3-WROOM-2 is using most of the default GPIOs (33-37) to interface with on-board OPI flash.
//   If the SD_MMC is initialized with default pins it will result in rebooting loop - please
//   reassign the pins elsewhere using the mentioned command `setPins`.
// Note: ESP32-S3-WROOM-1 does not have GPIO 33 and 34 broken out.
// Note: if it's ok to use default pins, you do not need to call the setPins

/*#ifdef ESP32_v1
  int clk = 14;
  int cmd = 15;
  int d0 = 2;
#endif
#ifdef ESP32_S3
  int clk = 47; //16;
  int cmd = 21; //43;
  int d0 = 48; //44;
#endif*/

extern AsyncWebServer server;

String getContentType(const String& filename) {

  if (filename.endsWith(".html") || filename.endsWith(".htm")) return "text/html";
  if (filename.endsWith(".css")) return "text/css";
  if (filename.endsWith(".js")) return "application/javascript";

  if (filename.endsWith(".png")) return "image/png";
  if (filename.endsWith(".gif")) return "image/gif";
  if (filename.endsWith(".jpg") || filename.endsWith(".jpeg")) return "image/jpeg";
  if (filename.endsWith(".svg")) return "image/svg+xml";
  if (filename.endsWith(".ico")) return "image/x-icon";

  if (filename.endsWith(".mp4")) return "video/mp4";
  if (filename.endsWith(".mpeg") || filename.endsWith(".mpg")) return "video/mpeg";
  if (filename.endsWith(".avi")) return "video/x-msvideo";
  if (filename.endsWith(".lpc")) return "application/x-lpc";

  if (filename.endsWith(".mp3")) return "audio/mpeg";
  if (filename.endsWith(".wav")) return "audio/wav";

  if (filename.endsWith(".pdf")) return "application/pdf";
  if (filename.endsWith(".json")) return "application/json";
  if (filename.endsWith(".txt")) return "text/plain";

  return "application/octet-stream"; // fallback
}

uint8_t listDir(fs::FS &fs, const char *dirname, uint8_t levels) {
  Serial.printf("Listing directory: %s\n\r", dirname);

  File root = fs.open(dirname);
  if (!root) {
    Serial.println("Failed to open directory\n\r");
    return 1;
  }
  if (!root.isDirectory()) {
    Serial.println("Not a directory\n\r");
    return 2;
  }

  File file = root.openNextFile();
  while (file) {
    if (file.isDirectory()) {
      Serial.print("  DIR : ");
      Serial.println(file.name());
      if (levels) {
        listDir(fs, file.path(), levels - 1);
      }
    } else {
      Serial.print("  FILE: ");
      Serial.print(file.name());
      Serial.print("  SIZE: ");
      Serial.println(file.size());
    }
    file = root.openNextFile();
  }
  return 0;
}

bool createDir(fs::FS &fs, const char *path) {
    String current = "";
    String fullPath = String(path);

    for (int i = 0; i < fullPath.length(); i++) {
        char c = fullPath[i];

        // éviter double slash
        if (c == '/' && current.endsWith("/")) continue;

        current += c;

        // créer uniquement si ce n'est pas le dernier caractère
        if ((c == '/' && current.length() > 1) || i == fullPath.length() - 1) {

            // supprimer slash final temporairement
            String dir = current;
            if (dir.endsWith("/") && dir.length() > 1) {
                dir.remove(dir.length() - 1);
            }

            if (!fs.exists(dir)) {
                if (!fs.mkdir(dir)) {
                    Serial.println("Erreur mkdir: " + dir);
                    return false;
                }
            }
        }
    }
    return true;
}

/*uint8_t createDir(fs::FS &fs, const char *path) {
  Serial.printf("Creating Dir: %s\n", path);
  if (fs.mkdir(path)) {
    Serial.println("Dir created");
    return 0;
  } else {
    Serial.println("mkdir failed");
    return 1;
  }
}*/

uint8_t removeDir(fs::FS &fs, const char *path) {
  Serial.printf("Removing Dir: %s\n\r", path);
  if (fs.rmdir(path)) {
    Serial.println("Dir removed");
    return 0;
  } else {
    Serial.println("rmdir failed");
    return 1;
  }
}

uint8_t readFile(fs::FS &fs, const char *path) {
  Serial.printf("Reading file: %s\n\r", path);

  File file = fs.open(path);
  if (!file) {
    Serial.println("Failed to open file for reading");
    return 1;
  }

  Serial.print("Read from file: ");
  while (file.available()) {
    Serial.write(file.read());
  }
  return 0;
}

uint8_t writeFile(fs::FS &fs, const char *path, const uint8_t *buf, size_t len)
{
  //Serial.printf("Writing JPEG: %s\n", path);

  // Ensure parent directory exists (create if missing)
  {
    String sp = String(path);
    int lastSlash = sp.lastIndexOf('/');
    if (lastSlash > 0) {
      String parent = sp.substring(0, lastSlash);
      if (!fs.exists(parent)) {
        createDir(fs, parent.c_str());
      }
    }
  }

  File file = fs.open(path, FILE_WRITE);
  if (!file)
  {
    Serial.println("Failed to open file for writing");
    return 1;
  }

  size_t written = file.write(buf, len);
  uint8_t res=2;

  if (written == len)
  {
    //Serial.println("JPEG written successfully");
    res=0;
  }
  else
  {
    Serial.printf("Write failed: %u/%u bytes\n\r", written, len);
  }

  file.close();
  return res;
}


uint8_t appendFile(fs::FS &fs, const char *path, const uint8_t *buf, size_t len)
{
  if (log_detail>=4) Serial.printf("Appending to file: %s\n\r", path);

  // Ensure parent directory exists (create if missing)
  {
    String sp = String(path);
    int lastSlash = sp.lastIndexOf('/');
    if (lastSlash > 0) {
      String parent = sp.substring(0, lastSlash);
      if (!fs.exists(parent)) {
        createDir(fs, parent.c_str());
      }
    }
  }

  File file = fs.open(path, FILE_APPEND);
  if (!file)
  {
    Serial.println("Failed to open file for appending");
    return 1;
  }

  size_t written = file.write(buf, len);
  uint8_t res=2;

  if (written == len)
  {
     if (log_detail>=4) Serial.printf("Appended %u bytes\n\r", written);
    res = 0;
  }
  else
  {
    Serial.printf("Append failed: %u/%u bytes\n\r", written, len);
  }

  file.close();
  return res;
}

uint8_t renameFile(fs::FS &fs, const char *path1, const char *path2) {
  Serial.printf("Renaming file %s to %s\n\r", path1, path2);
  if (fs.rename(path1, path2)) {
    Serial.println("File renamed");
    return 0;
  } else {
    Serial.println("Rename failed");
    return 1;
  }
}

uint8_t deleteFile(fs::FS &fs, const char *path) {
  Serial.printf("Deleting file: %s\n\r", path);
  if (fs.remove(path)) {
    Serial.println("File deleted");
    return 0;
  } else {
    Serial.println("Delete failed");
    return 1;
  }
}

uint8_t clearDir(fs::FS &fs, const char *path) {
  File dir = fs.open(path);
  if (!dir || !dir.isDirectory()) return 1;
  File entry = dir.openNextFile();
  while (entry) {
    String child = entry.path();
    bool ok = entry.isDirectory() ? (clearDir(fs, child.c_str()) == 0 && fs.rmdir(child.c_str()))
                                  : fs.remove(child.c_str());
    entry = dir.openNextFile();
    if (!ok) return 1;
  }
  return 0;
}


//1:fichier/lecture invalide, 2;malloc pas ok, 3:size pas ok, 4:jpeg decode failed, 5:reduction not needed, 6:malloc small failed, 7:jpeg encode failed, 8:fichier non ecrit
uint8_t reducFile(fs::FS &fs, const char *path1, uint16_t size, uint16_t quality)
{

    if ((quality>100) || (size>1600)) {
      Serial.println("Invalid parameters");
      return 10;
    }
    // --- 1. ouvrir fichier source ---
    File inFile = fs.open(path1, FILE_READ);
    if (!inFile) {
        Serial.println("Failed to open input file");
        return 1;
    }

    size_t fileSize = inFile.size();

    uint8_t* jpg_buf = (uint8_t*)malloc(fileSize);

    if (!jpg_buf) {
        Serial.println("Malloc failed");
        inFile.close();
        return 2;
    }

    size_t bytesRead = inFile.read(jpg_buf, fileSize);
    inFile.close();
    if (bytesRead != fileSize) {
        Serial.printf("Erreur lecture JPEG: lu %u sur %u octets\n\r",
                      (unsigned)bytesRead, (unsigned)fileSize);
        free(jpg_buf);
        return 1;
    }

    uint8_t res = reduc_image(fs, jpg_buf, fileSize, path1, size, quality);
    return res;

}

uint8_t sauve_image(fs::FS &fs, const char *newPath, uint8_t *jpg_out, size_t jpg_len)
{
    // --- 8. écrire fichier ---
    // Ensure parent directory exists (create if missing)
    {
      String sp = String(newPath);
      int lastSlash = sp.lastIndexOf('/');
      if (lastSlash > 0) {
        String parent = sp.substring(0, lastSlash);
        if (!fs.exists(parent)) {
          createDir(fs, parent.c_str());
        }
      }
    }

    File outFile = fs.open(newPath, FILE_WRITE);
    if (!outFile) {
        Serial.println("Failed to open output file");
        free(jpg_out);
        return 8;
    }

    outFile.write(jpg_out, jpg_len);
    outFile.close();
    free(jpg_out);

    if (log_detail >= 3) Serial.printf("File saved: %s\n\r", newPath);

    return 0;
}

uint8_t testFileIO(fs::FS &fs, const char *path) {
  File file = fs.open(path);
  static uint8_t buf[512];
  size_t len = 0;
  uint32_t start = millis();
  uint32_t end = start;
  if (file) {
    len = file.size();
    size_t flen = len;
    start = millis();
    while (len) {
      size_t toRead = len;
      if (toRead > 512) {
        toRead = 512;
      }
      file.read(buf, toRead);
      len -= toRead;
    }
    end = millis() - start;
    Serial.printf("%u bytes read for %u ms\n\r", flen, end);
    file.close();
  } else {
    Serial.println("Failed to open file for reading");
  }

  file = fs.open(path, FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing");
    return 1;
  }

  size_t i;
  start = millis();
  for (i = 0; i < 2048; i++) {
    file.write(buf, 512);
  }
  end = millis() - start;
  Serial.printf("%u bytes written for %u ms\n\r", 2048 * 512, end);
  file.close();
  return 0;
}

static constexpr size_t SD_TEXT_EDITOR_MAX_SIZE = 8192;

static bool chemin_sd_texte_valide(const String &chemin)
{
  return chemin.length() > 1 && chemin.length() <= 240 &&
         chemin[0] == '/' && chemin.indexOf("..") < 0 &&
         chemin.indexOf('\\') < 0;
}

static bool contenu_sd_texte_valide(const String &contenu)
{
  for (size_t i = 0; i < contenu.length(); ++i)
  {
    const uint8_t caractere = static_cast<uint8_t>(contenu[i]);
    if ((caractere < 0x20) && (caractere != '\n') &&
        (caractere != '\r') && (caractere != '\t'))
      return false;
  }
  return true;
}

static bool recuperer_sauvegarde_sd(const String &chemin)
{
  const String sauvegarde = chemin + ".edit.bak";
  if (!SD_MMC.exists(sauvegarde))
    return true;
  if (SD_MMC.exists(chemin))
    return SD_MMC.remove(sauvegarde);
  return SD_MMC.rename(sauvegarde, chemin);
}

static bool lire_fichier_sd_texte(const String &chemin, String &contenu,
                                  uint16_t &code_http)
{
  if (!chemin_sd_texte_valide(chemin))
  {
    code_http = 400;
    return false;
  }
  if (!recuperer_sauvegarde_sd(chemin))
  {
    code_http = 500;
    return false;
  }

  File fichier = SD_MMC.open(chemin, FILE_READ);
  if (!fichier)
  {
    code_http = SD_MMC.exists(chemin) ? 500 : 404;
    return false;
  }
  if (fichier.isDirectory())
  {
    fichier.close();
    code_http = 400;
    return false;
  }

  const size_t taille = fichier.size();
  if (taille > SD_TEXT_EDITOR_MAX_SIZE)
  {
    fichier.close();
    code_http = 413;
    return false;
  }

  String nouveau_contenu;
  nouveau_contenu.reserve(taille);
  for (size_t i = 0; i < taille; ++i)
  {
    const int valeur = fichier.read();
    if (valeur < 0)
    {
      fichier.close();
      code_http = 500;
      return false;
    }
    nouveau_contenu += static_cast<char>(valeur);
  }
  fichier.close();
  if (!contenu_sd_texte_valide(nouveau_contenu))
  {
    code_http = 415;
    return false;
  }

  contenu = nouveau_contenu;
  code_http = 200;
  return true;
}

static bool ecrire_fichier_sd_texte(const String &chemin, const String &contenu,
                                    uint16_t &code_http)
{
  if (!chemin_sd_texte_valide(chemin))
  {
    code_http = 400;
    return false;
  }
  if (contenu.length() > SD_TEXT_EDITOR_MAX_SIZE)
  {
    code_http = 413;
    return false;
  }
  if (!contenu_sd_texte_valide(contenu))
  {
    code_http = 415;
    return false;
  }

  String contenu_actuel;
  if (!lire_fichier_sd_texte(chemin, contenu_actuel, code_http))
    return false;

  const String temporaire = chemin + ".edit.tmp";
  const String sauvegarde = chemin + ".edit.bak";
  if (SD_MMC.exists(temporaire) && !SD_MMC.remove(temporaire))
  {
    code_http = 500;
    return false;
  }

  File fichier = SD_MMC.open(temporaire, FILE_WRITE);
  if (!fichier)
  {
    code_http = 500;
    return false;
  }
  const size_t ecrits = fichier.write(
      reinterpret_cast<const uint8_t *>(contenu.c_str()), contenu.length());
  fichier.flush();
  fichier.close();
  if (ecrits != contenu.length())
  {
    SD_MMC.remove(temporaire);
    code_http = 500;
    return false;
  }

  if (!SD_MMC.rename(chemin, sauvegarde))
  {
    SD_MMC.remove(temporaire);
    code_http = 500;
    return false;
  }
  if (!SD_MMC.rename(temporaire, chemin))
  {
    if (!SD_MMC.rename(sauvegarde, chemin))
      Serial.println("[SD] Impossible de restaurer le fichier apres echec d'edition");
    SD_MMC.remove(temporaire);
    code_http = 500;
    return false;
  }

  if (SD_MMC.exists(sauvegarde) && !SD_MMC.remove(sauvegarde))
    Serial.println("[SD] Ancien fichier conserve avec le suffixe .edit.bak");
  code_http = 200;
  return true;
}

static bool autoriser_modification_sd(AsyncWebServerRequest *request)
{
  const IPAddress clientIP = request->client()->remoteIP();
  if ((clientIP[0] == 192) && (clientIP[1] == 168) &&
      (clientIP[3] != 1))
  {
    #ifndef Sans_securite
      if (xTimer_Securite != nullptr)
      {
        xTimerStop(xTimer_Securite, 100);
        xTimerChangePeriod(
            xTimer_Securite, (uint32_t)2 * 60 * (1000 / portTICK_PERIOD_MS),
            100);
        xTimerStart(xTimer_Securite, 100);
      }
    #endif
    cpt_securite = 1;
  }
  return cpt_securite != 0;
}

void server_routes_SDCARD()
{
  struct Item {
    String name;
    bool isDir;
    time_t mtime;
    size_t size;
  };

  server.on("/sd", HTTP_GET, [](AsyncWebServerRequest *request) {
    autoriser_modification_sd(request);
    request->send(200, "text/html", sd_explorer_html);
  });

  server.on("/editText", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!request->hasParam("path") ||
        !chemin_sd_texte_valide(request->getParam("path")->value()))
    {
      request->send(400, "text/plain", "Chemin de fichier invalide");
      return;
    }
    request->send(200, "text/html", sd_text_editor_html);
  });

  server.on("/readTextFile", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!request->hasParam("path"))
    {
      request->send(400, "text/plain", "Chemin de fichier manquant");
      return;
    }

    String contenu;
    uint16_t code_http;
    if (!lire_fichier_sd_texte(request->getParam("path")->value(),
                               contenu, code_http))
    {
      const char *message = code_http == 404 ? "Fichier introuvable" :
                            code_http == 413 ? "Fichier trop volumineux (8192 octets maximum)" :
                            code_http == 415 ? "Le fichier n'est pas un fichier texte" :
                            code_http == 400 ? "Chemin de fichier invalide" :
                                               "Erreur de lecture sur la carte SD";
      request->send(code_http, "text/plain", message);
      return;
    }
    request->send(200, "text/plain; charset=utf-8", contenu);
  });

  server.on("/writeTextFile", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (request->contentLength() > 32768U)
    {
      request->send(413, "text/plain", "Requete trop volumineuse");
      return;
    }
    if (!request->hasParam("path", true) ||
        !request->hasParam("content", true))
    {
      request->send(400, "text/plain", "Chemin ou contenu manquant");
      return;
    }

    if (!autoriser_modification_sd(request))
    {
      request->send(403, "text/plain", "Modifications SD non autorisees");
      return;
    }

    const String chemin = request->getParam("path", true)->value();
    const String contenu = request->getParam("content", true)->value();
    uint16_t code_http;
    if (!ecrire_fichier_sd_texte(chemin, contenu, code_http))
    {
      const char *message = code_http == 413 ? "Fichier trop volumineux (8192 octets maximum)" :
                            code_http == 415 ? "Le contenu n'est pas du texte" :
                            code_http == 400 ? "Chemin de fichier invalide" :
                            code_http == 404 ? "Fichier introuvable" :
                                               "Erreur d'ecriture sur la carte SD";
      request->send(code_http, "text/plain", message);
      return;
    }
    request->send(200, "text/plain", "Fichier enregistré.");
  });

  server.on("/getSD", HTTP_GET, [](AsyncWebServerRequest *request) {
    int action = request->getParam("action")->value().toInt();
    String path = request->getParam("path")->value();
    String fs_str = request->getParam("fs")->value();
    fs::FS &fs = SD_MMC; // Assuming fs is SD_MMC

    // Normalize path for SD_MMC: ESP32 mounts SD_MMC at "/sdcard" by default.
    /*if (fs_str == "SD_MMC") {
      const String mountPoint = "/sdcard";
      if (path == "/") {
        path = mountPoint;
      } else if (!path.startsWith(mountPoint)) {
        path = mountPoint + path;
      }
    }*/

    if (action == 1)
    { // Read directory
      File root = fs.open(path);
      if (!root || !root.isDirectory()) {
        request->send(404, "text/plain", "Directory not found");
        return;
      }

      auto normalizeName = [&](const String &fullName) {
        String name = fullName;
        if (path != "/" && name.startsWith(path)) {
          name = name.substring(path.length());
        }
        if (name.startsWith("/")) {
          name = name.substring(1);
        }
        return name;
      };

      String json = "[";
      File file = root.openNextFile();
      std::vector<Item> items;
      while (file) {
        Item item;
        item.name = normalizeName(String(file.name()));
        item.isDir = file.isDirectory();
        item.mtime = file.getLastWrite();
        item.size = item.isDir ? 0 : file.size();
        items.push_back(item);
        file = root.openNextFile();
      }
      // Sort by mtime descending
      std::sort(items.begin(), items.end(), [](const Item &a, const Item &b) {
        return a.mtime > b.mtime;
      });
      for (size_t i = 0; i < items.size(); i++) {
        if (i > 0) json += ",";
        json += "{\"name\":\"" + items[i].name + "\",\"isDir\":" + (items[i].isDir ? "true" : "false") + ",\"mtime\":" + String(items[i].mtime) + ",\"size\":" + String(items[i].size) + "}";
      }
      json += "]";
      request->send(200, "application/json", json);
    }
    else if (action == 2)
    { // Open file/dir
      File file = fs.open(path);
      if (!file) {
        request->send(404, "text/plain", "File not found");
        return;
      }
      if (file.isDirectory()) {
        // For dir, return JSON like action=1
        auto normalizeName = [&](const String &fullName) {
          String name = fullName;
          if (path != "/" && name.startsWith(path)) {
            name = name.substring(path.length());
          }
          if (name.startsWith("/")) {
            name = name.substring(1);
          }
          return name;
        };

        String json = "[";
        File subfile = file.openNextFile();
        std::vector<Item> items;
        while (subfile) {
          Item item;
          item.name = normalizeName(String(subfile.name()));
          item.isDir = subfile.isDirectory();
          item.mtime = subfile.getLastWrite();
          item.size = item.isDir ? 0 : subfile.size();
          items.push_back(item);
          subfile = subfile.openNextFile();
        }
        std::sort(items.begin(), items.end(), [](const Item &a, const Item &b) {
          return a.mtime > b.mtime;
        });
        for (size_t i = 0; i < items.size(); i++) {
          if (i > 0) json += ",";
          json += "{\"name\":\"" + items[i].name + "\",\"isDir\":" + (items[i].isDir ? "true" : "false") + ",\"mtime\":" + String(items[i].mtime) + ",\"size\":" + String(items[i].size) + "}";
        }
        json += "]";
        request->send(200, "application/json", json);
      }
      else
      {
        // For file, send file content (open in browser)
        String filename = path;
        int lastSlash = filename.lastIndexOf('/');
        if (lastSlash >= 0) {
          filename = filename.substring(lastSlash + 1);
        }
        String contentType = getContentType(filename);
        auto response = request->beginResponse(fs, path, contentType);
        response->addHeader("Content-Disposition", "inline; filename=\"" + filename + "\"");
        request->send(response);
      }
    }
    else if (action == 3)
    { // Download file
      String filename = path;
      int lastSlash = filename.lastIndexOf('/');
      if (lastSlash >= 0) {
        filename = filename.substring(lastSlash + 1);
      }
      auto response = request->beginResponse(fs, path, "application/octet-stream");
      response->addHeader("Content-Disposition", "attachment; filename=\"" + filename + "\"");
      request->send(response);
    } else
    {
      request->send(400, "text/plain", "Invalid action");
    }
  });

  server.on("/setSD", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!request->hasParam("action") || !request->hasParam("path") || !request->hasParam("fs")) {
      request->send(400, "text/plain", "Missing required parameter");
      return;
    }

    int action = request->getParam("action")->value().toInt();
    String path = request->getParam("path")->value();
    String fs_str = request->getParam("fs")->value();
    String out;
    if (request->hasParam("out")) {
      out = request->getParam("out")->value();
    }
    if (action >= 3 && action <= 7 && out.isEmpty()) {
      request->send(400, "text/plain", "Missing or empty parameter: out");
      return;
    }
    if (((action == 1) || (action == 2) || (action == 3) ||
         (action == 4) || (action == 8)) &&
        !autoriser_modification_sd(request))
    {
      request->send(403, "text/plain", "Modifications SD non autorisees");
      return;
    }
    fs::FS &fs = SD_MMC;
    
    // Normalize path for SD_MMC mount point
    /*if (fs_str == "SD_MMC") {
      const String mountPoint = "/sdcard";
      if (path == "/") {
        path = mountPoint;
      } else if (!path.startsWith(mountPoint)) {
        path = mountPoint + path;
      }
      if (!out.isEmpty() && out == "/") {
        out = mountPoint;
      } else if (!out.isEmpty() && !out.startsWith(mountPoint)) {
        out = mountPoint + out;
      }
    }*/

    uint8_t result = 1;
    if (action == 1) { // Create dir
      result = createDir(fs, path.c_str()) ? 0 : 1;
    } else if (action == 2) { // Delete file/dir
      File file = fs.open(path);
      if (file.isDirectory()) {
        result = removeDir(fs, path.c_str());
      } else {
        result = deleteFile(fs, path.c_str());
      }
    } else if (action == 8) { // Delete directory contents
      result = clearDir(fs, path.c_str());
    }
    else if (action == 3) { // Rename
      result = renameFile(fs, path.c_str(), out.c_str());
    }
    else if (action == 4) { // Move (rename with path)
      result = renameFile(fs, path.c_str(), out.c_str());
    } 
    else if (action == 5) { // reduc size et enregistre new image
        int size = 0;
        int quality = 0;

        if (sscanf(out.c_str(), "%d,%d", &size, &quality) != 2) {
            Serial.println("Format invalide");
            return;
        }      

      result = reducFile(fs, path.c_str(), size, quality);
    }
    else if (action == 6)
    { // encode lpc et enregistre new image
      strncpy(path_c, path.c_str(), sizeof(path_c));
      path_c[sizeof(path_c) - 1] = '\0';  // carac final
      code_encod = out[0];  // recupere le code de l'encodage
      systeme_eve_t evt = { EVENT_ENCODE_LPC, 0 }; 
      if (xQueueSendFromISR(eventQueue, &evt, NULL) != pdTRUE) 
      {
        if (erreur_queue<5) num_err_queue[erreur_queue]=3;
        erreur_queue++;
      }
      result = 0;
    }
    else if (action == 7)
    { // encode LPC avec une largeur et une qualité personnalisées
        String params = out;
        params.trim();
        int size = 0;
        int quality = 0;
        int consumed = 0;
        char separator[2] = {0};
        if (params.length() > 8 ||
            sscanf(params.c_str(), "%d%1[,.]%d%n", &size, separator, &quality, &consumed) != 3 ||
            params.length() != static_cast<unsigned int>(consumed) ||
            size < 2 || size > 2500 || size % 2 != 0 ||
            quality < 1 || quality > 100) {
          request->send(400, "text/plain", "Invalid width/quality; use 800,30");
          return;
        }

      strncpy(path_c, path.c_str(), sizeof(path_c));
      path_c[sizeof(path_c) - 1] = '\0';
      code_encod = 0;
      val_imS = 1;
      val_widS = size;
      val_compS = quality;
      systeme_eve_t evt = { EVENT_ENCODE_LPC, 0 };
      if (xQueueSendFromISR(eventQueue, &evt, NULL) != pdTRUE)
      {
        if (erreur_queue < 5) num_err_queue[erreur_queue] = 3;
        erreur_queue++;
        request->send(503, "text/plain", "Encoding queue is full");
        return;
      }
      result = 0;

    }
    else if (action == 9)
    { // decode lpc vers avi/jpg
      strncpy(path_c, path.c_str(), sizeof(path_c));
      path_c[sizeof(path_c) - 1] = '\0';  // carac final
      systeme_eve_t evt = { EVENT_DECODE_LPC, 0 }; 
      if (xQueueSendFromISR(eventQueue, &evt, NULL) != pdTRUE) 
      {
        if (erreur_queue<5) num_err_queue[erreur_queue]=3;
        erreur_queue++;
      }
      result = 0;
    }
    else if (action == 10)
    { //envoi fichier par chunks
      strncpy(path_c, path.c_str(), sizeof(path_c));
      path_c[sizeof(path_c) - 1] = '\0';  // carac final
      systeme_eve_t evt = { EVENT_ENVOI_FICHIER_LORA, 0 }; 
      if (xQueueSendFromISR(eventQueue, &evt, NULL) != pdTRUE) 
      {
        if (erreur_queue<5) num_err_queue[erreur_queue]=3;
        erreur_queue++;
      }
      result = 0;
    }
    else {
      request->send(400, "text/plain", "Invalid action");
      return;
    }
    if (result == 0) {
      request->send(200, "text/plain", "OK");
    } else {
      String msg = "Error code: " + String(result);
      request->send(500, "text/plain", msg);
    }
  });
}

uint8_t sd_init()
{

  /*DEV_I2C_Init();
  IO_EXTENSION_Init();
  IO_EXTENSION_Output(IO_EXTENSION_IO_2, 1);
  IO_EXTENSION_Output(IO_EXTENSION_IO_6, 1);*/

    // If you want to change the pin assignment on ESP32-S3 uncomment this block and the appropriate
    // line depending if you want to use 1-bit or 4-bit line.
    // Please note that ESP32 does not allow pin change and will always fail.
    if(! SD_MMC.setPins(SD_PIN_CLK, SD_PIN_CMD, SD_PIN_DATA0)){  // 14, 15, 2)) { //
        Serial.println("Pin change failed!");
        return 1;
    }
    //delay(50);
    


  bool mounted = SD_MMC.begin("/sdcard", true);
  if (!mounted) {
      Serial.println("Card mount failed; retrying...");
      delay(500);
      mounted = SD_MMC.begin("/sdcard", true);
  }

  if (!mounted) {
      Serial.println("Card mount retry failed; attempting format...");
      mounted = SD_MMC.begin("/sdcard", true, true);
  }

  if (!mounted) {
      Serial.println("Card mount failed after format attempt");
      return 2;
  }

  uint8_t cardType = SD_MMC.cardType();


  if (cardType == CARD_NONE) {
    Serial.println("No SD_MMC card attached");
    return 3;
  }

  if (log_detail>=4)
  {
    Serial.print("SD_MMC Card Type: ");
    if (cardType == CARD_MMC) {
      Serial.println("MMC");
    } else if (cardType == CARD_SD) {
      Serial.println("SDSC");
    } else if (cardType == CARD_SDHC) {
      Serial.println("SDHC");  // carte sd
    } else {
      Serial.println("UNKNOWN");
    }

    uint64_t cardSize = SD_MMC.cardSize() / (1024 * 1024);
    Serial.printf("SD_MMC Card Size: %lluMB\n\r", cardSize);

    const char* mountPoint = "/";
    listDir(SD_MMC, mountPoint, 0);
    //createDir(SD_MMC, "/mydir");
    //mountPoint = "/mydir";
    //listDir(SD_MMC, mountPoint, 1);
    //removeDir(SD_MMC, "/mydir");
    //listDir(SD_MMC, "/", 2);
    //writeFile(SD_MMC, "/hello.txt", "Hello ");
    //appendFile(SD_MMC, "/hello.txt", "World!\n");
    //readFile(SD_MMC, "/hello.txt");
    //deleteFile(SD_MMC, "/foo.txt");
    //renameFile(SD_MMC, "/hello.txt", "/sdcard/foo.txt");
    //readFile(SD_MMC, "/foo.txt");
    //testFileIO(SD_MMC, "/test.txt");
    Serial.printf("Total space: %lluMB\n\r", SD_MMC.totalBytes() / (1024 * 1024));
    Serial.printf("Used space: %lluMB\n\r", SD_MMC.usedBytes() / (1024 * 1024));
 }
  return 0;
}

bool envoyer_fichier ()
{
  if (path_lpc[0] == '\0') {
    Serial.println("Chemin du fichier LPC vide");
    return false;
  }

  File fichier = SD_MMC.open(path_lpc, FILE_READ);

  if (!fichier) {
    Serial.printf("Fichier LPC introuvable : %s\n\r", path_lpc);
    return false;
  }

  WiFiClient client;
  HTTPClient http;

  String nomFichier = String(path_lpc);
  int pos = nomFichier.lastIndexOf('/');
  if (pos >=0) 
  {
    nomFichier = nomFichier.substring(pos+1);
  }
  
  String url = "http://" + ipServeur.toString() + "/upload";
  http.begin(client, url);

  http.addHeader("Content-Type", "application/octet-stream");
  http.addHeader("X-filename", nomFichier);

  int code = http.sendRequest(
    "POST",
    &fichier,
    fichier.size()
  );

  String reponse = http.getString();

  fichier.close();
  http.end();

  if (log_detail>=2)
  {
    Serial.printf("HTTP : %d\n\r", code);
    Serial.println(reponse);
  }
  
  return code == 200;
}