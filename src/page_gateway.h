const char gateway_dashboard_html[] PROGMEM = R"gateway(
<!DOCTYPE html>
<html lang="fr">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Gateway ESP32</title>
  <style>
    :root { color-scheme: dark; font-family: Arial, sans-serif; }
    body { margin: 0 auto; padding: 16px; max-width: 1200px; font-size: 16px;
           -webkit-text-size-adjust: 100%; text-size-adjust: 100%;
           background: #181818; color: #eee; }
    header { display: flex; align-items: center; justify-content: space-between;
             flex-wrap: wrap; gap: 12px; }
    a, button { color: #9bd0ff; }
    a.button, button { padding: 8px 12px; border: 1px solid #53677a;
                       border-radius: 6px; background: #263545; cursor: pointer;
                       text-decoration: none; }
    button.selected { background: #285d83; color: #fff; }
    main { display: grid; grid-template-columns: minmax(0, 1fr);
           gap: 14px; margin-top: 16px; }
    section { padding: 14px; border: 1px solid #414a53; border-radius: 8px;
              background: #222; min-width: 0; }
    #logs-section { grid-column: 1 / -1; }
    #status-section p { margin: 4px 0; line-height: 1.2; }
    h1 { font-size: 1.5rem; margin: 0; }
    h2 { font-size: 1.15rem; margin: 0 0 12px; }
    .stats { display: flex; flex-wrap: wrap; gap: 12px; margin: 12px 0; }
    .stat { min-width: 110px; padding: 10px; border-radius: 6px;
            background: #303943; }
    .stat strong { display: block; font-size: 1.35rem; margin-top: 4px; }
    .actions, .journal-controls { display: flex; flex-wrap: wrap; gap: 8px; }
    .command-input { display: flex; align-items: center; flex-wrap: wrap; gap: 8px; }
    .command-input input { width: min(100%, 420px); padding: 8px;
                           color: #eee; background: #303943;
                           border: 1px solid #53677a; border-radius: 5px; }
    .security-controls { display: flex; align-items: center; flex-wrap: wrap;
                         gap: 12px; margin-top: 12px; }
    .security-switch { position: relative; display: inline-block;
                       width: 46px; height: 24px; }
    .security-switch input { opacity: 0; width: 0; height: 0; }
    .security-slider { position: absolute; inset: 0; cursor: pointer;
                       border-radius: 24px; background: #555;
                       transition: .2s; }
    .security-slider:before { position: absolute; content: "";
                              width: 18px; height: 18px; left: 3px; bottom: 3px;
                              border-radius: 50%; background: #fff;
                              transition: .2s; }
    .security-switch input:checked + .security-slider { background: #285d83; }
    .security-switch input:checked + .security-slider:before {
      transform: translateX(22px);
    }
    .security-led { width: 18px; height: 18px; border: 2px solid #f8f9f8;
                    border-radius: 50%; background: #363636; }
    .security-led.active { background: #fe0206; }
    .security-controls input[type="text"] { width: 100px; padding: 7px;
                                             color: #eee; background: #303943;
                                             border: 1px solid #53677a;
                                             border-radius: 5px; }
    .security-error { flex-basis: 100%; }
    .table-wrap { min-width: 0; max-width: 100%; overflow-x: auto; }
    table { width: 100%; border-collapse: collapse; min-width: 600px; }
    th, td { padding: 8px; text-align: left; border-bottom: 1px solid #454545; }
    th { color: #b8d7f0; }
    pre { max-height: 360px; overflow: auto; white-space: pre-wrap;
          overflow-wrap: anywhere; padding: 10px; background: #15191d;
          border-radius: 5px; }
    #logs { box-sizing: border-box; width: 100%; font-size: 0.75rem;
            white-space: pre; overflow-wrap: normal; overflow-x: auto; }
    .muted { color: #aaa; }
    .error { color: #ff9a9a; }
    @media (min-width: 850px) {
      main { grid-template-columns: minmax(0, 1fr) minmax(0, 1fr); }
      #sensors-section, #journals-section { grid-column: 1 / -1; }
    }
  </style>
</head>
<body>
  <header>
    <h1>Gateway ESP32</h1>
    <nav>
      <button id="command-menu-button" type="button" aria-controls="command-menu"
              aria-expanded="false">Commande</button>
      <a href="/sd" class="button">Carte SD</a>
    </nav>
  </header>
  <section id="command-menu" aria-label="Commande" hidden>
    <h2>Commande</h2>
    <div class="command-input">
      <label for="protocol-message">Message :</label>
      <input id="protocol-message" type="text" maxlength="100" placeholder="0VLF1">
      <button id="protocol-message-button" type="button">Envoyer</button>
    </div>
    <div>
      <label for="protocol-response">Réponse :</label>
      <pre id="protocol-response" aria-live="polite"></pre>
    </div>
  </section>
  <main>
    <section id="surveillance-section">
      <h2>Surveillance</h2>
      <div class="stats">
        <div class="stat">&lt; 1 heure<strong id="count-1h">—</strong></div>
        <div class="stat">&lt; 24 heures<strong id="count-24h">—</strong></div>
        <div class="stat">&lt; 7 jours<strong id="count-7d">—</strong></div>
      </div>
      <div class="actions">
        <a href="/Surveillance" class="button">Carte</a>
      </div>
    </section>
    <section id="status-section">
      <h2>État</h2>
      <p id="dashboard-status" class="muted">Chargement…</p>
      <p id="uptime" class="muted">Uptime : —</p>
      <p id="reset-count" class="muted">Nombre de resets : —</p>
      <p id="previous-function" class="muted">Précédent fct : —</p>
      <div class="security-controls">
        <label for="coche_secu">code</label>
        <label class="security-switch">
          <input id="coche_secu" type="checkbox">
          <span class="security-slider"></span>
        </label>
        <span id="codeT_secu" class="security-led" role="status"
              aria-label="État du code de sécurité"></span>
        <input id="code_secu" type="text" aria-label="Code de sécurité">
        <span id="security-error" class="security-error error" hidden></span>
      </div>
    </section>
    <section id="sensors-section">
      <h2>Capteurs actifs</h2>
      <div class="table-wrap">
        <table>
          <thead>
            <tr><th>Adresse</th><th>Nom</th><th>Type</th>
                <th>Dernière réception</th><th>Dernières valeurs</th></tr>
          </thead>
          <tbody id="sensors"></tbody>
        </table>
      </div>
    </section>
    <section id="logs-section">
      <h2>Logs</h2>
      <div class="journal-controls" data-journal="log">
        <button data-count="5" class="selected">5</button>
        <button data-count="15">15</button>
        <button data-count="200">200</button>
      </div>
      <pre id="logs" class="muted">Chargement…</pre>
    </section>
    <section>
      <h2>Erreurs</h2>
      <div class="journal-controls" data-journal="errors">
        <button data-count="5" class="selected">5</button>
        <button data-count="15">15</button>
        <button data-count="200">200</button>
      </div>
      <pre id="errors" class="muted">Chargement…</pre>
    </section>
  </main>
  <script>
    const journalCount = { log: 5, errors: 5 };

    const commandMenu = document.getElementById('command-menu');
    const commandMenuButton = document.getElementById('command-menu-button');
    commandMenuButton.addEventListener('click', () => {
      commandMenu.hidden = !commandMenu.hidden;
      commandMenuButton.setAttribute('aria-expanded', String(!commandMenu.hidden));
    });

    async function sendProtocolMessage() {
      const message = document.getElementById('protocol-message').value.trim();
      const responseField = document.getElementById('protocol-response');
      if (!message) {
        responseField.textContent = 'Saisissez un message';
        return;
      }

      responseField.textContent = 'Envoi en cours…';
      const query = `/Get?type=6&reg=${encodeURIComponent(message)}`;
      try {
        const response = await fetch(query, { cache: 'no-store' });
        const text = await response.text();
        if (!response.ok) throw new Error(text || `Erreur HTTP ${response.status}`);
        responseField.textContent = text;
      } catch (error) {
        responseField.textContent = `Erreur : ${error.message}`;
        console.error('Erreur lors de l’envoi du message :', error);
      }
    }

    document.getElementById('protocol-message-button')
      .addEventListener('click', sendProtocolMessage);
    document.getElementById('protocol-message').addEventListener('keydown', event => {
      if (event.key === 'Enter') {
        event.preventDefault();
        sendProtocolMessage();
      }
    });

    function updateSecurityStatus(state) {
      const led = document.getElementById('codeT_secu');
      const active = Number(state.codeT_secu) !== 0;
      led.classList.toggle('active', active);
      led.setAttribute('aria-label',
        active ? 'Code de sécurité actif' : 'Code de sécurité inactif');
    }

    function formatAge(seconds) {
      if (seconds === null || seconds === undefined) return 'inconnue';
      if (seconds < 60) return `${seconds} s`;
      if (seconds < 3600) return `${Math.floor(seconds / 60)} min`;
      if (seconds < 86400) return `${Math.floor(seconds / 3600)} h`;
      return `${Math.floor(seconds / 86400)} j`;
    }

    async function refreshDashboard() {
      const status = document.getElementById('dashboard-status');
      try {
        const [response, statusResponse] = await Promise.all([
          fetch('/GatewayData', { cache: 'no-store' }),
          fetch('/status?type=1', { cache: 'no-store' })
        ]);
        const [data, deviceStatus] = await Promise.all([
          response.json(),
          statusResponse.json()
        ]);
        if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
        if (!statusResponse.ok)
          throw new Error(`Erreur de lecture de l'état HTTP ${statusResponse.status}`);
        document.getElementById('count-1h').textContent = data.detections1h;
        document.getElementById('count-24h').textContent = data.detections24h;
        document.getElementById('count-7d').textContent = data.detections7d;

        const body = document.getElementById('sensors');
        body.replaceChildren();
        data.sensors.forEach(sensor => {
          const row = document.createElement('tr');
          [sensor.address, sensor.name, sensor.type,
           formatAge(sensor.lastReceptionSeconds), sensor.lastValues || '—']
            .forEach(value => {
              const cell = document.createElement('td');
              cell.textContent = value;
              row.appendChild(cell);
            });
          body.appendChild(row);
        });
        if (data.sensors.length === 0) {
          const row = document.createElement('tr');
          const cell = document.createElement('td');
          cell.colSpan = 5;
          cell.textContent = 'Aucun capteur actif';
          row.appendChild(cell);
          body.appendChild(row);
        }
        status.textContent = `Mis à jour à ${deviceStatus.heure_string || '—'}`;
        status.className = 'muted';
        document.getElementById('uptime').textContent =
          `Uptime : ${deviceStatus.uptime || '—'}`;
        document.getElementById('reset-count').textContent =
          `Nombre de resets : ${deviceStatus.nb_reset ?? '—'}`;
        document.getElementById('previous-function').textContent =
          `Précédent fct : ${deviceStatus.duree_prec_fct || '—'}`;
        updateSecurityStatus(deviceStatus);
        document.getElementById('security-error').hidden = true;
      } catch (error) {
        status.textContent = `Erreur de mise à jour : ${error.message}`;
        status.className = 'error';
      }
    }

    async function sendSecurityValue(element) {
      const value = element.type === 'checkbox'
        ? (element.checked ? '1' : '0')
        : element.value;
      const params = new URLSearchParams({
        type: '1',
        reg: element.id,
        val: value
      });
      try {
        await fetch(`/Set?${params}`, { cache: 'no-store' });
        setTimeout(refreshDashboard, 1000);
      } catch (error) {
        const message = document.getElementById('security-error');
        message.textContent = `Erreur de commande : ${error.message}`;
        message.hidden = false;
      }
    }

    const securityCheckbox = document.getElementById('coche_secu');
    securityCheckbox.checked = false;
    securityCheckbox
      .addEventListener('change', event => sendSecurityValue(event.currentTarget));
    document.getElementById('code_secu')
      .addEventListener('change', event => sendSecurityValue(event.currentTarget));

    async function loadJournal(kind, count) {
      journalCount[kind] = count;
      const target = document.getElementById(kind === 'log' ? 'logs' : 'errors');
      target.textContent = 'Chargement…';
      try {
        const response = await fetch(
          `/GatewayFile?file=${kind}&count=${count}`, { cache: 'no-store' }
        );
        const text = await response.text();
        if (!response.ok) throw new Error(text || `HTTP ${response.status}`);
        target.textContent = text || 'Aucune entrée';
        target.className = '';
      } catch (error) {
        target.textContent = `Erreur de lecture : ${error.message}`;
        target.className = 'error';
      }
    }

    document.querySelectorAll('.journal-controls button').forEach(button => {
      button.addEventListener('click', () => {
        const controls = button.parentElement;
        controls.querySelectorAll('button').forEach(item =>
          item.classList.toggle('selected', item === button)
        );
        loadJournal(controls.dataset.journal, Number(button.dataset.count));
      });
    });

    refreshDashboard();
    loadJournal('log', 5);
    loadJournal('errors', 5);
    setInterval(() => {
      refreshDashboard();
      loadJournal('log', journalCount.log);
      loadJournal('errors', journalCount.errors);
    }, 30000);
  </script>
</body>
</html>
)gateway";
