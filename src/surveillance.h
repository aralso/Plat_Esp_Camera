const char surveillance_html[] PROGMEM = R"surveillance(
<!DOCTYPE html>
<html lang="fr">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Surveillance</title>
  <style>
    :root { color-scheme: dark; font-family: Arial, sans-serif; }
    body { margin: 0; padding: 12px; background: #181818; color: #eee; }
    header { display: flex; align-items: center; gap: 16px; }
    a, button { color: #8fc7ff; }
    #map { display: block; width: 100%; height: 100%; background: #222b35; }
    #map-wrap { position: relative; width: 100%; height: 75vh; height: 75dvh;
                min-height: 280px; max-height: 900px; border: 1px solid #59636e; }
    .map-shape { stroke: #b7c5d3; stroke-width: 2; fill: none; }
    .sensor-mark { stroke: #fff; stroke-width: 2; cursor: pointer; }
    .sensor-label { fill: #fff; font-size: 15px; text-anchor: middle;
                    paint-order: stroke; stroke: #18212a; stroke-width: 3px;
                    pointer-events: none; }
    #controls { display: grid; grid-template-columns: 1fr; gap: 10px;
                margin: 12px 0; }
    .control { display: grid; grid-template-columns: minmax(100px, 1fr) 2fr 72px;
               align-items: center; gap: 10px; }
    input[type=range] { width: 100%; }
    #status { min-height: 1.4em; color: #ffc96b; }
    #tooltip { display: none; position: absolute; z-index: 2; top: 8px; left: 8px;
               width: min(360px, calc(100% - 32px)); padding: 12px;
               background: #111e; border: 1px solid #8fc7ff; border-radius: 8px;
               box-shadow: 0 4px 16px #000b; }
    #tooltip-head { display: flex; justify-content: space-between; gap: 8px; }
    #tooltip button { border: 0; background: transparent; font-size: 20px; }
    #bars { display: grid; grid-template-columns: repeat(12, 1fr); align-items: end;
            gap: 3px; height: 100px; margin-top: 10px; border-bottom: 1px solid #aaa; }
    .bar { min-height: 2px; background: #58a6ff; position: relative; }
    .bar span { position: absolute; bottom: -16px; left: 50%; transform: translateX(-50%);
                color: #bbb; font-size: 9px; }
    @media (min-width: 700px) {
      body { max-width: 1100px; margin: auto; }
      #controls { grid-template-columns: 1fr 1fr; }
    }
  </style>
</head>
<body>
  <header>
    <a href="/">Retour</a>
    <h1>Surveillance</h1>
  </header>
  <div id="status">Chargement de la carte…</div>
  <div id="map-wrap">
    <svg id="map" role="img" aria-label="Carte des capteurs"></svg>
    <aside id="tooltip">
      <div id="tooltip-head"><strong id="tip-title"></strong>
        <button id="tip-close" aria-label="Fermer">×</button></div>
      <div id="tip-counts"></div>
      <div id="bars"></div>
    </aside>
  </div>
  <div id="controls">
    <label class="control">Période
      <input id="period-a" type="range" min="0" max="6" step="1" value="3">
      <output id="period-a-value">24 h</output>
    </label>
    <label class="control">Récent
      <input id="period-b" type="range" min="0" max="5" step="1" value="3">
      <output id="period-b-value">1 h</output>
    </label>
  </div>
  <div></div>
  <script>
    const periodsA = [3, 6, 12, 24, 48, 96, 336];
    const periodsB = [5, 15, 30, 60, 120, 240];
    const svgNS = 'http://www.w3.org/2000/svg';
    const map = document.getElementById('map');
    const tooltip = document.getElementById('tooltip');
    const periodAInput = document.getElementById('period-a');
    const periodBInput = document.getElementById('period-b');
    let currentData = null;
    let selectedSensorAddress = null;
    let derniereRequete = 0;

    function restaurerPeriode(input, key, periods) {
      const savedPeriod = sessionStorage.getItem(key);
      if (savedPeriod === null) return;
      const index = periods.indexOf(Number(savedPeriod));
      if (index >= 0) input.value = String(index);
    }

    restaurerPeriode(periodAInput, 'surveillance-period-a', periodsA);
    restaurerPeriode(periodBInput, 'surveillance-period-b', periodsB);

    function svgElement(tag, attributes) {
      const element = document.createElementNS(svgNS, tag);
      Object.entries(attributes).forEach(([key, value]) => element.setAttribute(key, value));
      return element;
    }

    function formatPeriodA(hours) {
      if (hours > 24) {
        const days = hours / 24;
        return `${days} jour${days === 1 ? '' : 's'}`;
      }
      return `${hours} h`;
    }

    function appendShape(shape) {
      let element;
      if (shape.type === 'line') {
        element = svgElement('line', {
          x1: shape.x1, y1: shape.y1, x2: shape.x2, y2: shape.y2
        });
      } else if (shape.type === 'circle') {
        element = svgElement('circle', {
          cx: shape.x, cy: shape.y, r: shape.r
        });
      } else if (shape.type === 'rect') {
        element = svgElement('rect', {
          x: shape.x, y: shape.y, width: shape.w, height: shape.h
        });
      }
      if (element) {
        element.setAttribute('class', 'map-shape');
        map.appendChild(element);
      }
    }

    function showSensor(sensor, periodA) {
      selectedSensorAddress = sensor.address;
      document.getElementById('tip-title').textContent =
        `${sensor.name || sensor.address} (${sensor.address})`;
      document.getElementById('tip-counts').textContent =
        `${sensor.countA} détection${sensor.countA === 1 ? '' : 's'} dont ` +
        `${sensor.countB} récente${sensor.countB === 1 ? '' : 's'}.`;

      const bars = document.getElementById('bars');
      bars.replaceChildren();
      const maximum = Math.max(1, ...sensor.histogram);
      sensor.histogram.forEach((value, index) => {
        const bar = document.createElement('div');
        bar.className = 'bar';
        bar.style.height = `${Math.max(2, value * 100 / maximum)}%`;
        bar.title = `${value} détection(s)`;
        const label = document.createElement('span');
        label.textContent = String(
          periodA * (sensor.histogram.length - index) /
          sensor.histogram.length
        );
        bar.appendChild(label);
        bars.appendChild(bar);
      });
      tooltip.style.display = 'block';
    }

    function hideTooltip() {
      selectedSensorAddress = null;
      tooltip.style.display = 'none';
    }

    function draw(data) {
      map.replaceChildren();
      map.setAttribute('viewBox', `0 0 ${data.width} ${data.height}`);
      (data.shapes || []).forEach(appendShape);

      const maxA = Math.max(0, ...data.sensors.map(sensor => sensor.countA));
      data.sensors.forEach(sensor => {
        const sizeFactor = maxA ? sensor.countA / maxA : 0;
        const periodBSeconds = data.periodB * 60;
        const age = sensor.lastDetectionAgeSeconds;
        const colorFactor = age === null
          ? 0
          : Math.max(0, Math.min(1, (4 * periodBSeconds - age) /
                                      (3 * periodBSeconds)));
        const red = Math.round(35 + 220 * colorFactor);
        const green = Math.round(110 - 70 * colorFactor);
        const blue = Math.round(245 - 205 * colorFactor);
        const radius = 7 + 13 * sizeFactor;
        const marker = svgElement('circle', {
          cx: sensor.x, cy: sensor.y, r: radius,
          fill: `rgb(${red},${green},${blue})`, class: 'sensor-mark'
        });
        marker.addEventListener('click', () => showSensor(sensor, data.periodA));
        map.appendChild(marker);

        const label = svgElement('text', {
          x: sensor.x, y: sensor.y - radius - 5, class: 'sensor-label'
        });
        label.textContent = sensor.name || sensor.address;
        map.appendChild(label);
      });
      const periodBLabel = data.periodB < 60
        ? `${data.periodB} min`
        : `${data.periodB / 60} h`;
      const capteurLabel = data.sensors.length === 1 ? 'capteur' : 'capteurs';
      document.getElementById('status').textContent =
        `${data.sensors.length} ${capteurLabel} — Période : ${formatPeriodA(data.periodA)}, récent : ${periodBLabel}`;

      if (selectedSensorAddress !== null) {
        const sensor = data.sensors.find(
          item => item.address === selectedSensorAddress
        );
        if (sensor) showSensor(sensor, data.periodA);
        else hideTooltip();
      }
    }

    async function refresh() {
      const requete = ++derniereRequete;
      const periodA = periodsA[Number(periodAInput.value)];
      const periodB = periodsB[Number(periodBInput.value)];
      document.getElementById('period-a-value').textContent = formatPeriodA(periodA);
      const periodBLabel = periodB < 60 ? `${periodB} min` : `${periodB / 60} h`;
      document.getElementById('period-b-value').textContent = periodBLabel;
      if (currentData !== null) {
        draw(Object.assign({}, currentData, { periodA, periodB }));
      }
      try {
        const response = await fetch(
          `/SurveillanceData?a=${periodA}&b=${periodB}`,
          { cache: 'no-store' }
        );
        const data = await response.json();
        if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
        if (requete !== derniereRequete) return;
        draw(data);
        currentData = data;
      } catch (error) {
        if (requete === derniereRequete)
          document.getElementById('status').textContent = `Erreur : ${error.message}`;
      }
    }

    periodAInput.addEventListener('input', () => {
      sessionStorage.setItem(
        'surveillance-period-a',
        String(periodsA[Number(periodAInput.value)])
      );
      refresh();
    });
    periodBInput.addEventListener('input', () => {
      sessionStorage.setItem(
        'surveillance-period-b',
        String(periodsB[Number(periodBInput.value)])
      );
      refresh();
    });
    document.getElementById('tip-close').addEventListener('click', () => {
      hideTooltip();
    });
    refresh();
    setInterval(refresh, 60000);
  </script>
</body>
</html>
)surveillance";
