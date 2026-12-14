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
    <label class="control">Période A
      <input id="period-a" type="range" min="0" max="5" step="1" value="3">
      <output id="period-a-value">24 h</output>
    </label>
    <label class="control">Période B
      <input id="period-b" type="range" min="0" max="4" step="1" value="2">
      <output id="period-b-value">1 h</output>
    </label>
  </div>
  <div>Le diamètre dépend des détections en A. La couleur est rouge jusqu'à B, puis évolue vers le bleu jusqu'à 4 × B ; elle reste bleue au-delà.</div>
  <script>
    const periodsA = [3, 6, 12, 24, 48, 96];
    const periodsB = [15, 30, 60, 120, 240];
    const svgNS = 'http://www.w3.org/2000/svg';
    const map = document.getElementById('map');
    const tooltip = document.getElementById('tooltip');
    let currentData = null;

    function svgElement(tag, attributes) {
      const element = document.createElementNS(svgNS, tag);
      Object.entries(attributes).forEach(([key, value]) => element.setAttribute(key, value));
      return element;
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

    function showSensor(sensor) {
      document.getElementById('tip-title').textContent =
        `${sensor.name || sensor.address} (${sensor.address})`;
      document.getElementById('tip-counts').textContent =
        `${sensor.countA} détection(s) en A — ${sensor.countB} en B`;

      const bars = document.getElementById('bars');
      bars.replaceChildren();
      const maximum = Math.max(1, ...sensor.histogram);
      sensor.histogram.forEach((value, index) => {
        const bar = document.createElement('div');
        bar.className = 'bar';
        bar.style.height = `${Math.max(2, value * 100 / maximum)}%`;
        bar.title = `${value} détection(s)`;
        const label = document.createElement('span');
        label.textContent = String(index + 1);
        bar.appendChild(label);
        bars.appendChild(bar);
      });
      tooltip.style.display = 'block';
    }

    function draw(data) {
      currentData = data;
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
        marker.addEventListener('click', () => showSensor(sensor));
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
      document.getElementById('status').textContent =
        `${data.sensors.length} capteur(s) — A : ${data.periodA} h, B : ${periodBLabel}`;
    }

    async function refresh() {
      const periodA = periodsA[Number(document.getElementById('period-a').value)];
      const periodB = periodsB[Number(document.getElementById('period-b').value)];
      document.getElementById('period-a-value').textContent = `${periodA} h`;
      const periodBLabel = periodB < 60 ? `${periodB} min` : `${periodB / 60} h`;
      document.getElementById('period-b-value').textContent = periodBLabel;
      try {
        const response = await fetch(
          `/SurveillanceData?a=${periodA}&b=${periodB}`,
          { cache: 'no-store' }
        );
        const data = await response.json();
        if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
        tooltip.style.display = 'none';
        draw(data);
      } catch (error) {
        document.getElementById('status').textContent = `Erreur : ${error.message}`;
      }
    }

    document.getElementById('period-a').addEventListener('input', refresh);
    document.getElementById('period-b').addEventListener('input', refresh);
    document.getElementById('tip-close').addEventListener('click', () => {
      tooltip.style.display = 'none';
    });
    refresh();
    setInterval(refresh, 60000);
  </script>
</body>
</html>
)surveillance";
