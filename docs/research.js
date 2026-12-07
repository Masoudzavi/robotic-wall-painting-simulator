'use strict';

const filters = [...document.querySelectorAll('.filter')];
const cards = [...document.querySelectorAll('.card')];
for (const filter of filters) {
  filter.addEventListener('click', () => {
    for (const button of filters) {
      button.classList.toggle('active', button === filter);
      button.setAttribute('aria-pressed', String(button === filter));
    }
    const category = filter.dataset.filter;
    for (const card of cards) {
      card.hidden = category !== 'all' && card.dataset.kind !== category;
    }
  });
}

const dialog = document.querySelector('#figure-dialog');
const fullFigure = document.querySelector('#expanded-figure');
const figureTitle = document.querySelector('#figure-title');
const figureCaption = document.querySelector('#figure-caption');
for (const card of cards) {
  const button = card.querySelector('[data-lightbox]');
  button.addEventListener('click', () => {
    fullFigure.src = button.dataset.lightbox;
    fullFigure.alt = button.querySelector('img').alt;
    figureTitle.textContent = card.querySelector('h3').textContent;
    figureCaption.textContent = card.querySelector('.figure-explanation').textContent;
    dialog.showModal();
  });
}
document.querySelector('#close-figure').addEventListener('click', () => dialog.close());

const canvas = document.querySelector('#motion-chart');
const context = canvas.getContext('2d');
const scrubber = document.querySelector('#time-scrub');
const playButton = document.querySelector('#toggle-play');
const jointButton = document.querySelector('#joint-view');
const cartesianButton = document.querySelector('#cart-view');
const readout = document.querySelector('#motion-values');
const timeLabel = document.querySelector('#time-out');
const viewTitle = document.querySelector('#inspector-name');
const legend = document.querySelector('#chart-legend');
const colors = ['#4fe3ba', '#ffbb7a', '#79b8ff', '#ff809f', '#c5abff', '#61d9eb'];
const views = {
  joint: {key: 'joint_angle_deg', title: 'Joint angles (degrees)', unit: '°', precision: 1},
  cartesian: {key: 'cartesian_position_m', title: 'Cartesian position (metres)', unit: 'm', precision: 3},
};

let dataset;
let view = views.joint;
let sample = 0;
let timer;

const compatibilityDownload = document.querySelector('#compatibility-download');
const compatibilityTable = document.querySelector('#compatibility-table');
const compatibilityStatus = document.querySelector('#compatibility-status');

fetch(compatibilityDownload.href)
  .then(response => {
    if (!response.ok) throw new Error('Compatibility report download failed');
    return response.json();
  })
  .then(report => {
    const body = compatibilityTable.tBodies[0];
    for (const entry of report.outside_range) {
      const row = body.insertRow();
      const bound = entry.bound_deg > 0 ? `+${entry.bound_deg}` : entry.bound_deg;
      for (const value of [entry.waypoint, entry.joint, entry.angle_deg, `${bound} ${entry.bound}`]) {
        row.insertCell().textContent = String(value);
      }
    }
    compatibilityTable.hidden = false;
    compatibilityStatus.hidden = true;
  })
  .catch(() => {
    compatibilityStatus.textContent = 'The comparison table could not be loaded. Open the downloadable JSON or serve this page over HTTP.';
  });

function renderChart(rows, labels) {
  if (!context) return;
  const {width, height} = canvas.getBoundingClientRect();
  const scale = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * scale);
  canvas.height = Math.round(height * scale);
  context.scale(scale, scale);
  context.fillStyle = '#14243a';
  context.fillRect(0, 0, width, height);

  const times = dataset.timeline_s;
  const digits = rows.flat();
  const minimum = Math.min(...digits);
  const maximum = Math.max(...digits);
  const padding = (maximum - minimum || 1) * 0.08;
  const left = 44;
  const right = width - 18;
  const top = 14;
  const bottom = height - 33;
  const x = time => left + (right - left) * (time - times[0]) / (times.at(-1) - times[0]);
  const y = value => top + (bottom - top) * (maximum + padding - value) / (maximum - minimum + 2 * padding);

  context.font = '12px system-ui';
  context.fillStyle = '#aabed0';
  context.strokeStyle = '#344b60';
  for (let tick = 0; tick <= 4; tick++) {
    const value = minimum + (maximum - minimum) * tick / 4;
    context.beginPath();
    context.moveTo(left, y(value));
    context.lineTo(right, y(value));
    context.stroke();
    context.fillText(value.toFixed(view === views.joint ? 0 : 1), 4, y(value) + 4);
  }
  context.textAlign = 'center';
  for (let tick = 0; tick <= 5; tick++) {
    const time = times[0] + (times.at(-1) - times[0]) * tick / 5;
    context.beginPath();
    context.moveTo(x(time), top);
    context.lineTo(x(time), bottom);
    context.stroke();
    context.fillText(`${Number(time.toFixed(1))} s`, x(time), height - 12);
  }

  labels.forEach((_, joint) => {
    context.beginPath();
    context.strokeStyle = colors[joint];
    context.lineWidth = 2;
    context.moveTo(x(times[0]), y(rows[0][joint]));
    for (let i = 1; i < rows.length; i++) context.lineTo(x(times[i]), y(rows[i][joint]));
    context.stroke();
  });
  const cursor = x(times[sample]);
  context.strokeStyle = '#eaf2f8';
  context.lineWidth = 1;
  context.beginPath();
  context.moveTo(cursor, top);
  context.lineTo(cursor, bottom);
  context.stroke();
  rows[sample].forEach((value, series) => {
    context.fillStyle = colors[series];
    context.beginPath();
    context.arc(cursor, y(value), 3, 0, Math.PI * 2);
    context.fill();
  });
}

function updateSample(index) {
  const rows = dataset[view.key];
  const labels = view === views.joint ? dataset.joint_labels : ['X', 'Y', 'Z'];
  sample = index;
  scrubber.value = String(sample);
  timeLabel.textContent = `${dataset.timeline_s[sample].toFixed(1)} s`;
  scrubber.setAttribute('aria-valuetext', timeLabel.textContent);
  readout.textContent = rows[sample].map((value, i) => `${labels[i]} ${value.toFixed(view.precision)} ${view.unit}`).join(' · ');
  renderChart(rows, labels);
}

function chooseView(nextView) {
  view = nextView;
  jointButton.setAttribute('aria-pressed', String(view === views.joint));
  cartesianButton.setAttribute('aria-pressed', String(view === views.cartesian));
  viewTitle.textContent = view.title;
  canvas.setAttribute('aria-label', `${view.title} over time. Use the timeline to inspect values.`);
  if (!dataset) return;

  const labels = view === views.joint ? dataset.joint_labels : ['X', 'Y', 'Z'];
  legend.replaceChildren(...labels.map((label, i) => {
    const item = document.createElement('span');
    item.textContent = label;
    item.style.borderColor = colors[i];
    return item;
  }));
  updateSample(sample);
}

function stopPlayback() {
  window.clearInterval(timer);
  timer = undefined;
  playButton.textContent = 'Play';
  readout.setAttribute('aria-live', 'polite');
}

jointButton.addEventListener('click', () => chooseView(views.joint));
cartesianButton.addEventListener('click', () => chooseView(views.cartesian));
scrubber.addEventListener('input', () => updateSample(Number(scrubber.value)));
playButton.addEventListener('click', () => {
  if (timer !== undefined) {
    stopPlayback();
    return;
  }
  const last = dataset.timeline_s.length - 1;
  if (sample === last) updateSample(0);
  readout.setAttribute('aria-live', 'off');
  playButton.textContent = 'Pause';
  const step = (dataset.timeline_s[1] - dataset.timeline_s[0]) * 1000;
  timer = window.setInterval(() => {
    updateSample(sample + 1);
    if (sample === last) stopPlayback();
  }, step);
});
document.addEventListener('visibilitychange', () => {
  if (document.hidden && timer !== undefined) stopPlayback();
});
new ResizeObserver(() => {
  if (dataset) updateSample(sample);
}).observe(canvas);

fetch('data/research/interactive_trajectory.json')
  .then(response => {
    if (!response.ok) throw new Error('Trajectory download failed');
    return response.json();
  })
  .then(data => {
    const times = data.timeline_s;
    const validRows = (rows, width) => Array.isArray(rows) && rows.length === times.length &&
      rows.every(row => Array.isArray(row) && row.length === width && row.every(Number.isFinite));
    if (!Array.isArray(times) || times.length < 2 || !times.every(Number.isFinite) ||
        !times.every((time, i) => i === 0 || time > times[i - 1]) ||
        !validRows(data.joint_angle_deg, 6) || !validRows(data.cartesian_position_m, 3) ||
        !Array.isArray(data.joint_labels) || data.joint_labels.length !== 6) {
      throw new Error('Invalid trajectory data');
    }
    dataset = data;
    scrubber.max = String(times.length - 1);
    for (const control of [scrubber, playButton, jointButton, cartesianButton]) control.disabled = false;
    chooseView(view);
  })
  .catch(() => {
    readout.textContent = 'Trajectory data could not be loaded. Use the static plots or serve this page over HTTP.';
  });
