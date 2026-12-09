'use strict';

const element = (id) => document.getElementById(id);
const buttons = [...document.querySelectorAll('[data-motion]')];
let session = null;
let generation = 0;
let sequence = 0;
let fresh = false;
let held = null;
let timer;
let arming = false;
let stopping = 0;

async function request(path, data, keepalive = false) {
  const options = {cache: 'no-store', keepalive};
  if (!keepalive) options.signal = AbortSignal.timeout(350);
  if (data !== undefined) Object.assign(options, {
    method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(data)
  });
  const response = await fetch(path, options);
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || 'Falha de comunicação');
  return result;
}

function render() {
  element('mode').textContent = session ? 'Armado' : 'Desarmado';
  element('arm').disabled = !fresh || !!session || arming || stopping > 0 || document.hidden;
  for (const button of buttons) button.disabled = !session || !fresh;
}

async function stop(reason = '') {
  ++generation;
  clearTimeout(timer);
  held = null;
  session = null;
  ++stopping;
  render();
  element('message').textContent = reason;
  try {
    await request('/stop', {}, true);
  } catch {
    element('message').textContent = 'STOP sem confirmação. O controlador corta a tração por timeout.';
  } finally {
    --stopping;
    render();
  }
}

element('arm').onclick = async () => {
  if (element('arm').disabled) return;
  const current = ++generation;
  arming = true;
  render();
  try {
    const result = await request('/arm', {});
    if (current !== generation || !fresh || document.hidden) {
      await stop();
      return;
    }
    session = result.session_id;
    sequence = 0;
    element('message').textContent = '';
    // Keep an idle armed session alive using zero effort until the first touch.
    sendDrive(current);
  } catch (error) {
    await stop(error.message);
  } finally {
    arming = false;
    render();
  }
};

async function sendDrive(current) {
  if (current !== generation || !session || !fresh) return;
  const speed = Number(element('speed').value);
  const [linear, turn] = held ? held.motion : [0, 0];
  const started = performance.now();
  try {
    await request('/drive', {session_id: session, seq: ++sequence, linear: linear * speed, turn: turn * speed});
  } catch (error) {
    if (current === generation) await stop(error.message);
    return;
  }
  if (current === generation) timer = setTimeout(() => sendDrive(current), Math.max(0, 100 - (performance.now() - started)));
}

for (const button of buttons) {
  button.onpointerdown = (event) => {
    if (!session || !fresh || held || event.button !== 0) return;
    event.preventDefault();
    button.setPointerCapture(event.pointerId);
    held = {id: event.pointerId, motion: button.dataset.motion.split(',').map(Number)};
  };
  for (const eventName of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    button.addEventListener(eventName, (event) => {
      if (held?.id === event.pointerId) stop();
    });
  }
  button.onkeydown = (event) => {
    if (![' ', 'Enter'].includes(event.key) || !session || held) return;
    event.preventDefault();
    held = {id: event.key, motion: button.dataset.motion.split(',').map(Number)};
  };
  button.onkeyup = (event) => {
    if (held?.id === event.key) stop();
  };
}
element('stop').onclick = () => stop();
for (const name of ['blur', 'pagehide', 'offline']) window.addEventListener(name, () => {
  if (session || arming) stop();
});
document.addEventListener('visibilitychange', () => {
  if (document.hidden && (session || arming)) stop();
  render();
});

async function gimbal() {
  try {
    await request('/gimbal', {pan_deg: Number(element('pan').value), tilt_deg: Number(element('tilt').value)});
  } catch (error) {
    element('message').textContent = error.message;
  }
}
element('pan').onchange = gimbal;
element('tilt').onchange = gimbal;
element('center').onclick = () => {
  element('pan').value = element('tilt').value = 0;
  gimbal();
};

const video = element('video');
let videoFailed = false;
video.onerror = () => {
  videoFailed = true;
  fresh = false;
  render();
  if (session || arming) stop('Imagem indisponível');
};
video.onload = () => { videoFailed = false; };
video.src = '/video.mjpeg';

async function checkVideo() {
  try {
    const result = await request('/video/status');
    if (result.fresh && videoFailed) {
      videoFailed = false;
      video.src = '/video.mjpeg';
    }
    fresh = result.fresh && !videoFailed && video.naturalWidth > 0;
    element('fresh').textContent = fresh ? `Quadro recebido há ${result.age_ms} ms pelo Raspberry` : 'Vídeo indisponível';
  } catch {
    fresh = false;
    element('fresh').textContent = 'Vídeo indisponível';
  }
  if (!fresh && (session || arming)) stop('Vídeo indisponível');
  render();
  setTimeout(checkVideo, 200);
}
checkVideo();
