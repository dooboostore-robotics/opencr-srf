import { tr } from '../i18n.js';
import { button, buttonRow, row, setLevel } from './util.js';

// OpenCR panel (opencr_srf): the board's diagnostics status from OpenCrNode — level, message, battery voltage,
// wheel temperatures/currents, last error, link counters, uptime. Beep goes through host.beep (the gateway's
// "buzzer" RPC → the robot's buzzer service, when the app offers it). Status name: ?status=<name> on the module URL.
const NAME = new URL(import.meta.url).searchParams.get('status') || 'OpenCR';
const LEVELS = ['ok', 'warn', 'bad'];

export function init(host) {
  const body = host.addPanel('OpenCR');
  const status = row(body, tr('opencr-srf.opencr.status'));
  const battery = row(body, tr('opencr-srf.common.battery'));
  const temperature = row(body, tr('opencr-srf.common.wheel_temp'));
  const current = row(body, tr('opencr-srf.common.wheel_current'));
  const lastError = row(body, tr('opencr-srf.common.last_error'));
  const link = row(body, tr('opencr-srf.common.link'));
  const uptime = row(body, tr('opencr-srf.common.uptime'));
  for (const node of [battery, temperature, current, lastError]) node.style.fontWeight = '600';

  if (typeof host.beep === 'function') {
    const buzzerRow = buttonRow(body);
    const numberField = (label, value, step) => {
      const field = document.createElement('input');
      field.type = 'number';
      field.step = String(step);
      field.value = String(value);
      field.title = label;
      field.style.width = '72px';
      buzzerRow.append(field);
      return field;
    };
    const frequency = numberField(tr('opencr-srf.opencr.beep_hz'), 2000, 100);
    const duration = numberField(tr('opencr-srf.opencr.beep_ms'), 150, 10);
    button(buzzerRow, tr('opencr-srf.opencr.beep_2'), () => host.beep(frequency.value, duration.value), 'primary');
  }

  // 3S Li-ion, roughly 9.6 V (0 %) … 12.6 V (100 %). Sags under load, so a hint only.
  const batteryPercent = (volts) => (Number.isFinite(volts) ? Math.max(0, Math.min(100, Math.round(((volts - 9.6) / 3.0) * 100))) : null);
  const fixed = (value, digits) => (Number.isFinite(value) ? value.toFixed(digits) : '-');

  let latest = null;
  let at = 0;
  const show = () => {
    if (!latest || performance.now() - at > 3000) {
      setLevel(status, tr('opencr-srf.opencr.no_data_2', NAME));
      for (const node of [battery, temperature, current, lastError, link, uptime]) setLevel(node, '-');
      return;
    }
    const values = new Map((latest.values || []).map((entry) => [entry.key, entry.value]));
    const get = (key) => values.get(key) ?? '-';
    const num = (key) => (values.has(key) ? Number(values.get(key)) : NaN);
    setLevel(status, latest.message || '-', LEVELS[Math.min(latest.level, 2)]);
    const volts = num('battery');
    const percent = batteryPercent(volts);
    setLevel(battery, `${fixed(volts, 2)} V` + (percent === null ? '' : ` (≈${percent}%)`),
             percent === null ? 'warn' : percent >= 50 ? 'ok' : percent >= 25 ? 'warn' : 'bad');
    setLevel(temperature, `L ${fixed(num('left_temperature'), 0)}℃ · R ${fixed(num('right_temperature'), 0)}℃`);
    setLevel(current, `L ${fixed(num('left_current'), 2)} A · R ${fixed(num('right_current'), 2)} A`);
    setLevel(lastError, get('last_error'), get('last_error') === '-' ? 'ok' : 'bad');
    setLevel(link, tr('opencr-srf.common.bad_lines_errors_age_s', get('port'), get('bad_lines'), get('errors'), fixed(num('status_age'), 2)));
    const seconds = num('uptime_ms') / 1000;
    setLevel(uptime, Number.isFinite(seconds) ? tr('opencr-srf.opencr.h_m_2', Math.floor(seconds / 3600), String(Math.floor((seconds % 3600) / 60)).padStart(2, '0')) : '-');
  };

  host.onTopic('diagnostics', (message) => {
    for (const item of (message.status || [])) {
      if (item.name !== NAME) continue;
      latest = item;
      at = performance.now();
    }
    show();
  });
  // 로봇 여럿: 보는 로봇의 것을 보인다 — 바꾸면 앞 로봇의 값을 지운다
  window.addEventListener('app-reference', () => { latest = null; show(); });
  setInterval(show, 1000);
  show();
}
