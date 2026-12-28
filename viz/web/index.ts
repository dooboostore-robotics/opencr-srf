import { say, t } from 'srf-viz/i18n';
import { button, buttonRow, row, setLevel } from 'srf-viz/util';

// OpenCR panel (opencr_srf): the board's diagnostics status from OpenCrNode — level, message, battery voltage,
// wheel temperatures/currents, last error, link counters, uptime. Beep goes through host.beep (the gateway's
// "buzzer" RPC → the robot's buzzer service, when the app offers it). Status name: ?status=<name> on the module URL.
const NAME = new URL(import.meta.url).searchParams.get('status') || 'OpenCR';
const LEVELS = ['ok', 'warn', 'bad'];

type Diagnostics = SrfViz.Messages[10];
type OpenCrHost = {
  onTopic(name: 'diagnostics', callback: (message: Diagnostics) => void): () => void;
  beep(frequency: string, duration: string): Promise<unknown>;
} & SrfViz.Host;

function opencr(host: OpenCrHost) {
  const body = host.addPanel('OpenCR');
  const status = row(body, t('opencr-srf.opencr.status'));
  const battery = row(body, t('opencr-srf.common.battery'));
  const temperature = row(body, t('opencr-srf.common.wheel_temp'));
  const current = row(body, t('opencr-srf.common.wheel_current'));
  const lastError = row(body, t('opencr-srf.common.last_error'));
  const link = row(body, t('opencr-srf.common.link'));
  const uptime = row(body, t('opencr-srf.common.uptime'));
  for (const node of [battery, temperature, current, lastError]) node.style.fontWeight = '600';

  if (typeof host.beep === 'function') {
    const buzzerRow = buttonRow(body);
    const numberField = (label: SrfViz.Said, value: number, step: number) => {
      const field = document.createElement('input');
      field.type = 'number';
      field.step = String(step);
      field.value = String(value);
      say(field, label, 'title');
      field.style.width = '72px';
      buzzerRow.append(field);
      return field;
    };
    const frequency = numberField(t('opencr-srf.opencr.beep_hz'), 2000, 100);
    const duration = numberField(t('opencr-srf.opencr.beep_ms'), 150, 10);
    button(buzzerRow, t('opencr-srf.opencr.beep_2'), () => host.beep(frequency.value, duration.value), 'primary');
  }

  // 3S Li-ion, roughly 9.6 V (0 %) … 12.6 V (100 %). Sags under load, so a hint only.
  const batteryPercent = (volts: number) => (Number.isFinite(volts) ? Math.max(0, Math.min(100, Math.round(((volts - 9.6) / 3.0) * 100))) : null);
  const fixed = (value: number, digits: number) => (Number.isFinite(value) ? value.toFixed(digits) : '-');

  let latest: Diagnostics['status'][number] | null = null;
  let at = 0;
  const show = () => {
    if (!latest || performance.now() - at > 3000) {
      setLevel(status, t('opencr-srf.opencr.no_data_2', NAME));
      for (const node of [battery, temperature, current, lastError, link, uptime]) setLevel(node, '-');
      return;
    }
    const values = new Map((latest.values || []).map((entry) => [entry.key, entry.value]));
    const get = (key: string) => values.get(key) ?? '-';
    const num = (key: string) => (values.has(key) ? Number(values.get(key)) : NaN);
    setLevel(status, latest.message || '-', LEVELS[Math.min(latest.level, 2)]);
    const volts = num('battery');
    const percent = batteryPercent(volts);
    setLevel(battery, `${fixed(volts, 2)} V` + (percent === null ? '' : ` (≈${percent}%)`),
             percent === null ? 'warn' : percent >= 50 ? 'ok' : percent >= 25 ? 'warn' : 'bad');
    setLevel(temperature, `L ${fixed(num('left_temperature'), 0)}℃ · R ${fixed(num('right_temperature'), 0)}℃`);
    setLevel(current, `L ${fixed(num('left_current'), 2)} A · R ${fixed(num('right_current'), 2)} A`);
    setLevel(lastError, get('last_error'), get('last_error') === '-' ? 'ok' : 'bad');
    setLevel(link, t('opencr-srf.common.bad_lines_errors_age_s', get('port'), get('bad_lines'), get('errors'), fixed(num('status_age'), 2)));
    const seconds = num('uptime_ms') / 1000;
    setLevel(uptime, Number.isFinite(seconds) ? t('opencr-srf.opencr.h_m_2', Math.floor(seconds / 3600), String(Math.floor((seconds % 3600) / 60)).padStart(2, '0')) : '-');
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

export const plugins = { opencr };
