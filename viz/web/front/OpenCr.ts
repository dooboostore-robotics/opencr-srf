// <opencr-srf-panel>: what the board says about itself, as OpenCrPlugin hands it over, and the buzzer. The beep goes out through beep
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { setLevel } from 'srf-viz/util';

export type Status = SrfViz.Messages[10]['status'][number];

export interface OpenCr extends HTMLElement {
  /** the name of the status, to say that it does not come */
  about: string;
  /** only when the app offers the buzzer. Set before the element is on the page */
  beep?(frequency: string, duration: string): unknown;
  /** null: nothing came for a while */
  show(status: Status | null): void;
}

const LEVELS = ['ok', 'warn', 'bad'];
const VALUES = ['battery', 'temperature', 'current', 'error', 'link', 'uptime'];
// 3S Li-ion, roughly 9.6 V (0 %) … 12.6 V (100 %). Sags under load, so a hint only.
const batteryPercent = (volts: number) => (Number.isFinite(volts) ? Math.max(0, Math.min(100, Math.round(((volts - 9.6) / 3.0) * 100))) : null);
const fixed = (value: number, digits: number) => (Number.isFinite(value) ? value.toFixed(digits) : '-');

export default (w: Window) => {
  const tagName = 'opencr-srf-panel';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class OpenCrImpl extends w.HTMLElement implements OpenCr {
    about = '';
    beep?: OpenCr['beep'];
    private status: Status | null = null;
    @query('.frequency') private frequency!: HTMLInputElement | null;
    @query('.duration') private duration!: HTMLInputElement | null;

    @onConnectedBody
    render() {
      const row = (name: string, label: SrfViz.Said) => `<div class="field"><label>${label}</label><div class="value" data-value="${name}"></div></div>`;
      return `
        <style>
          opencr-srf-panel { display: contents; }
          opencr-srf-panel :is([data-value=battery], [data-value=temperature], [data-value=current], [data-value=error]) { font-weight: 600; }
          opencr-srf-panel input { width: 72px; }
        </style>
        ${row('status', t('opencr-srf.opencr.status'))}
        ${row('battery', t('opencr-srf.common.battery'))}
        ${row('temperature', t('opencr-srf.common.wheel_temp'))}
        ${row('current', t('opencr-srf.common.wheel_current'))}
        ${row('error', t('opencr-srf.common.last_error'))}
        ${row('link', t('opencr-srf.common.link'))}
        ${row('uptime', t('opencr-srf.common.uptime'))}
        ${this.beep ? `<div class="btn-row"><input type="number" class="frequency" step="100" value="2000"><input type="number" class="duration" step="10" value="150"><button type="button" class="beep primary">${t('opencr-srf.opencr.beep_2')}</button></div>` : ''}
      `;
    }

    @onConnectedAfter
    hints() {
      if (!this.beep) return;
      say(this.frequency!, t('opencr-srf.opencr.beep_hz'), 'title');
      say(this.duration!, t('opencr-srf.opencr.beep_ms'), 'title');
    }

    show(status: Status | null) {
      this.status = status;
      if (this.firstElementChild) this.draw();
    }

    /** also when it was shown before there was a body */
    @onConnectedAfter
    draw() {
      const write = (name: string, text: SrfViz.Said, level = '') => setLevel(this.querySelector<HTMLElement>(`[data-value=${name}]`)!, text, level);
      const { status } = this;
      if (!status) {
        write('status', t('opencr-srf.opencr.no_data_2', this.about));
        for (const name of VALUES) write(name, '-');
        return;
      }
      const values = new Map((status.values || []).map((entry) => [entry.key, entry.value]));
      const get = (key: string) => values.get(key) ?? '-';
      const num = (key: string) => (values.has(key) ? Number(values.get(key)) : NaN);
      const volts = num('battery'), percent = batteryPercent(volts), seconds = num('uptime_ms') / 1000;
      write('status', status.message || '-', LEVELS[Math.min(status.level, 2)]);
      write('battery', `${fixed(volts, 2)} V` + (percent === null ? '' : ` (≈${percent}%)`), percent === null ? 'warn' : percent >= 50 ? 'ok' : percent >= 25 ? 'warn' : 'bad');
      write('temperature', `L ${fixed(num('left_temperature'), 0)}℃ · R ${fixed(num('right_temperature'), 0)}℃`);
      write('current', `L ${fixed(num('left_current'), 2)} A · R ${fixed(num('right_current'), 2)} A`);
      write('error', get('last_error'), get('last_error') === '-' ? 'ok' : 'bad');
      write('link', t('opencr-srf.common.bad_lines_errors_age_s', get('port'), get('bad_lines'), get('errors'), fixed(num('status_age'), 2)));
      write('uptime', Number.isFinite(seconds) ? t('opencr-srf.opencr.h_m_2', Math.floor(seconds / 3600), String(Math.floor((seconds % 3600) / 60)).padStart(2, '0')) : '-');
    }

    @eventClickDelegateLight('.beep')
    onBeep() { this.beep!(this.frequency!.value, this.duration!.value); }
  }

  return tagName;
};
