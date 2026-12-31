import { DeviceStatus } from 'srf-viz/device_status';
import defineOpenCr, { type OpenCr } from './OpenCr.ts';

export type OpenCrHost = {
  subscribe(name: 'diagnostics', callback: (message: SrfViz.Messages[10]) => void): () => void;
  /** the gateway's "buzzer" RPC → the robot's buzzer service. Only when the app offers it */
  beep?(frequency: string, duration: string): Promise<unknown>;
} & SrfViz.Host;

/** OpenCR (opencr_srf): the board's diagnostics status from OpenCrNode — level, message, battery voltage, wheel temperatures/currents, last error, link counters, uptime — and the buzzer */
export class OpenCrPlugin implements SrfViz.PluginDefinition {
  private readonly status: DeviceStatus;
  private panel: OpenCr | null = null;  // while it is shown
  private timer = 0;

  readonly menu: SrfViz.PluginMenu<OpenCr> = {
    title: 'OpenCR',
    factory: ({ window }) => {
      const panel = window.document.createElement(defineOpenCr(window)) as OpenCr, { host } = this;
      panel.about = this.name;
      if (host.beep) panel.beep = (frequency, duration) => host.beep!(frequency, duration);
      return panel;
    },
    connected: ({ window }, panel) => {
      this.panel = panel;
      this.timer = window.setInterval(() => this.show(), 1000);
      this.show();
    },
    disconnected: ({ window }) => {
      window.clearInterval(this.timer);
      this.panel = null;
    },
  };

  constructor(private readonly host: OpenCrHost, private readonly name: string) {
    this.status = new DeviceStatus(host, name, () => this.show());
    host.references.subscribe(() => this.show());
  }

  private show() { this.panel?.show(this.status.now); }
}
