import defineOpenCr, { type OpenCr, type Status } from './OpenCr.ts';

// OpenCR panel (opencr_srf): the board's diagnostics status from OpenCrNode — level, message, battery voltage,
// wheel temperatures/currents, last error, link counters, uptime. The panel itself: OpenCr.ts. Beep goes through host.beep (the gateway's
// "buzzer" RPC → the robot's buzzer service, when the app offers it). Status name: ?status=<name> on the module URL.
const NAME = new URL(import.meta.url).searchParams.get('status') || 'OpenCR';

type OpenCrHost = {
  onTopic(name: 'diagnostics', callback: (message: SrfViz.Messages[10]) => void): () => void;
  beep(frequency: string, duration: string): Promise<unknown>;
} & SrfViz.Host;

function opencr(host: OpenCrHost) {
  const panel = document.createElement(defineOpenCr(window)) as OpenCr;
  panel.about = NAME;
  if (typeof host.beep === 'function') panel.beep = (frequency, duration) => host.beep(frequency, duration);
  host.addPanel('OpenCR').append(panel);

  let latest: Status | null = null;
  let at = 0;
  const show = () => panel.show(performance.now() - at > 3000 ? null : latest);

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
