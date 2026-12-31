import { OpenCrPlugin, type OpenCrHost } from './OpenCrPlugin.ts';

const NAME = new URL(import.meta.url).searchParams.get('status') || 'OpenCR';  // the name of the status: ?status=<name> on the module URL

export default { opencr: (host: OpenCrHost) => new OpenCrPlugin(host, NAME) };
