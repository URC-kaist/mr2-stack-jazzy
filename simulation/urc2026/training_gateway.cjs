// Use the production packet codec, heartbeat, serial and WebSocket runtime.
// Deliberately ignore real hardware settings from .env and the parent shell.
const { realpathSync } = require('node:fs')
const { parseGatewayConfig } = require('../../base/gateway/src/config')
const { createGatewayApp } = require('../../base/gateway/src/app/create_gateway_app')

const { loadVideoConfig } = require('../../base/gateway/src/video/stream_config')
const videoConfig = process.argv[4] ? loadVideoConfig(process.argv[4]) : { streams: [] }
for (const stream of videoConfig.streams) stream.loopbackOnly = true

const device = realpathSync(process.argv[2])
if (!/^\/dev\/pts\/\d+$/.test(device)) throw Error('A virtual XBee PTY is required')
const config = parseGatewayConfig([
  '--gateway-profile', 'rover-direct', '--gateway-host', '127.0.0.1',
  '--gateway-port', process.argv[3], '--base-xbee-device', device,
  '--base-xbee-heartbeat-hz', '4',
], {})
const app = createGatewayApp({ config, env: {}, videoConfig })
process.once('SIGINT', () => app.stop().then(() => process.exit(0)))
app.start().catch(error => { console.error(error); process.exit(1) })
