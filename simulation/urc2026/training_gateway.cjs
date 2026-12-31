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
const lite = process.env.MR2_LITE === '1'
let training
if (lite) {
  const fs = require('node:fs')
  const keyFile = require('node:path').join(__dirname, 'state', 'lite-proxy.key')
  const proxyKey = require('node:crypto').randomBytes(32).toString('hex')
  fs.writeFileSync(keyFile + '.' + process.pid, proxyKey, { mode: 0o600, flag: 'wx' })
  fs.renameSync(keyFile + '.' + process.pid, keyFile)
  process.once('exit', () => {
    try {
      if (fs.readFileSync(keyFile, 'utf8') === proxyKey) fs.unlinkSync(keyFile)
    } catch { /* removed during shutdown */ }
  })
  training = {
    arm: process.env.MR2_TRAINING_ARM || 'none',
    uiPort: Number(process.env.MR2_TRAINING_UI_PORT || 17830),
    radioPort: config.port,
    proxyKey,
  }
}
const app = createGatewayApp({
  config, env: {}, videoConfig, training,
  // A proxy left running after a Lite session must never control Gazebo.
  authorizeUpgrade: req => req.headers['x-mr2-proxy'] === undefined,
})
process.once('SIGINT', () => app.stop().then(() => process.exit(0)))
app.start().catch(error => { console.error(error); process.exit(1) })
