'use strict'

// Accept loopback browsers only from the local UI. The TLS proxy authenticates
// each WebSocket, replaces these headers and proves its per-run identity.
function trainingIdentity(req, { proxyKey, uiPort, radioPort }) {
  if (req.socket.remoteAddress !== '127.0.0.1') return null
  const h = req.headers
  if (h['x-mr2-proxy'] !== undefined || h['x-mr2-user'] !== undefined) {
    const usb = /^127\.0\.0\.1:\d+$/.test(h.host) && h.origin === 'http://' + h.host
    if (!proxyKey || h['x-mr2-proxy'] !== proxyKey ||
        (!usb && h.origin !== 'https://' + h.host)) return null
    switch (h['x-mr2-user']) {
      case 'vr': return { roles: ['vr'] }
      case 'ps5': return { roles: ['ps5'] }
      case 'observer': return { roles: [] }
      default: return null
    }
  }
  const local = ['127.0.0.1', 'localhost']
  if (!local.some(host => h.host === host + ':' + radioPort) ||
      !local.some(host => h.origin === 'http://' + host + ':' + uiPort)) return null
  return { roles: ['ps5', 'vr'], reset: true }
}

function monitor(control, uiPort) {
  const clock = setInterval(control.tick, 20)
  let busy = false
  const poll = setInterval(async () => {
    if (busy) return
    busy = true
    const epoch = control.epoch
    const start = performance.now()
    try {
      const res = await fetch('http://127.0.0.1:' + uiPort + '/internal/control-feedback', {
        signal: AbortSignal.timeout(175), redirect: 'error',
      })
      if (!res.ok) return
      const sample = await res.json()
      if (Number.isFinite(sample.age_ms)) {
        sample.age_ms += performance.now() - start
        control.observe(sample, epoch)
      }
    } catch {
      // Loss of samples is handled by the monotonic freshness watchdog.
    } finally {
      busy = false
    }
  }, 50)
  return () => {
    clearInterval(clock)
    clearInterval(poll)
    control.lost()
  }
}

module.exports = { monitor, trainingIdentity }
