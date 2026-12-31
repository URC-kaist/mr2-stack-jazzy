// Only the original local HTTP UI uses a second loopback port. HTTPS and the
// USB development proxy serve both sockets on the page's authenticated origin.
export function trainingSocket(path: string) {
  const local = location.protocol === 'http:' && location.port === '17830' &&
    (location.hostname === 'localhost' || location.hostname === '127.0.0.1')
  if (local) return 'ws://127.0.0.1:17831' + path
  return (location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + path
}
