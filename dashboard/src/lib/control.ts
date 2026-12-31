type Role = 'vr' | 'ps5'
type Status = {
  type: 'control_state'
  state: 'idle' | 'stopping' | 'stopped' | 'held'
  self: boolean
  owner_role: Role | null
  reason: string
  arm: 'none' | 'legacy' | '2027'
}
export type ControlMessage = Status
  | { type: 'control_granted'; lease_id: string; role: Role }
  | { type: 'control_denied'; reason: string }

const training = import.meta.env.MODE === 'training'
const required = training && (location.protocol === 'https:' || location.pathname === '/vr' ||
  new URLSearchParams(location.search).get('engine') === 'lite')

// Keep the opaque grant on this socket only. A fresh, neutral input frame is
// required after each grant. Heartbeats and background timers never renew it.
export class Control {
  private listeners = new Set<() => void>()
  private state: Status | null = null
  private lease?: string
  private pending?: Role
  private armed = false
  private managed = required
  private renewed = 0

  constructor(private send: (body: Record<string, unknown>) => void) {}

  snapshot = () => this.state
  subscribe = (fn: () => void) => {
    this.listeners.add(fn)
    return () => { this.listeners.delete(fn) }
  }

  private notify(state: Status | null) {
    this.state = state
    for (const fn of this.listeners) fn()
  }

  receive(message: ControlMessage) {
    if (!training) return
    if (message.type === 'control_state') {
      this.managed = true
      if (!message.self) {
        this.lease = undefined
        this.armed = false
        if (message.state !== 'stopping') this.pending = undefined
      }
      this.notify(message)
    } else if (message.type === 'control_granted') {
      if (!this.pending || this.pending !== message.role) {
        this.send({ type: 'control_release', lease_id: message.lease_id })
        return
      }
      this.pending = undefined
      this.lease = message.lease_id
      this.armed = false
      this.renewed = performance.now()
    } else if (this.state) {
      this.pending = undefined
      this.notify({ ...this.state, reason: message.reason })
    }
  }

  request(role: Role) {
    if (!this.state || this.pending || this.lease || document.hidden) return
    this.pending = role
    this.send({ type: 'control_request', role })
  }

  disarm() { this.armed = false }

  release() {
    if (this.lease || this.pending) this.send({ type: 'control_release', lease_id: this.lease })
    this.lease = undefined
    this.pending = undefined
    this.armed = false
  }

  disconnected() {
    this.release()
    this.notify(null)
  }

  stop() {
    if (this.state) this.send({ type: 'control_stop' })
  }

  reset() {
    if (this.state?.state === 'stopped') this.send({ type: 'control_reset' })
  }

  poll(neutral: boolean) {
    if (!this.lease || !this.state?.self) return
    const elapsed = performance.now() - this.renewed
    if (elapsed >= 500 || document.hidden) return this.release()
    if (elapsed >= 100) {
      this.send({ type: 'control_renew', lease_id: this.lease })
      this.renewed = performance.now()
    }
    if (!this.armed && neutral) {
      this.armed = true
      this.send({ type: 'cmd_drive', linear_x_m_s: 0, linear_y_m_s: 0,
        angular_z_rad_s: 0, lease_id: this.lease })
    }
  }

  allowed() {
    return !this.managed || !!(this.lease && this.armed && this.state?.self)
  }

  command(payload: Record<string, unknown>) {
    if (!this.managed || (payload.type === 'mission_control' && payload.command === 3)) {
      this.send(payload)
    } else if (this.allowed()) this.send({ ...payload, lease_id: this.lease })
  }
}
