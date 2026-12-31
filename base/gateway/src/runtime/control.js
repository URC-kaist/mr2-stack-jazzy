'use strict'

const { randomUUID } = require('node:crypto')

const TTL = 500
const STOP_TIMEOUT = 2000
const MAX_AGE = 200
const zero = { type: 'cmd_drive', linear_x_m_s: 0, linear_y_m_s: 0, angular_z_rad_s: 0 }
const twist = { lin_x_m_s: 0, lin_y_m_s: 0, lin_z_m_s: 0, ang_x_rad_s: 0, ang_y_rad_s: 0, ang_z_rad_s: 0 }
const validRate = v => Number.isFinite(v) && Math.abs(v) <= 1
const vector = a => Array.isArray(a) && a.length === 6 && a.every(validRate)
const finite = v => Number.isFinite(v) && Number.isFinite(Math.fround(v))

// Only recognized commands reach the existing packet encoders. Never pass
// missing values through their legacy best-effort number coercion.
function validCommand(m, arm) {
  switch (m.type) {
    case 'cmd_drive':
      return [m.linear_x_m_s, m.linear_y_m_s, m.angular_z_rad_s].every(finite)
    case 'cmd_arm_2027':
      return arm === '2027' && [0, 1, 2].includes(m.mode) && vector(m.rates)
        && (m.mode !== 0 || m.rates.every(v => v === 0))
    case 'cmd_arm_joint':
      return arm === 'legacy' && vector(m.velocities_rad_s)
    case 'cmd_arm_twist':
      return arm === 'legacy' && Object.keys(twist).every(k => validRate(m[k]))
    case 'cmd_arm_gripper':
      return arm === 'legacy' && validRate(m.position_norm) && m.position_norm >= 0
    case 'cmd_camera_turret':
      return [m.x, m.y, m.z].every(finite)
    case 'mission_control':
      return Number.isInteger(m.command) && m.command >= 0 && m.command <= 255
        && Number.isInteger(m.mission_id) && m.mission_id >= 0 && m.mission_id <= 0xffffffff
        && typeof m.clear_costmap === 'boolean'
    default:
      return false
  }
}

function createControl({ arm, link, emit, now = () => performance.now() }) {
  const clients = new Map()
  let state = 'idle', reason = 'connected'
  let owner = null, pending = null
  let session, latest, observed, deadline, baseline, count
  let epoch = 0

  function send(ws, body) {
    if (ws.readyState === 1) ws.send(JSON.stringify(body))
  }
  function status(ws) {
    send(ws, { type: 'control_state', state, reason, arm,
      owner_role: owner?.role ?? null, self: owner?.ws === ws })
  }
  function change(next, why) {
    state = next
    reason = why
    for (const ws of clients.keys()) status(ws)
  }
  function ready() {
    return link() && latest?.ready === true && latest.paused === false &&
      latest.age_ms + now() - observed <= MAX_AGE
  }
  function grant(ws, role) {
    pending = null
    owner = { ws, role, id: randomUUID(), until: now() + TTL, neutral: false }
    send(ws, { type: 'control_granted', role, ttl_ms: TTL, lease_id: owner.id })
    change('held', 'granted')
  }
  function stop(why, next = null, latch = false) {
    owner = null
    pending = next
    epoch++
    deadline = now() + STOP_TIMEOUT
    baseline = null
    count = 0
    change(latch ? 'stopped' : 'stopping', why)
    emit(zero)
    const zeros = Array(6).fill(0)
    if (arm === '2027') emit({ type: 'cmd_arm_2027', mode: 0, rates: zeros })
    if (arm === 'legacy') {
      emit({ type: 'cmd_arm_joint', velocities_rad_s: zeros })
      emit({ type: 'cmd_arm_twist', ...twist })
      // The legacy gripper retains its last position target.
    }
  }
  function tick() {
    if ((owner || state === 'stopping') && !link()) return stop('link_lost', null, true)
    if (owner && now() >= owner.until) return stop('expired')
    if (owner && !ready()) return stop('feedback_lost', null, true)
    if (state === 'stopping' && now() >= deadline) stop('stop_timeout', null, true)
  }
  function observe(sample, requested = epoch) {
    if (requested !== epoch) return
    if (!sample || typeof sample.session !== 'string' || !sample.session ||
        !Number.isSafeInteger(sample.seq) || sample.seq < 0 ||
        !Number.isFinite(sample.age_ms) || sample.age_ms < 0) return
    if (session && sample.session !== session && state !== 'idle') {
      stop('session_changed', null, true)
    }
    if (session === sample.session && sample.seq < latest.seq) return
    session = sample.session
    latest = sample
    observed = now()
    tick()
    if (requested !== epoch || (state !== 'stopping' && state !== 'stopped')) return
    // Read a baseline after revocation, then require two distinct newer samples.
    if (baseline === null) { baseline = sample.seq; return }
    if (sample.seq <= baseline) return
    baseline = sample.seq
    if (!ready() || sample.drive_still !== true || sample.arm_still !== true) {
      count = 0
      return
    }
    if (++count < 2 || state === 'stopped') return
    if (pending) grant(pending, 'vr')
    else change('idle', reason)
  }
  function message(ws, raw) {
    tick()
    const user = clients.get(ws)
    const deny = reason => send(ws, { type: 'control_denied', reason })
    if (!user) return deny('unauthorized')
    if (!raw || typeof raw !== 'object' || Array.isArray(raw)) return
    if ('type' in raw && 'event' in raw && raw.type !== raw.event) return deny('invalid')
    const { lease_id, event, ...cmd } = raw
    const type = cmd.type ?? event
    cmd.type = type
    if (type === 'control_request') {
      const role = cmd.role
      if (!['vr', 'ps5'].includes(role) || !user.roles?.includes(role)) return deny('unauthorized')
      if (state === 'stopped') return deny('stopped')
      if (state === 'stopping') return deny('busy')
      if (!ready()) return deny('not_ready')
      if (!owner) return grant(ws, role)
      if (owner.ws === ws) return status(ws)
      if (owner.role === role) return deny('busy')
      if (role !== 'vr') return deny('higher_priority')
      return stop('preempt', ws)
    }
    if (type === 'control_stop' || (type === 'mission_control' && cmd.command === 3)) {
      stop('operator_stop', null, true)
      if (type === 'mission_control') emit({type, command: 3, mission_id: 0, clear_costmap: false})
      return
    }
    if (type === 'control_reset') {
      if (!user.reset) return deny('unauthorized')
      if (state !== 'stopped' || !ready() || count < 2 ||
          !latest.drive_still || !latest.arm_still) return deny('not_ready')
      return change('idle', 'reset')
    }
    if (type === 'control_release' && pending === ws) { pending = null; return }
    if (type === 'heartbeat') return
    if (ws !== owner?.ws || lease_id !== owner.id) return deny('unauthorized')
    if (type === 'control_release') return stop('released')
    if (type === 'control_renew') { owner.until = now() + TTL; return }
    if (!validCommand(cmd, arm)) return deny('invalid')
    if (!owner.neutral) {
      owner.neutral = (type === 'cmd_drive' && [cmd.linear_x_m_s, cmd.linear_y_m_s,
        cmd.angular_z_rad_s].every(v => v === 0)) || (type === 'cmd_arm_2027' && cmd.mode === 0)
      if (!owner.neutral) return deny('not_ready')
    }
    // Dispatch synchronously. Do not retain commands across an ownership change.
    emit(cmd)
  }
  return {
    tick, observe, message,
    connect(ws, user) { clients.set(ws, user); status(ws) },
    disconnect(ws) {
      clients.delete(ws)
      if (pending === ws) pending = null
      if (owner?.ws === ws) stop('disconnected')
    },
    lost() { if (state !== 'idle') stop('link_lost', null, true) },
    get epoch() { return epoch },
  }
}

module.exports = { createControl }
