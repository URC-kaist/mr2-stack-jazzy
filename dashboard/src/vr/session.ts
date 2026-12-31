import type { getXbeeGatewayClient } from '../lib/xbeeGateway'
import { createDisplay, type Image } from './display'
import { fresh, ModeSwitch, rates, readHands } from './input'

type Cameras = { front: Image | null; wrist: Image | null; stereo: boolean }
type Gateway = ReturnType<typeof getXbeeGatewayClient>

export async function runSession(session: XRSession, gateway: Gateway, cameras: Cameras,
                                 speed: number, done: () => void) {
  const { control } = gateway
  const gl = document.createElement('canvas').getContext('webgl2', { antialias: false })
  if (!gl) throw new Error('WebGL 2 is unavailable')
  await gl.makeXRCompatible()
  const space = await session.requestReferenceSpace('local')
  const layer = new XRWebGLLayer(session, gl, { antialias: false })
  session.updateRenderState({ baseLayer: layer })
  const display = createDisplay(gl, layer)
  const mode = new ModeSwitch()
  let requested = true, stopped = false, closed = false
  let nextFrame = 0
  let sentAt = -Infinity
  let previousFrame = performance.now()

  function release() {
    control.release()
    requested = true
  }
  function exit() {
    if (closed) return
    closed = true
    release()
    session.cancelAnimationFrame(nextFrame)
    session.removeEventListener('end', exit)
    session.removeEventListener('visibilitychange', visibility)
    session.removeEventListener('inputsourceschange', release)
    window.removeEventListener('blur', release)
    window.removeEventListener('pagehide', exit)
    document.removeEventListener('visibilitychange', visibility)
    gl?.canvas.removeEventListener('webglcontextlost', exit)
    display.close()
    done()
  }

  function visibility() {
    if (document.hidden || session.visibilityState !== 'visible') release()
  }

  function update(frame: XRFrame) {
    const now = performance.now()
    const pose = frame.getViewerPose(space)
    const sources = Array.from(session.inputSources)
    const hands = pose && sources.every(s => frame.getPose(s.targetRaySpace, space))
      ? readHands(sources) : null
    const { front, wrist, stereo } = cameras
    const live = fresh(now, front?.at ?? null)
    const state = control.snapshot()
    const status = !gateway.isConnected() ? 'Offline' : !state ? 'Observer only'
      : state.self ? 'You control' : state.owner_role ?? state.state
    const visible = session.visibilityState === 'visible' && !document.hidden
    if (hands?.stop && !stopped) control.stop()
    stopped = !!hands?.stop
    if (!live || !hands || !visible || !state || !fresh(now, previousFrame) ||
        hands.release || hands.stop) {
      release()
    } else {
      if (hands.request && !requested) control.request('vr')
      requested = hands.request
      const target = mode.target
      // Legacy arms retain PS5 control. XR joint/TCP channels are the 2027 format.
      const ready = mode.update(hands.mode && state.arm === '2027', hands.neutral)
      control.poll(hands.neutral)
      if (control.allowed() && state.self) {
        if (target !== mode.target) {
          if (target === 'drive') gateway.sendCmdDrive({
            linear_x_m_s: 0, linear_y_m_s: 0, angular_z_rad_s: 0,
          })
          else gateway.sendCmdArm2027(0)
          sentAt = now
        } else if (ready && now - sentAt >= 50) {
          const values = rates(target, hands.axes, speed)
          if (target === 'drive') {
            const [linear_x_m_s, linear_y_m_s, angular_z_rad_s] = values
            gateway.sendCmdDrive({ linear_x_m_s, linear_y_m_s, angular_z_rad_s })
          } else gateway.sendCmdArm2027(target === 'joint' ? 1 : 2, values)
          sentAt = now
        }
      }
    }
    previousFrame = now
    if (pose) {
      const video = live ? stereo ? 'SBS' : 'Mono' : 'Video stalled'
      const hint = !hands ? 'Track both hands' : state?.self && !control.allowed()
        ? 'Center controls' : state?.reason
      display.render(pose.views, live ? front : null, fresh(now, wrist?.at ?? null) ? wrist : null,
        stereo, [mode.target.toUpperCase(), status, video, hint].filter(Boolean).join('  ·  '))
    }
  }

  function loop(_time: number, frame: XRFrame) {
    try {
      update(frame)
      nextFrame = session.requestAnimationFrame(loop)
    } catch {
      exit()
      void session.end()
    }
  }

  session.addEventListener('end', exit)
  session.addEventListener('visibilitychange', visibility)
  session.addEventListener('inputsourceschange', release)
  document.addEventListener('visibilitychange', visibility)
  window.addEventListener('blur', release)
  window.addEventListener('pagehide', exit)
  gl.canvas.addEventListener('webglcontextlost', exit)
  nextFrame = session.requestAnimationFrame(loop)
}
