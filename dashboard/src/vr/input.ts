/// <reference types="webxr" />

type Target = 'drive' | 'joint' | 'tool'

export const axis = (v = 0) =>
  Number.isFinite(v) && Math.abs(v) >= 0.08 ? Math.max(-1, Math.min(1, v)) : 0

export const speeds = { low: 0.2, med: 0.4, high: 0.8 }

// Device-independent channels: left, up, pitch, roll, trigger and grip differential.
export function rates(target: Target, axes: number[], scale: number) {
  const [x, y, pitch, roll, trigger, grip] = axes
  if (target === 'drive') return [y * scale, x * scale, (-roll * scale) / 0.57725 || 0]
  const vector = target === 'joint'
    ? [x * 0.125, y, pitch, roll, trigger, grip]
    : [y * 0.15, x * 0.15, trigger * 0.15, pitch, roll, grip]
  return vector.map(v => v * scale)
}

function controller(source?: XRInputSource) {
  const pad = source?.gamepad
  if (!source?.profiles.some(p => /^(oculus-touch(-v[23])?|meta-quest-touch-(plus|pro))$/.test(p))
      || !pad || pad.mapping !== 'xr-standard' || pad.buttons.length < 6 || pad.axes.length < 4
      || ![pad.axes[2], pad.axes[3]].every(v => Number.isFinite(v) && Math.abs(v) <= 1)
      || ![0, 1, 4, 5].every(i => pad.buttons[i]?.value >= 0 && pad.buttons[i].value <= 1)) return
  return pad
}

export function readHands(sources: XRInputSource[]) {
  if (sources.length !== 2) return null
  const left = controller(sources.find(s => s.handedness === 'left'))
  const right = controller(sources.find(s => s.handedness === 'right'))
  if (!left || !right) return null
  const difference = (i: number) => axis(right.buttons[i].value) - axis(left.buttons[i].value)
  const axes = [axis(-left.axes[2]), axis(-left.axes[3]), axis(-right.axes[3]),
    axis(right.axes[2]), difference(0), difference(1)]
  return {
    axes,
    neutral: !axes.some(Boolean) && [left, right].every(pad =>
      pad.buttons.every(b => !b.pressed && !axis(b.value))),
    request: right.buttons[4].pressed, release: right.buttons[5].pressed,
    mode: left.buttons[4].pressed, stop: left.buttons[5].pressed,
  }
}

export class ModeSwitch {
  target: Target = 'drive'
  private held = false
  private ready = false

  update(pressed: boolean, neutral: boolean) {
    if (pressed && !this.held) {
      this.target = this.target === 'drive' ? 'joint' : this.target === 'joint' ? 'tool' : 'drive'
      this.ready = false
    }
    this.held = pressed
    if (!pressed && neutral) this.ready = true
    return this.ready
  }
}

export function fresh(now: number, at: number | null) {
  return at !== null && now >= at && now - at < 500
}

export function eyeRect(width: number, eye: XRView['eye'], stereo: boolean) {
  return stereo ? [eye === 'right' ? width / 2 : 0, width / 2] : [0, width]
}
