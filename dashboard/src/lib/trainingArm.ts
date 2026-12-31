import type { getXbeeGatewayClient } from './xbeeGateway'

type Gateway = ReturnType<typeof getXbeeGatewayClient>
export type Target = 'drive' | 'joint' | 'tool'

const axis = (v = 0) =>
  Number.isFinite(v) && Math.abs(v) >= 0.08 ? Math.max(-1, Math.min(1, v)) : 0

const nextTarget: Record<Target, Target> = { drive: 'joint', joint: 'tool', tool: 'drive' }

const dpadUp = (pad?: Gamepad) => {
  const up = pad?.buttons[12]
  return !!up?.pressed || (up?.value ?? 0) >= 0.5
}

const neutral = (pad: Gamepad) =>
  [0, 1, 2, 3].every(i => !axis(pad.axes[i])) &&
  // Unlike sticks, drive triggers respond to even a partial press.
  [4, 5, 6, 7, 14, 15].every(i => !pad.buttons[i]?.value)

// A single owner of the selected gamepad. The drive panel handles disconnects,
// page visibility and E-stop for all three targets.
class ArmInput {
  target: Target = 'drive'
  speed = 0.4
  private upHeld = false
  waitingForNeutral = false
  private aperture = 0
  private jog: { pointer: number; velocity: number[] } | null = null
  releasePad: (() => void) | null = null

  bindPad(pad?: Gamepad) {
    this.upHeld = dpadUp(pad)
    this.waitingForNeutral = false
  }

  pollTarget(pad: Gamepad) {
    const up = dpadUp(pad)
    const advance = up && !this.upHeld
    this.upHeld = up
    if (this.waitingForNeutral && neutral(pad)) this.waitingForNeutral = false
    return advance ? nextTarget[this.target] : this.target
  }

  switchTo(target: Target, pad?: Gamepad) {
    this.target = target
    this.waitingForNeutral = !!pad && !neutral(pad)
  }

  beginJog(gateway: Gateway, pointer: number, index: number, direction: number) {
    if (!this.releasePad || this.jog || document.hidden || !gateway.isConnected()) return
    // Disarm the previous source first. A held stick must not resume after pointer-up.
    this.releasePad()
    const velocity = [0, 0, 0, 0, 0, 0]
    velocity[index] = direction * this.speed * (modernArm && index === 0 ? 0.125 : 1)
    this.jog = { pointer, velocity }
    this.repeatJog(gateway)
  }

  repeatJog(gateway: Gateway) {
    if (!this.jog) return false
    if (document.hidden || !gateway.isConnected()) this.endJog(gateway)
    else if (modernArm) gateway.sendCmdArm2027(1, this.jog.velocity)
    else gateway.sendCmdArmJoint({ velocities_rad_s: this.jog.velocity })
    return true
  }

  endJog(gateway: Gateway, pointer?: number) {
    if (!this.jog || (pointer != null && this.jog.pointer !== pointer)) return
    this.jog = null
    if (modernArm) return gateway.sendCmdArm2027(0)
    gateway.sendCmdArmJoint({ velocities_rad_s: [0, 0, 0, 0, 0, 0] })
  }

  stop(gateway: Gateway) {
    if (modernArm) return gateway.sendCmdArm2027(0)
    if (this.target === 'joint') gateway.sendCmdArmJoint({ velocities_rad_s: [0, 0, 0, 0, 0, 0] })
    if (this.target === 'tool') gateway.sendCmdArmTwist({
      lin_x_m_s: 0, lin_y_m_s: 0, lin_z_m_s: 0, ang_x_rad_s: 0, ang_y_rad_s: 0, ang_z_rad_s: 0,
    })
  }

  send(gateway: Gateway, pad: Gamepad) {
    const speed = this.speed
    const [lx, ly, rx, ry] = [0, 1, 2, 3].map(i => axis(pad.axes[i]))
    const button = (i: number) => axis(pad.buttons[i]?.value)
    const triggers = button(7) - button(6)
    if (modernArm) {
      const grip = button(5) - button(4)
      const joint = this.target === 'joint'
      const rates = joint ? [-lx * 0.125, -ly, -ry, rx, triggers, grip]
        : [-ly * 0.15, -lx * 0.15, triggers * 0.15, -ry, rx, grip]
      return gateway.sendCmdArm2027(joint ? 1 : 2, rates.map(v => v * speed))
    }
    const yaw = button(15) - button(14)
    if (this.target === 'joint') {
      gateway.sendCmdArmJoint({ velocities_rad_s:
        [lx, -ly, -ry, rx, triggers, yaw].map(v => v * speed) })
    } else {
      gateway.sendCmdArmTwist({
        lin_x_m_s: -ly * speed * 0.3, lin_y_m_s: -lx * speed * 0.3,
        lin_z_m_s: triggers * speed * 0.3, ang_x_rad_s: rx * speed,
        ang_y_rad_s: -ry * speed, ang_z_rad_s: yaw * speed,
      })
    }
    const grip = button(5) - button(4)
    if (grip) {
      this.aperture = Math.max(0, Math.min(1, this.aperture + grip * 0.018))
      gateway.sendCmdArmGripper({ position_norm: this.aperture })
    }
  }
}

const model = import.meta.env.MODE === 'training' && new URLSearchParams(location.search).get('arm')
export const modernArm = model === '2027'
export const trainingArm = modernArm || model === 'legacy' ? new ArmInput() : null
