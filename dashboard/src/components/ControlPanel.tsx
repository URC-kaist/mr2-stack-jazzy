import { useCallback, useEffect, useRef, useState } from 'react'
import ControlEstopSection from './ControlPanel/ControlEstopSection'
import ControlStatusList from './ControlPanel/ControlStatusList'
import ControlVectorPlot, { type CmdVel } from './ControlPanel/ControlVectorPlot'
import { useXbeeGateway } from '../hooks/useXbeeGateway'
import { trainingArm, type Target } from '../lib/trainingArm'
import { TrainingTarget } from './TrainingArm'
import TrainingRtf from './TrainingRtf'
import './ControlPanel/ControlPanel.css'

const sensitivityScale = {
  low: 0.2,
  med: 0.4,
  high: 0.8,
} as const

const RADIUS = 0.57725 // meters

const arm = import.meta.env.MODE === 'training' ? trainingArm : null

const ControlPanel = () => {
  const { gateway } = useXbeeGateway()
  const cmdVelRef = useRef<CmdVel>({ x: 0, y: 0, yaw: 0 })
  const [sensitivity, setSensitivity] = useState<'low' | 'med' | 'high'>('med')
  const [cmdVel, setCmdVel] = useState<CmdVel>({ x: 0, y: 0, yaw: 0 })
  const [gamepadConnected, setGamepadConnected] = useState(false)
  const [gamepads, setGamepads] = useState<Array<{ index: number; id: string }>>([])
  const [gamepadIndex, setGamepadIndex] = useState<number | null>(null)
  const gamepadIndexRef = useRef<number | null>(null)
  const [target, setTarget] = useState<Target>(arm?.target ?? 'drive')
  const [waiting, setWaiting] = useState(false)

  const stopMotion = useCallback(() => {
    arm?.endJog(gateway)
    if (gamepadIndexRef.current === null) return
    arm?.stop(gateway)
    const zero = { x: 0, y: 0, yaw: 0 }
    cmdVelRef.current = zero
    setCmdVel(zero)
    gateway.sendCmdDrive({ linear_x_m_s: 0, linear_y_m_s: 0, angular_z_rad_s: 0 })
  }, [gateway])

  const release = useCallback(() => {
    stopMotion()
    if (gamepadIndexRef.current === null) return
    arm?.bindPad()
    setWaiting(false)
    gamepadIndexRef.current = null
    setGamepadIndex(null)
    setGamepadConnected(false)
  }, [stopMotion])

  const switchTarget = useCallback((next: Target) => {
    if (!arm || next === arm.target) return
    const index = gamepadIndexRef.current
    const pad = index === null ? undefined : navigator.getGamepads?.()[index]
    if (index !== null && (!pad?.connected || document.hidden || !gateway.isConnected())) {
      release()
      return
    }
    stopMotion()
    arm.switchTo(next, pad ?? undefined)
    setTarget(next)
    setWaiting(arm.waitingForNeutral)
  }, [gateway, release, stopMotion])

  useEffect(() => {
    if (arm) arm.releasePad = release
    const heartbeat = window.setInterval(() => gateway.sendHeartbeat(), 500)
    const drive = window.setInterval(() => {
      if (arm?.repeatJog(gateway)) return
      if (gamepadIndexRef.current === null || document.hidden) return
      if (arm?.waitingForNeutral) return
      if (arm && arm.target !== 'drive') {
        const pad = navigator.getGamepads?.()[gamepadIndexRef.current]
        if (!pad?.connected) return release()
        arm.send(gateway, pad)
        return
      }
      const latest = cmdVelRef.current
      gateway.sendCmdDrive({
        linear_x_m_s: latest.y,
        linear_y_m_s: latest.x,
        angular_z_rad_s: latest.yaw,
      })
    }, 50)
    const handleVisibility = () => {
      if (document.hidden) release()
    }
    const off = gateway.onConnectionStatus((connected) => {
      if (!connected) release()
    })
    const updateGamepads = () => {
      const pads = navigator.getGamepads?.() ?? []
      const list: Array<{ index: number; id: string }> = []
      for (const pad of pads) {
        if (pad?.connected) list.push({ index: pad.index, id: pad.id || `Gamepad ${pad.index + 1}` })
      }
      setGamepads(list)
      const selected = gamepadIndexRef.current
      if (selected !== null && !pads[selected]?.connected) release()
    }
    updateGamepads()
    document.addEventListener('visibilitychange', handleVisibility)
    window.addEventListener('gamepadconnected', updateGamepads)
    window.addEventListener('gamepaddisconnected', updateGamepads)
    window.addEventListener('pagehide', release)
    return () => {
      if (arm) arm.releasePad = null
      off()
      window.clearInterval(heartbeat)
      window.clearInterval(drive)
      document.removeEventListener('visibilitychange', handleVisibility)
      window.removeEventListener('gamepadconnected', updateGamepads)
      window.removeEventListener('gamepaddisconnected', updateGamepads)
      window.removeEventListener('pagehide', release)
      release()
    }
  }, [gateway, release])

  useEffect(() => {
    let frame = 0
    const scale = sensitivityScale[sensitivity]
    if (arm) arm.speed = scale
    const clamp = (v: number) => (Number.isFinite(v) ? Math.max(-1, Math.min(1, v)) : 0)
    const stick = (v: number) => (Math.abs(v) < 0.08 ? 0 : clamp(v))
    const tick = () => {
      const index = gamepadIndexRef.current
      if (index !== null) {
        const pad = navigator.getGamepads?.()[index]
        if (!pad?.connected || document.hidden) {
          release()
        } else {
          if (arm) {
            const blocked = arm.waitingForNeutral
            const nextTarget = arm.pollTarget(pad)
            if (blocked && !arm.waitingForNeutral) setWaiting(false)
            if (nextTarget !== arm.target) switchTarget(nextTarget)
          }
          if (!arm || (!arm.waitingForNeutral && arm.target === 'drive')) {
            const trigger = clamp(pad.buttons[7]?.value ?? 0) - clamp(pad.buttons[6]?.value ?? 0)
            const next = {
              x: -stick(pad.axes[2]) * scale,
              y: clamp(trigger - stick(pad.axes[3])) * scale,
              yaw: -stick(pad.axes[0]) * scale / RADIUS,
            }
            cmdVelRef.current = next
            setCmdVel(next)
          }
        }
      }
      frame = requestAnimationFrame(tick)
    }
    frame = requestAnimationFrame(tick)
    return () => cancelAnimationFrame(frame)
  }, [sensitivity, release, switchTarget])

  return (
    <aside className="control-panel">
      {import.meta.env.MODE === 'training' && (
        <>
          <strong className="training-header">
            <span>URC SIM · {new URLSearchParams(location.search).get('training') === 'vcan' ? 'VCAN' : 'DIRECT'}</span>
            <TrainingRtf />
          </strong>
          {arm && <TrainingTarget target={target} waiting={waiting} onChange={switchTarget} />}
        </>
      )}
      <ControlStatusList />
      <ControlVectorPlot
        cmdVel={cmdVel}
        sensitivity={sensitivity}
        isConnected={gamepadConnected}
        gamepads={gamepads}
        selectedGamepadIndex={gamepadIndex}
        onSelectGamepad={(value) => {
          release()
          if (value !== null && !document.hidden && gateway.isConnected()) {
            arm?.bindPad(navigator.getGamepads?.()[value] ?? undefined)
            gamepadIndexRef.current = value
            setGamepadIndex(value)
            setGamepadConnected(true)
          }
        }}
        onSelectSensitivity={setSensitivity}
      />
      <ControlEstopSection onStop={release} />
    </aside>
  )
}

export default ControlPanel
