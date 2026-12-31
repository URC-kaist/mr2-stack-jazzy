import { useCallback, useEffect, useRef, useState, useSyncExternalStore } from 'react'
import ControlEstopSection from './ControlPanel/ControlEstopSection'
import ControlStatusList from './ControlPanel/ControlStatusList'
import ControlVectorPlot, { type CmdVel } from './ControlPanel/ControlVectorPlot'
import { useXbeeGateway } from '../hooks/useXbeeGateway'
import { neutral, trainingArm, type Target } from '../lib/trainingArm'
import { TrainingTarget } from './TrainingArm'
import TrainingRtf from './TrainingRtf'
import './ControlPanel/ControlPanel.css'

import { rates, speeds as sensitivityScale } from '../vr/input'

const arm = import.meta.env.MODE === 'training' ? trainingArm : null

const ControlPanel = () => {
  const { gateway } = useXbeeGateway()
  const { control } = gateway
  const access = useSyncExternalStore(control.subscribe, control.snapshot)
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

  const relinquish = useCallback(() => {
    release()
    control.release()
  }, [control, release])

  const switchTarget = useCallback((next: Target) => {
    if (!arm || next === arm.target) return
    const index = gamepadIndexRef.current
    const pad = index === null ? undefined : navigator.getGamepads?.()[index]
    if (index !== null && (!pad?.connected || document.hidden || !gateway.isConnected())) {
      relinquish()
      return
    }
    stopMotion()
    arm.switchTo(next, pad ?? undefined)
    setTarget(next)
    setWaiting(arm.waitingForNeutral)
  }, [gateway, relinquish, stopMotion])

  useEffect(() => {
    if (arm) arm.releasePad = release
    const unsubscribe = control.subscribe(() => {
      if (!control.snapshot()?.self) release()
    })
    const heartbeat = window.setInterval(() => gateway.sendHeartbeat(), 500)
    const drive = window.setInterval(() => {
      if (!control.allowed()) return
      if (arm?.repeatJog(gateway)) return
      if (gamepadIndexRef.current === null || document.hidden) return
      if (arm?.waitingForNeutral) return
      if (arm && arm.target !== 'drive') {
        const pad = navigator.getGamepads?.()[gamepadIndexRef.current]
        if (!pad?.connected) return relinquish()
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
      if (document.hidden) relinquish()
    }
    const off = gateway.onConnectionStatus((connected) => {
      if (!connected) relinquish()
    })
    const updateGamepads = () => {
      const pads = navigator.getGamepads?.() ?? []
      const list: Array<{ index: number; id: string }> = []
      for (const pad of pads) {
        if (pad?.connected) list.push({ index: pad.index, id: pad.id || `Gamepad ${pad.index + 1}` })
      }
      setGamepads(list)
      const selected = gamepadIndexRef.current
      if (selected !== null && !pads[selected]?.connected) relinquish()
    }
    updateGamepads()
    document.addEventListener('visibilitychange', handleVisibility)
    window.addEventListener('gamepadconnected', updateGamepads)
    window.addEventListener('gamepaddisconnected', updateGamepads)
    window.addEventListener('pagehide', relinquish)
    window.addEventListener('blur', relinquish)
    return () => {
      if (arm) arm.releasePad = null
      off()
      window.clearInterval(heartbeat)
      window.clearInterval(drive)
      document.removeEventListener('visibilitychange', handleVisibility)
      window.removeEventListener('gamepadconnected', updateGamepads)
      window.removeEventListener('gamepaddisconnected', updateGamepads)
      window.removeEventListener('pagehide', relinquish)
      window.removeEventListener('blur', relinquish)
      unsubscribe()
      relinquish()
    }
  }, [control, gateway, release, relinquish])

  useEffect(() => {
    let frame = 0
    const scale = sensitivityScale[sensitivity]
    if (arm) arm.speed = scale
    const clamp = (v: number) => (Number.isFinite(v) ? Math.max(-1, Math.min(1, v)) : 0)
    const stick = (v: number) => (Math.abs(v) < 0.08 ? 0 : clamp(v))
    const tick = () => {
      const index = gamepadIndexRef.current
      if (index === null) control.poll(true)
      else {
        const pad = navigator.getGamepads?.()[index]
        if (!pad?.connected || document.hidden) {
          relinquish()
        } else {
          control.poll(neutral(pad) && pad.buttons.every(b => !b.pressed))
          if (arm) {
            const blocked = arm.waitingForNeutral
            const nextTarget = arm.pollTarget(pad)
            if (blocked && !arm.waitingForNeutral) setWaiting(false)
            if (nextTarget !== arm.target) switchTarget(nextTarget)
          }
          if (!arm || (!arm.waitingForNeutral && arm.target === 'drive')) {
            const trigger = clamp(pad.buttons[7]?.value ?? 0) - clamp(pad.buttons[6]?.value ?? 0)
            const [y, x, yaw] = rates('drive',
              [-stick(pad.axes[2]), clamp(trigger - stick(pad.axes[3])), 0, stick(pad.axes[0])], scale)
            const next = { x, y, yaw }
            cmdVelRef.current = next
            setCmdVel(next)
          }
        }
      }
      frame = requestAnimationFrame(tick)
    }
    frame = requestAnimationFrame(tick)
    return () => cancelAnimationFrame(frame)
  }, [control, sensitivity, relinquish, switchTarget])

  return (
    <aside className="control-panel">
      {import.meta.env.MODE === 'training' && (
        <>
          <strong className="training-header">
            <span>URC SIM · {new URLSearchParams(location.search).get('training') === 'vcan' ? 'VCAN' : 'DIRECT'}</span>
            <TrainingRtf />
          </strong>
          {access && <section className="training-access" data-state={access.state}>
            <small role="status">
              {access.self ? 'You control' : access.owner_role ?
                access.owner_role.toUpperCase() + ' in control' :
                access.state === 'idle' ? 'Observing' : access.state}
              {!['connected', 'granted', 'released'].includes(access.reason) &&
                ' · ' + access.reason.replace(/_/g, ' ')}
            </small>
            {access.state === 'stopped' && location.port === '17830' ?
              <button type="button" onClick={() => control.reset()}>Reset stop</button> :
              access.self ?
                <button type="button" onClick={relinquish}>Release control</button> :
                <button type="button" disabled={access.state !== 'idle'}
                  onClick={() => control.request('ps5')}>Request control</button>}
            <a href={'/vr' + location.search}>VR</a>
          </section>}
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
          control.disarm()
          if (value === null) control.release()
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
