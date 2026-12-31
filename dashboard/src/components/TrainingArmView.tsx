import { useEffect, useRef, useState } from 'react'
import { ARM_JOINT_NAMES, type ManipulatorState } from '../hooks/useManipulatorState'
import { useXbeeGateway } from '../hooks/useXbeeGateway'
import { modernArm, trainingArm } from '../lib/trainingArm'
import ManipulatorViewer from './ManipulatorViewer'

type Pose = ManipulatorState['joints'] & { gripper_gap_m: number; jaw_travel_m: number; control?: string }
const names = [...ARM_JOINT_NAMES, 'gripper_gap_m'] as const

function Arm2027({ pose, status }: { pose: Pose; status: string }) {
  const frame = useRef<HTMLIFrameElement>(null)
  useEffect(() => {
    const send = () => frame.current?.contentWindow?.postMessage({
      positions: ARM_JOINT_NAMES.map(n => pose[n]),
    }, location.origin)
    const ready = (event: MessageEvent) => {
      if (event.origin === location.origin && event.source === frame.current?.contentWindow &&
          event.data === 'arm-ready') send()
    }
    window.addEventListener('message', ready)
    send()
    return () => window.removeEventListener('message', ready)
  }, [pose])
  return <div className="manipulator-viewer manipulator-viewer--embedded">
    <div className="manipulator-viewer__header">
      <h3>3D Arm · 2027</h3>
      <small role="status">{status === 'live' ? pose.control : status}</small>
      <button type="button" onClick={() => frame.current?.contentWindow?.postMessage('reset', location.origin)}>
        Reset view
      </button>
    </div>
    <iframe title="2027 arm" className="manipulator-viewer__canvas"
      ref={frame} src="/arm-2027.html?embedded" />
  </div>
}

// This connection has no command channel. The control panel retains ownership of the pad.
const TrainingArmView = () => {
  const { gateway, connected } = useXbeeGateway()
  const [sample, setSample] = useState<{ pose: Pose; at: number } | null>(null)
  const [status, setStatus] = useState<'waiting' | 'live' | 'stale' | 'offline'>('waiting')

  useEffect(() => {
    const stop = () => trainingArm?.endJog(gateway)
    const escape = (event: KeyboardEvent) => {
      if (event.code === 'Escape') stop()
    }
    window.addEventListener('blur', stop)
    window.addEventListener('keydown', escape)
    const off = gateway.onLinkStatus(link => { if (!link.connected) stop() })
    const events = new EventSource('/training/arm')
    let timer: number
    events.onmessage = ({ data }) => {
      const pose: Pose = JSON.parse(data)
      if ((!modernArm && !Number.isFinite(pose.jaw_travel_m)) || !names.every(name => Number.isFinite(pose[name]))) return
      // Avoid redrawing the full STL scene for sub-pixel encoder noise.
      const at = Date.now()
      setSample(previous => previous && previous.pose.control === pose.control && names.every(name => Math.abs(previous.pose[name] - pose[name]) < 0.0001)
        ? previous : { pose, at })
      setStatus('live')
      clearTimeout(timer)
      timer = window.setTimeout(() => {
        stop()
        setStatus('stale')
      }, 1500)
    }
    events.onerror = () => {
      stop()
      clearTimeout(timer)
      setStatus('offline')
    }
    return () => {
      clearTimeout(timer)
      events.close()
      window.removeEventListener('blur', stop)
      window.removeEventListener('keydown', escape)
      off()
      stop()
    }
  }, [gateway])

  if (!sample) return <div className="arm-wait">3D Arm · {status === 'offline' ? 'Offline' : 'Waiting for joint states'}</div>

  const jogButton = (i: number, direction: -1 | 1) => {
    const sign = direction === 1 ? '+' : '−'
    return (
      <button
        type="button"
        aria-label={`J${i + 1} ${sign}`}
        title={`Hold to jog J${i + 1} ${sign}`}
        disabled={!connected || status !== 'live'}
        onPointerDown={event => {
          if (event.button !== 0 || !event.isPrimary) return
          event.preventDefault()
          event.currentTarget.setPointerCapture(event.pointerId)
          trainingArm?.beginJog(gateway, event.pointerId, i, direction)
        }}
        onPointerUp={event => trainingArm?.endJog(gateway, event.pointerId)}
        onPointerCancel={event => trainingArm?.endJog(gateway, event.pointerId)}
        onLostPointerCapture={event => trainingArm?.endJog(gateway, event.pointerId)}
        onContextMenu={event => event.preventDefault()}
      >{sign}</button>
    )
  }

  return (
    <section className="training-arm-view" aria-label="3D Arm">
      {modernArm ? <Arm2027 pose={sample.pose} status={status} /> : <ManipulatorViewer embedded gap={sample.pose.gripper_gap_m} jawTravel={sample.pose.jaw_travel_m} state={{
        connected: status !== 'offline', stale: status !== 'live', joints: sample.pose,
        missingJoints: [], lastUpdateMs: sample.at, ageMs: null,
      }} />}
      <div className="arm-readings">
        {ARM_JOINT_NAMES.map((name, i) => (
          <div key={name} className="joint-row">
            <span>J{i + 1}</span>
            {jogButton(i, -1)}
            <output>{modernArm && i === 0 ? Math.round(sample.pose[name] * 1000) + 'mm'
              : Math.round(sample.pose[name] * 180 / Math.PI) + '°'}</output>
            {jogButton(i, 1)}
          </div>
        ))}
        <div className="grip-row">
          <span>Gripper</span>
          <output>{Math.round(sample.pose.gripper_gap_m * 1000)} mm</output>
        </div>
      </div>
    </section>
  )
}

export default TrainingArmView
