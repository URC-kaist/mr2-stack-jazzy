import { useCallback, useEffect, useRef, useState, useSyncExternalStore } from 'react'
import VideoStreamCard from '../components/VideoStreamCard'
import { useVideoStreams } from '../hooks/useVideoStreams'
import { useXbeeGateway } from '../hooks/useXbeeGateway'
import type { Image } from './display'
import { speeds } from './input'
import { runSession } from './session'
import './vr.css'

export default function VR() {
  const { gateway, connected } = useXbeeGateway()
  const { streams, error } = useVideoStreams()
  const { control } = gateway
  const state = useSyncExternalStore(control.subscribe, control.snapshot)
  const [supported, setSupported] = useState<boolean | null>(null)
  const [active, setActive] = useState(false)
  const [notice, setNotice] = useState('')
  const [speed, setSpeed] = useState(speeds.med)
  const [showWrist, setShowWrist] = useState(true)
  const session = useRef<XRSession | null>(null)
  const cameras = useRef<{ front: Image | null; wrist: Image | null; stereo: boolean }>(
    { front: null, wrist: null, stereo: false })
  const sbs = streams.find(s => s.stream_id === 'front_sbs' && s.stereo?.layout === 'sbs' &&
    s.stereo.eye_order === 'left-right' && s.width && s.width % 2 === 0 && s.height)
  const front = sbs ?? streams.find(s => s.stream_id === 'front' && !s.stereo)
  const wrist = streams.find(s => s.stream_id === 'wrist' && !s.stereo)
  const stereo = !!sbs
  const onFront = useCallback((canvas: HTMLCanvasElement | null) => {
    cameras.current.front = canvas ? { canvas, at: performance.now() } : null
    cameras.current.stereo = stereo
  }, [stereo])
  const onWrist = useCallback((canvas: HTMLCanvasElement | null) => {
    cameras.current.wrist = canvas ? { canvas, at: performance.now() } : null
  }, [])

  useEffect(() => {
    const timer = window.setInterval(() => gateway.sendHeartbeat(), 500)
    const check = navigator.xr?.isSessionSupported('immersive-vr') ?? Promise.resolve(false)
    check.then(setSupported).catch(() => setSupported(false))
    return () => {
      clearInterval(timer)
      void session.current?.end()
      control.release()
    }
  }, [control, gateway])

  async function enter() {
    if (active || !navigator.xr) return
    setActive(true)
    setNotice('')
    try {
      const xr = await navigator.xr.requestSession('immersive-vr')
      session.current = xr
      await runSession(xr, gateway, cameras.current, speed, () => {
        session.current = null
        setActive(false)
      })
    } catch (err) {
      void session.current?.end().catch(() => undefined)
      session.current = null
      setNotice(err instanceof Error ? err.message : 'VR session unavailable')
      setActive(false)
    }
  }

  return <main className="vr">
    <header><strong>MR2 / TRAINING</strong><a href={'/' + location.search}>Dashboard</a></header>
    <h1>Rover headset</h1>
    <p role="status">
      {connected ? 'Gateway online' : 'Connecting'} · {state?.self ? 'You control' :
        state?.owner_role ?? state?.state ?? 'Observer only'} · {state?.reason}
    </p>
    <div className="vr-actions">
      <button disabled={!supported || active} onClick={enter}>Enter VR</button>
      <label>Speed <select disabled={active} value={speed}
        onChange={e => setSpeed(Number(e.target.value))}>
        {Object.entries(speeds).map(([name, value]) =>
          <option key={name} value={value}>{name}</option>)}
      </select></label>
      {wrist && <label><input type="checkbox" checked={showWrist}
        onChange={e => setShowWrist(e.target.checked)} /> Wrist</label>}
      <button disabled={!state} onClick={() => control.stop()}>Stop</button>
    </div>
    <p>{supported === false ? 'Immersive VR requires a compatible secure browser.' : notice}</p>
    <section className="vr-media">
      <article>
        <h2>{sbs ? 'Front · Stereo' : front ? 'Front · Mono' : error || 'Waiting for front camera'}</h2>
        {front && <VideoStreamCard stream={front} onImage={onFront} />}
      </article>
      {showWrist && wrist && <article>
        <h2>Wrist</h2>
        <VideoStreamCard stream={wrist} onImage={onWrist} />
      </article>}
    </section>
    <p>Touch controls · A request · B release · X mode · Y stop</p>
    <p>Center both sticks and release all buttons after taking control.
      {state?.arm === '2027' ? ' Cycle through drive, joint and tool modes.' : ' Drive only.'}</p>
  </main>
}
