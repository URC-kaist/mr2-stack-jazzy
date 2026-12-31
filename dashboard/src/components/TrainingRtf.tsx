import { useEffect, useState } from 'react'

export default function TrainingRtf() {
  const [label, setLabel] = useState('—')

  useEffect(() => {
    const events = new EventSource('/training/rtf')
    let timer: number
    const clear = () => setLabel('—')
    events.onmessage = ({ data }) => {
      const { rtf, paused } = JSON.parse(data)
      setLabel(paused ? 'Paused' : Number.isFinite(rtf) && rtf >= 0 ? rtf.toFixed(2) + '×' : '—')
      clearTimeout(timer)
      timer = window.setTimeout(clear, 2000)
    }
    events.onerror = clear
    return () => {
      clearTimeout(timer)
      events.close()
    }
  }, [])

  return (
    <span className="training-rtf" title="Real-time factor · simulated seconds per real second">
      RTF {label}
    </span>
  )
}
